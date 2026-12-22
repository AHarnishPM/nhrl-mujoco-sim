"""Runs the sim in real time and serves the browser UI (standard library only)."""

from __future__ import annotations

import hmac
import ipaddress
import json
import pathlib
import struct
import threading
import time
import zlib
from http.cookies import SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

import numpy as np

from . import model as M
from . import tires_jit
from .params import pn_profile, robot_scoring, RESET_KEYS, SPEC, coerce
from .sim import Sim, new_stats

WEB = pathlib.Path(__file__).resolve().parent / "web"
SUB_DT = 0.002


STREAM_HZ = 60           # /stream: state frames per second
STATS_EVERY = 0.25       # s between the stats table in the stream (it's ~3 KB and the page redraws it at 4 Hz)
GUEST_PARAMS = {"oWpn", "oFly"}     # the only sliders an online guest may change: P2's weapon and flywheel power
GUEST_ACTIONS = {"menu", "menuClose", "play", "hold", "pause", "reset", "countdown", "skipIntro"}    # the game's flow; not stats / repair / quit
COUNTDOWN_S = 1.95       # the start screen's 3-2-1: three 0.65 s counts, then FIGHT
INTRO_S = (2.8, 2.8, 1.6)    # ... with the fighter intro (param `intro`): 3 = P2 (blue) close-up, 2 = P1 (pink corner), 1 = back to the full view
PROXY_HEADERS = ("x-forwarded-for", "forwarded", "x-real-ip", "cf-connecting-ip", "true-client-ip")
COOKIE = "nhrl_join"

UI_MODES = ("game", "tuning")
MATCH_KEYS = ("arena", "hType", "oType", "mode", "opp")     # what the game's start screen picks, in the order to apply


class Runner:
    """Owns the Sim and advances it in real time on a background thread.

    ui = "game" (the default: start screen, P1 / P2, health bars; the sim waits paused until a match starts) or
    "tuning" (the original panel). The UI mode only changes the page: the Sim is the same."""

    def __init__(self, sim: Sim, ui: str = "game"):
        assert ui in UI_MODES, ui
        self.sim = sim
        self.ui = ui
        self.lock = threading.RLock()
        self.paused = ui == "game"
        self.stop = False
        self.message = ""
        self.app = False                  # packaged app (run.py --app): the page shows a Quit button
        self.pages = {}                   # open page id -> last heartbeat time; run.py quits the app when none are left
        self.no_pages_since = time.time()
        self.pages_seen = False
        self.join_token = None            # run.py --online: the secret in the guest link (None: no guests allowed)
        self.join_urls = []               # guest links to show the host
        self.online_note = ""             # which links work from where (Tailscale or not)
        self.online_ctl = None            # run.py's OnlineHost: starts / stops hosting from the page's button
        self.countdown_end = None         # wall time the 3-2-1 reaches FIGHT and the match starts (every page shows it)
        self.countdown_go = False         # the countdown still has to unpause the sim
        self.intro = None                 # {"id", "len"}: from a new match until FIGHT, if it opens with the fighter intro
        self.intro_id = 0                 # (set before the countdown, so every page can load the 3D scene first)
        self.menu_by = None               # 'host' / 'guest': who opened the start screen
        self.menu_open = False            # the start screen is shared: open on every page while this is set
        self.menu_was_running = False     # the match was running when the menu opened (closing it resumes)
        self.lobby = None                 # the start screen's picks (MATCH_KEYS), shared live between host and guest
        self.lobby_v = 0                  # bumped on every change, so pages know when to redraw the menu
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()

    def _loop(self):
        acc, last = 0.0, time.perf_counter()
        while not self.stop:
            now = time.perf_counter()
            dt, last = min(now - last, 0.1), now
            with self.lock:
                if self.countdown_go and time.time() >= self.countdown_end:
                    self.countdown_go, self.paused, self.intro = False, False, None
                if not self.paused:
                    acc = min(acc + dt * self.sim.P["simSpeed"], 0.1)
                    n = int(acc / SUB_DT)
                    if n:
                        self.sim.step(n * SUB_DT)
                        acc -= n * SUB_DT
            time.sleep(0.003)

    # ---- actions
    def set_param(self, key, value):
        """Set one parameter. Changing a robot type also loads that robot's physics specs into its
        slot's sliders; returns (needs_reset, {key: value} of every other parameter that changed)."""
        with self.lock:
            self.sim.P[key] = coerce(key, value)
            changed = {}
            if key in ("hType", "oType"):
                changed = M.slot_defaults(self.sim.P[key], key[0])
                self.sim.P.update(changed)
            if key == "hType":                  # robots can carry their own scoring weights (Benny)
                sc = robot_scoring(self.sim.P["hType"])
                self.sim.P.update(sc)
                changed.update(sc)
            if key in ("hType", "arena") and self.sim.P.get("pnProfiles", True):
                prof = pn_profile(self.sim.P["hType"], self.sim.P["arena"])
                self.sim.P.update(prof)
                changed.update(prof)
            return key in RESET_KEYS, changed

    def open_menu(self, role: str):
        """Open the shared start screen (every page shows it), starting from the current match's picks."""
        with self.lock:
            if not self.menu_open:
                self.menu_was_running = not self.paused or self.countdown_go
                self.lobby = {k: self.sim.P[k] for k in MATCH_KEYS}
                if self.sim.remote_keys() is not None:      # an online guest is here: they're P2's driver by default
                    self.lobby["opp"] = "keyboard"
                self.lobby_v += 1
            self.menu_open, self.menu_by, self.paused = True, role, True

    def close_menu(self):
        """Esc on the start screen: close it everywhere and go back to the match as it was."""
        with self.lock:
            if self.menu_open:
                self.menu_open = False
                self.paused = not self.menu_was_running

    def set_lobby(self, sel: dict, role: str):
        """A change on someone's start screen (host or guest: both can change every pick)."""
        with self.lock:
            if self.lobby is None:
                self.lobby = {k: self.sim.P[k] for k in MATCH_KEYS}
            for k in MATCH_KEYS:
                if k in sel and sel[k] != self.lobby[k]:
                    self.lobby[k] = coerce(k, sel[k])
                    self.lobby_v += 1
            return dict(self.lobby)

    def start_match(self, cfg: dict, role: str = "host"):
        """Game start screen: set arena, robots and drivers (each as if picked on the panel, so robot specs, scoring
        and PN profiles load), then reset stats and damage and start the round paused for the countdown.
        The picks are the shared start screen's, plus this page's latest."""
        cfg = self.set_lobby(cfg, role)
        for k in MATCH_KEYS:                  # unchanged picks keep any slider tweaks made since
            if k in cfg and cfg[k] != self.sim.P[k]:
                self.set_param(k, cfg[k])
        with self.lock:
            self.sim.stats = new_stats()
            self.sim.damage.repair()
            self.sim.reset_round()            # rebuilds the model and calibrates if a robot / arena changed
            self.paused = True
            if self.sim.P["intro"]:
                self.intro_id += 1
                self.intro = {"id": self.intro_id, "len": INTRO_S}
            return dict(self.sim.P)

    def robots(self):
        """Every robot in the registry, for the start screen: name, class, weight, weapon and top-down outline."""
        out = {}
        for rid, spec in M.ROBOTS.items():
            w = spec.get("weapon", {})
            out[rid] = {"name": spec["name"], "class": spec["class"], "mass_lb": spec.get("mass_lb"),
                        "weapon": w.get("type", "none") if M.has_weapon(spec) else "none",
                        "flywheel": M.has_flywheel(spec), "walker": M.is_walker(spec), "geom": Sim._draw_geom(spec)}
        return out

    # ---- 3D view
    def scene(self):
        """Static description of everything visible (except the floor plane) for the browser 3D view."""
        with self.lock:
            sim = self.sim
            m = sim.model
            geoms = []
            for g in range(m.ngeom):
                rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
                if m.geom_group[g] > 2 or rgba[3] == 0 or m.geom_type[g] == 0:   # skip hidden + floor plane
                    continue
                geoms.append({"id": g, "type": int(m.geom_type[g]), "size": m.geom_size[g].tolist(),
                              "rgba": rgba.tolist(), "mesh": int(m.geom_dataid[g]),
                              "bot": {"huey": "h", "opp": "o"}.get(m.body(m.body_rootid[m.geom_bodyid[g]]).name)})
            sim.view_geoms = np.array([x["id"] for x in geoms], dtype=int)
            sim.view_version = sim.model_version
            ar = M.ARENAS[sim.P["arena"]]
            return {"version": sim.model_version, "geoms": geoms, "arena": sim.P["arena"], "half": ar["half"],
                    "floor": f"/floor/{ar['texture']}", "wallH": ar["wall_h"]}

    def mesh_bytes(self, mid: int) -> bytes:
        with self.lock:
            m = self.sim.model
            va, nv = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, nf = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            v = np.ascontiguousarray(m.mesh_vert[va:va + nv], dtype=np.float32)
            f = np.ascontiguousarray(m.mesh_face[fa:fa + nf], dtype=np.uint32)
        return struct.pack("<II", nv, nf) + v.tobytes() + f.tobytes()

    def poses(self):
        """Positions + rotation matrices of the visible geoms (call with the lock held)."""
        d, ids = self.sim.data, getattr(self.sim, "view_geoms", None)
        if ids is None or len(ids) == 0 or getattr(self.sim, "view_version", -1) != self.sim.model_version:
            return None                      # model rebuilt since the page loaded the scene: it will refetch
        return np.round(np.hstack([d.geom_xpos[ids], d.geom_xmat[ids]]), 5).ravel().tolist()

    def load_config(self, cfg: dict):
        bad = []
        from .params import upgrade
        from .model import slot_defaults
        cfg = upgrade(cfg)
        with self.lock:
            for t in ("hType", "oType"):
                if t in cfg and cfg[t] in M.ROBOTS:
                    self.sim.P[t] = cfg[t]
                    self.sim.P.update(slot_defaults(cfg[t], t[0]))
            for k, v in cfg.items():
                try:
                    self.sim.P[k] = coerce(k, v)
                except (KeyError, ValueError) as e:
                    bad.append(f"{k}: {e}")
            self.sim.reset_round()
        return bad

    def action(self, name, role="host"):
        with self.lock:
            if name in ("menu", "play", "countdown", "hold", "pause"):
                self.countdown_go = False         # any of these replaces a running 3-2-1
                if name != "countdown":
                    self.countdown_end = self.intro = None
            if name in ("play", "countdown"):
                self.menu_by, self.menu_open = None, False
            if name == "reset":
                self.sim.reset_round()
            elif name == "resetStats":
                self.sim.stats = new_stats()
                self.sim.damage.repair()
                self.sim.reset_round()
            elif name == "repair":
                self.sim.damage.repair()
            elif name == "pause":
                self.paused = not self.paused
            elif name == "play":
                self.paused = False
            elif name == "hold":
                self.paused = True
            elif name == "menu":              # a page opened the start screen: the match waits for it, on every page
                self.open_menu(role)
            elif name == "menuClose":
                self.close_menu()
            elif name == "countdown":         # 3-2-1, then the sim starts by itself (so it doesn't matter whose page asked)
                self.paused = True
                self.countdown_end = time.time() + (sum(self.intro["len"]) if self.intro else COUNTDOWN_S)
                self.countdown_go = True
            elif name == "skipIntro":         # straight to the plain 3-2-1
                if self.intro and self.countdown_go:
                    self.intro, self.countdown_end = None, time.time() + COUNTDOWN_S
            elif name == "recalibrate":
                self.sim.calibrate()
            elif name == "quit" and self.app:
                self.stop = True

    def page_alive(self, pid: str):
        with self.lock:
            self.pages[pid] = time.time()
            self.pages_seen = True

    def page_closed(self, pid: str):
        with self.lock:
            self.pages.pop(pid, None)
            if not self.pages:
                self.no_pages_since = time.time()

    def open_pages(self, max_age: float) -> int:
        """Pages heard from within max_age seconds (a killed browser never says goodbye)."""
        with self.lock:
            now = time.time()
            for pid in [p for p, t in self.pages.items() if now - t > max_age]:
                self.page_closed(pid)
            return len(self.pages)

    def snapshot(self, with_poses=False):
        with self.lock:
            s = self.sim.snapshot()
            s["paused"] = self.paused
            cd = None if self.countdown_end is None else self.countdown_end - time.time()
            s["cd"] = cd if cd is not None and cd > -0.7 else None     # s to FIGHT (negative: FIGHT is showing)
            s["intro"] = self.intro
            s["menu"] = {"open": self.menu_open, "by": self.menu_by, "sel": self.lobby, "v": self.lobby_v}
            s["thr"] = {k: self.sim.P[k] for k in ("hWpn", "oWpn", "hFly", "oFly")}   # weapon throttles (a guest's page reads them here)
            if with_poses:
                s["poses"] = self.poses()
            return s


def is_loopback(addr: str) -> bool:
    try:
        return ipaddress.ip_address(addr.split("%")[0]).is_loopback
    except ValueError:
        return False


def make_handler(runner: Runner):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"         # keep-alive: a guest's key presses don't pay for a new TCP connection each
        disable_nagle_algorithm = True        # small responses go out at once (no 40 ms Nagle / delayed-ACK stall)

        def log_message(self, *a):
            pass

        # ---- who is asking
        def _role(self, query: str):
            """'host' (this machine, not through a proxy), 'guest' (has the join token), else None.
            A tunnel (cloudflared, ngrok, Tailscale Funnel) connects from localhost but adds a forwarding header,
            so those requests are never the host."""
            if is_loopback(self.client_address[0]) and not any(self.headers.get(h) for h in PROXY_HEADERS):
                return "host"
            tok = runner.join_token
            if not tok:
                return None
            given = parse_qs(query).get("join", [None])[0]
            if given is None:
                c = SimpleCookie(self.headers.get("Cookie", ""))
                given = c[COOKIE].value if COOKIE in c else None
            return "guest" if given and hmac.compare_digest(given, tok) else None

        def _send(self, code, body, ctype="application/json", extra=()):
            data = body if isinstance(body, bytes) else json.dumps(body, default=float).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def _empty(self, code=204):
            self.send_response(code)
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _json(self):
            n = int(self.headers.get("Content-Length", 0))
            return json.loads(self.rfile.read(n) or b"{}")

        def _file(self, base: pathlib.Path, name: str, ctype: str):
            f = (base / name).resolve()
            if base.resolve() not in f.parents or not f.is_file():
                return self._send(404, {"error": "not found"})
            data = f.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "max-age=3600")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _stream(self, poses: bool, role: str):
            """Server-sent events: the state pushed STREAM_HZ times a second, so the page never waits a round trip
            per frame (over the internet, fetching /state per frame would cap it at 1 / ping). Static parts go out
            only when they change: the 2D outlines per model version, the stats table every STATS_EVERY s.
            gzip with a sync flush per frame when the browser accepts it (about 4x smaller)."""
            gz = "gzip" in self.headers.get("Accept-Encoding", "")
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Accel-Buffering", "no")
            self.send_header("Connection", "close")
            if gz:
                self.send_header("Content-Encoding", "gzip")
            self.end_headers()
            self.close_connection = True
            z = zlib.compressobj(1, zlib.DEFLATED, 31) if gz else None
            period, nxt, version, last_stats = 1.0 / STREAM_HZ, time.perf_counter(), None, -1.0
            try:
                while not runner.stop and (role == "host" or runner.join_token):    # a guest's stream ends with hosting
                    s = runner.snapshot(with_poses=poses)
                    if s["modelVersion"] == version:
                        del s["geom"]
                    version = s["modelVersion"]
                    now = time.perf_counter()
                    if now - last_stats < STATS_EVERY:
                        del s["stats"]
                    else:
                        last_stats = now
                    msg = b"data: " + json.dumps(s, default=float, separators=(",", ":")).encode() + b"\n\n"
                    self.wfile.write(z.compress(msg) + z.flush(zlib.Z_SYNC_FLUSH) if z else msg)
                    nxt += period
                    time.sleep(max(0.0, nxt - time.perf_counter()))
                    if time.perf_counter() - nxt > 0.25:       # fell behind (slow link): don't burst to catch up
                        nxt = time.perf_counter()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError, OSError):
                pass

        def do_GET(self):
            path, _, query = self.path.partition("?")
            role = self._role(query)
            if role is None:
                return self._send(403, b"<h3>NHRL sim: ask the host for the join link.</h3>", "text/html; charset=utf-8")
            if path in ("/", "/index.html"):
                extra = ()
                if role == "guest" and "join=" in query:     # remember the token, so every later request carries it
                    extra = (("Set-Cookie", f"{COOKIE}={runner.join_token}; Path=/; HttpOnly; SameSite=Strict"),)
                return self._send(200, (WEB / "index.html").read_bytes(), "text/html; charset=utf-8", extra)
            if path.startswith("/vendor/"):
                return self._file(WEB / "vendor", path[len("/vendor/"):], "text/javascript; charset=utf-8")
            if path.startswith("/floor/"):
                return self._file(M.TEX_DIR, path[len("/floor/"):], "image/png")
            if path == "/scene":
                return self._send(200, runner.scene())
            if path.startswith("/mesh/"):
                return self._send(200, runner.mesh_bytes(int(path[len("/mesh/"):])), "application/octet-stream")
            if path == "/hb":                       # page heartbeat (on load, then every 15 s, hidden tabs too)
                if role == "host":                  # guests' pages don't keep the packaged app open
                    runner.page_alive(query.partition("id=")[2][:40] or "?")
                return self._empty()
            if path == "/favicon.ico":
                return self._empty()
            if path == "/stream":
                return self._stream("poses=1" in query, role)
            if path == "/state":
                return self._send(200, runner.snapshot(with_poses="poses=1" in query))
            if path == "/spec":
                with runner.lock:
                    return self._send(200, {"spec": SPEC, "values": runner.sim.P, "resetKeys": sorted(RESET_KEYS), "ui": runner.ui,
                                           "app": runner.app and role == "host", "tiresJit": tires_jit.AVAILABLE, "role": role,
                                           "joinUrls": runner.join_urls if role == "host" else [],
                                           "onlineNote": runner.online_note if role == "host" else "",
                                           "canHost": runner.online_ctl is not None and role == "host"})
            if path == "/robots":
                return self._send(200, runner.robots())
            if path == "/config" and role == "host":
                with runner.lock:
                    return self._send(200, runner.sim.P)
            self._send(404, {"error": "not found"})

        def do_POST(self):
            path, _, query = self.path.partition("?")
            role = self._role(query)
            try:
                body = self._json()             # always read the body: the connection is kept alive for the next request
            except Exception as e:
                return self._send(400, {"ok": False, "error": str(e)})
            if role is None:
                return self._send(403, {"ok": False, "error": "not allowed"})
            if path == "/bye":                  # navigator.sendBeacon from a closing / reloading page
                if role == "host":
                    runner.page_closed(query.partition("id=")[2][:40] or "?")
                return self._empty()
            try:
                if role == "guest":
                    return self._guest_post(path, body)
                if path == "/param":
                    needs_reset, changed = runner.set_param(body["key"], body["value"])
                    return self._send(200, {"ok": True, "needsReset": needs_reset, "value": runner.sim.P[body["key"]], "changed": changed})
                if path == "/keys":
                    with runner.lock:
                        runner.sim.keys = {str(k).lower() for k in body.get("keys", [])}
                    return self._send(200, {"ok": True})
                if path == "/pad":              # USB RC transmitter(s) via the browser Gamepad API
                    with runner.lock:
                        guest_on = runner.sim.remote_keys() is not None
                        for slot in ("h", "o"):
                            c = body.get(slot)
                            if not c or (slot == "o" and guest_on):     # an online guest has P2
                                continue
                            self._pad(slot, c)
                    return self._send(200, {"ok": True})
                if path == "/match":
                    return self._send(200, {"ok": True, "values": runner.start_match(body)})
                if path == "/lobby":
                    return self._send(200, {"ok": True, "sel": runner.set_lobby(body, "host")})
                if path == "/online":           # the page's "Host online game" / "Stop hosting"
                    if runner.online_ctl is None:
                        return self._send(400, {"ok": False, "error": "online hosting isn't available here"})
                    return self._send(200, {"ok": True, **runner.online_ctl.set(bool(body.get("on")))})
                if path == "/action":
                    runner.action(body.get("action"))
                    return self._send(200, {"ok": True})
                if path == "/config":
                    bad = runner.load_config(body)
                    return self._send(200, {"ok": not bad, "errors": bad})
            except Exception as e:  # report bad input to the page instead of crashing
                return self._send(400, {"ok": False, "error": str(e)})
            self._send(404, {"error": "not found"})

        @staticmethod
        def _pad(slot, c):
            runner.sim.set_pad(slot, c.get("l", 0.0), c.get("r", 0.0))
            if c.get("w") is not None:
                runner.sim.P[slot + "Wpn"] = round(max(0.0, min(1.0, float(c["w"]))), 3)
            if c.get("f") is not None:
                runner.sim.P[slot + "Fly"] = round(max(0.0, min(1.0, float(c["f"]))), 3)

        def _guest_post(self, path, body):
            """An online guest drives P2 (keys, controller, weapon / flywheel power) and shares the game's flow: the start
            screen (every pick, same as the host), pause, rematch. The settings panel stays the host's."""
            if path == "/keys":
                with runner.lock:
                    runner.sim.set_remote_keys(str(body.get("id", "?"))[:40], body.get("keys", [])[:32])
                return self._send(200, {"ok": True})
            if path == "/pad":
                with runner.lock:
                    if body.get("o"):
                        self._pad("o", body["o"])
                return self._send(200, {"ok": True})
            if path == "/action" and body.get("action") in GUEST_ACTIONS:
                runner.action(body["action"], "guest")
                return self._send(200, {"ok": True})
            if path == "/match":
                return self._send(200, {"ok": True, "values": runner.start_match(body, "guest")})
            if path == "/lobby":
                return self._send(200, {"ok": True, "sel": runner.set_lobby(body, "guest")})
            if path == "/param" and body.get("key") in GUEST_PARAMS:
                runner.set_param(body["key"], body["value"])
                return self._send(200, {"ok": True, "needsReset": False, "value": runner.sim.P[body["key"]], "changed": {}})
            return self._send(403, {"ok": False, "error": "the host controls the settings"})

    return H


def serve(runner: Runner, host: str, port: int) -> ThreadingHTTPServer:
    httpd = ThreadingHTTPServer((host, port), make_handler(runner))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd
