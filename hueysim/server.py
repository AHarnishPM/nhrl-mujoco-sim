"""Runs the sim in real time and serves the browser UI (standard library only)."""

from __future__ import annotations

import json
import pathlib
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from . import model as M
from . import tires_jit
from .params import pn_profile, robot_scoring, RESET_KEYS, SPEC, coerce
from .sim import Sim, new_stats

WEB = pathlib.Path(__file__).resolve().parent / "web"
SUB_DT = 0.002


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
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()

    def _loop(self):
        acc, last = 0.0, time.perf_counter()
        while not self.stop:
            now = time.perf_counter()
            dt, last = min(now - last, 0.1), now
            with self.lock:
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

    def start_match(self, cfg: dict):
        """Game start screen: set arena, robots and drivers (each as if picked on the panel, so robot specs, scoring
        and PN profiles load), then reset stats and damage and start the round paused for the countdown."""
        for k in MATCH_KEYS:                  # unchanged picks keep any slider tweaks made since
            if k in cfg and cfg[k] != self.sim.P[k]:
                self.set_param(k, cfg[k])
        with self.lock:
            self.sim.stats = new_stats()
            self.sim.damage.repair()
            self.sim.reset_round()            # rebuilds the model and calibrates if a robot / arena changed
            self.paused = True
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
                              "rgba": rgba.tolist(), "mesh": int(m.geom_dataid[g])})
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

    def action(self, name):
        with self.lock:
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
            if with_poses:
                s["poses"] = self.poses()
            return s


def make_handler(runner: Runner):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body, default=float).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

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

        def do_GET(self):
            path, _, query = self.path.partition("?")
            if path in ("/", "/index.html"):
                return self._send(200, (WEB / "index.html").read_bytes(), "text/html; charset=utf-8")
            if path.startswith("/vendor/"):
                return self._file(WEB / "vendor", path[len("/vendor/"):], "text/javascript; charset=utf-8")
            if path.startswith("/floor/"):
                return self._file(M.TEX_DIR, path[len("/floor/"):], "image/png")
            if path == "/scene":
                return self._send(200, runner.scene())
            if path.startswith("/mesh/"):
                return self._send(200, runner.mesh_bytes(int(path[len("/mesh/"):])), "application/octet-stream")
            if path == "/hb":                       # page heartbeat (on load, then every 15 s, hidden tabs too)
                runner.page_alive(query.partition("id=")[2][:40] or "?")
            if path in ("/favicon.ico", "/hb"):
                self.send_response(204)
                self.end_headers()
                return
            if path == "/state":
                return self._send(200, runner.snapshot(with_poses="poses=1" in query))
            if path == "/spec":
                with runner.lock:
                    return self._send(200, {"spec": SPEC, "values": runner.sim.P, "resetKeys": sorted(RESET_KEYS), "ui": runner.ui,
                                           "app": runner.app, "tiresJit": tires_jit.AVAILABLE})
            if path == "/robots":
                return self._send(200, runner.robots())
            if path == "/config":
                with runner.lock:
                    return self._send(200, runner.sim.P)
            self._send(404, {"error": "not found"})

        def do_POST(self):
            path, _, query = self.path.partition("?")
            if path == "/bye":                  # navigator.sendBeacon from a closing / reloading page
                runner.page_closed(query.partition("id=")[2][:40] or "?")
                self.send_response(204)
                self.end_headers()
                return
            try:
                body = self._json()
                if self.path == "/param":
                    needs_reset, changed = runner.set_param(body["key"], body["value"])
                    return self._send(200, {"ok": True, "needsReset": needs_reset, "value": runner.sim.P[body["key"]], "changed": changed})
                if self.path == "/keys":
                    with runner.lock:
                        runner.sim.keys = {str(k).lower() for k in body.get("keys", [])}
                    return self._send(200, {"ok": True})
                if self.path == "/pad":         # USB RC transmitter(s) via the browser Gamepad API
                    with runner.lock:
                        for slot in ("h", "o"):
                            c = body.get(slot)
                            if not c:
                                continue
                            runner.sim.set_pad(slot, c.get("l", 0.0), c.get("r", 0.0))
                            if c.get("w") is not None:
                                runner.sim.P[slot + "Wpn"] = round(max(0.0, min(1.0, float(c["w"]))), 3)
                            if c.get("f") is not None:
                                runner.sim.P[slot + "Fly"] = round(max(0.0, min(1.0, float(c["f"]))), 3)
                    return self._send(200, {"ok": True})
                if self.path == "/match":
                    return self._send(200, {"ok": True, "values": runner.start_match(body)})
                if self.path == "/action":
                    runner.action(body.get("action"))
                    return self._send(200, {"ok": True})
                if self.path == "/config":
                    bad = runner.load_config(body)
                    return self._send(200, {"ok": not bad, "errors": bad})
            except Exception as e:  # report bad input to the page instead of crashing
                return self._send(400, {"ok": False, "error": str(e)})
            self._send(404, {"error": "not found"})

    return H


def serve(runner: Runner, host: str, port: int) -> ThreadingHTTPServer:
    httpd = ThreadingHTTPServer((host, port), make_handler(runner))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd
