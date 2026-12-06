#!/usr/bin/env python3
"""Start the NHRL sim: MuJoCo physics + browser control panel.

  python run.py                       # game: pick arena, robots and drivers for P1 / P2, then fight (http://localhost:8765)
  python run.py --tuning              # the tuning panel: our robot vs the opponent, stats per logic mode
  python run.py --viewer              # also open MuJoCo's native viewer for the starting model (macOS: `mjpython run.py --viewer`)
                                      # (the browser panel has its own 3D view that follows robot / arena changes)
  python run.py --config tuned.json   # start from saved settings
  python run.py --online              # online multiplayer: a friend opens the printed guest link and drives P2
                                      # (you keep the menu and every setting; see README "Online multiplayer")
  python run.py --app                 # behave like the packaged app (see packaging/README.md): loading page,
                                      # free port, Quit button, exits when the browser tab is closed
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import secrets
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, HTTPServer

APP_NAME = "NHRL Sim"
BYE_GRACE_S = 6.0        # app mode: quit this long after the last open page is gone, unless one comes back (a reload)
IDLE_QUIT_S = 180.0      # app mode: a page not heard from for this long is gone (browser killed). Pages send a heartbeat
                         # every 15 s, but Chrome throttles hidden-tab timers to once a minute, so keep this well above 60 s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--config", help="settings JSON to start from")
    ap.add_argument("--viewer", action="store_true", help="also open MuJoCo's native viewer (starting model only)")
    ap.add_argument("--no-browser", action="store_true", help="don't open a browser tab")
    ap.add_argument("--tuning", action="store_true",
                    help="open the tuning panel (our robot vs the opponent, as before) instead of the game's start screen")
    ap.add_argument("--online", action="store_true",
                    help="let a friend join over the network (LAN or Tailscale) with a secret link and drive P2")
    ap.add_argument("--join-token", help="with --online: the secret in the guest link (default: a new random one per run)")
    ap.add_argument("--app", action="store_true",
                    help="packaged-app behaviour (automatic when frozen by PyInstaller)")
    a, _ = ap.parse_known_args()          # parse_known_args: macOS can hand a double-clicked app extra arguments
    app = a.app or getattr(sys, "frozen", False)

    cfg = json.load(open(a.config)) if a.config else {}
    if not a.tuning:
        cfg["randomSpawn"] = False          # the game starts both robots in their painted corners (the checkbox can change it)

    stub = None
    if app:
        app_setup()
        if not a.no_browser and sim_already_running(a.host, a.port):
            print(f"{APP_NAME} is already running: opening it.", flush=True)
            webbrowser.open(f"http://{a.host}:{a.port}")
            return 0
        a.port = free_port(a.host, a.port)
        stub = LoadingServer(a.host, a.port)       # up in well under a second, before mujoco/numpy are imported
        if not a.no_browser:
            webbrowser.open(f"http://{a.host}:{a.port}")
        a.viewer = False

    if a.viewer and sys.platform == "darwin" and not under_mjpython():
        print("The 3D viewer needs mjpython on macOS. Restart with:\n\n    mjpython run.py --viewer\n\n"
              "(mjpython comes with `pip install mujoco`.) Continuing with the browser panel only.\n", flush=True)
        a.viewer = False

    try:
        from hueysim.server import Runner, serve
        from hueysim.sim import Sim
        print("Building model and calibrating drive...", flush=True)
        sim = Sim(cfg)
        print(f"Calibrated {sim.hspec['name']} (weapon at {sim.P['hWpn']:.0%}): top speed {sim.P['calSpeed']:.1f} ft/s, "
              f"spin {sim.P['calSpin']:.0f} deg/s", flush=True)
        from hueysim import tires_jit
        print(f"Tire model: {'compiled (numba ' + tires_jit.version() + ')' if tires_jit.AVAILABLE else 'Python (pip install -r requirements-fast.txt for ~1.5x speed)'}",
              flush=True)
        runner = Runner(sim, ui="tuning" if a.tuning else "game")
        runner.app = app
        runner.start()
    except Exception as e:
        if stub is None:
            raise
        import traceback
        traceback.print_exc()
        stub.fail(f"{type(e).__name__}: {e}")     # show it on the loading page, give the page time to read it
        return 1

    url = f"http://{'127.0.0.1' if a.online else a.host}:{a.port}"
    if stub is not None:
        stub.close()
    bind = a.host
    if a.online:
        bind = "0.0.0.0" if a.host in ("127.0.0.1", "localhost") else a.host
        runner.join_token = a.join_token or secrets.token_urlsafe(9)
        runner.join_urls = [f"http://{h}:{a.port}/?join={runner.join_token}" for h in guest_hosts()]
    httpd = serve(runner, bind, a.port)
    print(f"{'Tuning panel' if a.tuning else 'Game'}: {url}   ({'Quit button in the page' if app else 'Ctrl+C'} to quit)", flush=True)
    if a.online:
        print("Online: send your friend one of these links (they drive P2 and share the start screen; the settings "
              "panel stays yours):", flush=True)
        for u in runner.join_urls:
            print("   ", u, flush=True)
        print("  Tailscale (both of you in the same tailnet) works from anywhere; a LAN address only on the same network.\n"
              "  Anyone with the link can drive P2, so share it only with your opponent.", flush=True)
    if not a.no_browser and not app:
        webbrowser.open(url)

    try:
        if a.viewer:
            run_viewer(runner)
        else:
            while not runner.stop:
                time.sleep(0.5)
                if app and app_should_quit(runner):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop = True
        httpd.shutdown()
    print("Stopped.", flush=True)
    return 0


# ---------------------------------------------------------------------------------------------------- online
def guest_hosts() -> list[str]:
    """Addresses a guest can reach this machine at: Tailscale's (MagicDNS name and 100.x IP) first, then the LAN IP."""
    out = []
    ts = shutil.which("tailscale") or next((p for p in ("/Applications/Tailscale.app/Contents/MacOS/Tailscale",)
                                            if os.path.exists(p)), None)
    if ts:
        try:
            st = json.loads(subprocess.run([ts, "status", "--json"], capture_output=True, text=True, timeout=3).stdout)
            if st.get("BackendState") != "Running":
                print(f"Tailscale is installed but not connected ({st.get('BackendState')}): turn it on for links that work "
                      "from anywhere, then restart the sim.", flush=True)
                raise RuntimeError
            me = st.get("Self") or {}
            name = (me.get("DNSName") or "").rstrip(".")
            out += [name] if name else []
            out += [ip for ip in me.get("TailscaleIPs") or [] if ":" not in ip]
        except Exception:
            pass
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:     # no packet is sent: this only picks the route
            s.connect(("192.0.2.1", 9))
            lan = s.getsockname()[0]
        if lan not in out and not lan.startswith("127."):
            out.append(lan)
    except OSError:
        pass
    return out or [socket.gethostname()]


# ---------------------------------------------------------------------------------------------------- packaged app
def app_dir() -> pathlib.Path:
    """Where the app keeps its log (and MuJoCo's MUJOCO_LOG.TXT): a per-user folder, since the bundle may be read-only."""
    if sys.platform == "darwin":
        d = pathlib.Path.home() / "Library" / "Logs" / APP_NAME
    elif sys.platform == "win32":
        d = pathlib.Path(os.environ.get("LOCALAPPDATA", pathlib.Path.home())) / APP_NAME
    else:
        d = pathlib.Path(os.environ.get("XDG_STATE_HOME", pathlib.Path.home() / ".local" / "state")) / "nhrl-sim"
    d.mkdir(parents=True, exist_ok=True)
    return d


def app_setup():
    """Without a terminal (macOS .app, or a windowed build) stdout is missing or goes nowhere: log to a file instead."""
    d = app_dir()
    os.chdir(d)
    if sys.stdout is None or not sys.stdout.isatty():
        log = open(d / "nhrl-sim.log", "w", buffering=1, encoding="utf-8")
        sys.stdout = sys.stderr = log
    print(f"{APP_NAME} starting ({time.strftime('%Y-%m-%d %H:%M:%S')}); log folder {d}", flush=True)
    # numba's compiled-code cache (hueysim/tires_jit.py): never inside the signed, possibly read-only app bundle.
    # Must be set before numba is imported.
    os.environ.setdefault("NUMBA_CACHE_DIR", str(d / "numba-cache"))


def sim_already_running(host: str, port: int) -> bool:
    """A second double-click while the sim is already up should just reopen the page."""
    try:
        with urllib.request.urlopen(f"http://{host}:{port}/spec", timeout=1.5) as r:
            return "spec" in json.load(r)
    except Exception:
        return False


def free_port(host: str, port: int) -> int:
    for p in list(range(port, port + 20)) + [0]:
        with socket.socket() as s:
            try:
                s.bind((host, p))
                return s.getsockname()[1]
            except OSError:
                continue
    raise RuntimeError("no free port")


def app_should_quit(runner) -> bool:
    """Every page registers with an id (heartbeat) and unregisters on close, so a reload (new id in, old id out, in
    either order) keeps the app alive and closing the last tab quits it. Also quits if no page ever shows up."""
    if runner.open_pages(IDLE_QUIT_S):
        return False
    gone = time.time() - runner.no_pages_since
    if gone > BYE_GRACE_S and runner.pages_seen:
        print("Browser tab closed: quitting.", flush=True)
        return True
    if gone > IDLE_QUIT_S:
        print(f"No browser page for {IDLE_QUIT_S:.0f} s: quitting.", flush=True)
        return True
    return False


LOADING_PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>NHRL Sim</title>
<style>body{background:#16181d;color:#d8dbe2;font:16px system-ui,sans-serif;display:flex;height:100vh;margin:0;
align-items:center;justify-content:center;text-align:center}h1{font-size:26px;margin:0 0 8px}p{color:#9aa0ab;margin:6px}
.err{color:#ff8a80;white-space:pre-wrap;font:13px ui-monospace,Menlo,monospace;max-width:80vw}</style></head>
<body><div><h1>NHRL Robot Combat Sim</h1><p id="msg">Starting the physics: building robots and calibrating drive&hellip;</p>
<p id="sub">This takes a few seconds.</p></div><script>
async function check() {
  try {
    const r = await fetch('/spec', {cache: 'no-store'});
    const j = await r.json();
    if (j.spec) { location.reload(); return; }
    if (j.error) {
      document.getElementById('msg').textContent = "The sim couldn't start:";
      const s = document.getElementById('sub'); s.className = 'err';
      s.textContent = j.error + '\\n\\nDetails are in the log: ' + j.log;
      return;
    }
  } catch (e) {}
  setTimeout(check, 400);
}
check();
</script></body></html>"""


class LoadingServer:
    """Serves the loading page on the app's port while the sim builds; the real server takes the port over after."""

    def __init__(self, host: str, port: int):
        self.error = None
        self.error_seen = threading.Event()
        outer = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path.startswith("/spec"):
                    body = json.dumps({"loading": True, "error": outer.error,
                                       "log": str(app_dir() / "nhrl-sim.log")}).encode()
                    ctype = "application/json"
                    if outer.error:
                        outer.error_seen.set()
                else:
                    body, ctype = LOADING_PAGE.encode(), "text/html; charset=utf-8"
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        self.httpd = HTTPServer((host, port), H)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()

    def fail(self, msg: str):
        self.error = msg
        self.error_seen.wait(60)
        time.sleep(1)
        self.close()


# ---------------------------------------------------------------------------------------------------- native viewer
def under_mjpython() -> bool:
    """True when launched by MuJoCo's mjpython (required for the viewer on macOS)."""
    import mujoco.viewer
    return getattr(mujoco.viewer, "_MJPYTHON", None) is not None


def run_viewer(runner):
    """MuJoCo's native viewer, for the model that's loaded at startup only.

    The viewer can't swap models, and relaunching it inside one process crashes on macOS. So when you
    change robot or arena, this closes it and the browser panel's 3D view takes over.
    """
    import mujoco.viewer

    model, data = runner.sim.model, runner.sim.data
    try:
        ctx = mujoco.viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
    except RuntimeError as e:
        print(f"Couldn't open the native viewer ({e}). Use the 3D view button in the browser panel.", flush=True)
        ctx = None
    if ctx is not None:
        with ctx as v:
            v.cam.lookat[:] = [0, 0, 0]
            v.cam.distance, v.cam.azimuth, v.cam.elevation = 3.6 * model.geom("floor").size[0] / 1.22, 90, -55
            while v.is_running() and runner.sim.model is model and not runner.stop:
                with runner.lock:
                    if runner.sim.data is data:
                        v.sync()
                time.sleep(1 / 60)
        if runner.sim.model is not model:
            print("Model changed (robot / arena): closed the native viewer. Use the 3D view in the browser panel.", flush=True)
    while not runner.stop:
        time.sleep(1)


if __name__ == "__main__":
    sys.exit(main())
