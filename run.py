#!/usr/bin/env python3
"""Start the NHRL sim: MuJoCo physics + browser control panel.

  python run.py                       # game: pick arena, robots and drivers for P1 / P2, then fight (http://localhost:8765)
  python run.py --tuning              # the tuning panel: our robot vs the opponent, stats per logic mode
  python run.py --viewer              # also open MuJoCo's native viewer for the starting model (macOS: `mjpython run.py --viewer`)
                                      # (the browser panel has its own 3D view that follows robot / arena changes)
  python run.py --config tuned.json   # start from saved settings
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import webbrowser

from hueysim.server import Runner, serve
from hueysim.sim import Sim


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--config", help="settings JSON to start from")
    ap.add_argument("--viewer", action="store_true", help="also open MuJoCo's native viewer (starting model only)")
    ap.add_argument("--no-browser", action="store_true", help="don't open a browser tab")
    ap.add_argument("--tuning", action="store_true",
                    help="open the tuning panel (our robot vs the opponent, as before) instead of the game's start screen")
    a = ap.parse_args()

    if a.viewer and sys.platform == "darwin" and not under_mjpython():
        print("The 3D viewer needs mjpython on macOS. Restart with:\n\n    mjpython run.py --viewer\n\n"
              "(mjpython comes with `pip install mujoco`.) Continuing with the browser panel only.\n", flush=True)
        a.viewer = False

    cfg = json.load(open(a.config)) if a.config else {}
    if not a.tuning:
        cfg["randomSpawn"] = False          # the game starts both robots in their painted corners (the checkbox can change it)
    print("Building model and calibrating drive...", flush=True)
    sim = Sim(cfg)
    print(f"Calibrated {sim.hspec['name']} (weapon at {sim.P['hWpn']:.0%}): top speed {sim.P['calSpeed']:.1f} ft/s, "
          f"spin {sim.P['calSpin']:.0f} deg/s")
    runner = Runner(sim, ui="tuning" if a.tuning else "game")
    runner.start()
    url = f"http://{a.host}:{a.port}"
    httpd = serve(runner, a.host, a.port)
    print(f"{'Tuning panel' if a.tuning else 'Game'}: {url}   (Ctrl+C to quit)", flush=True)
    if not a.no_browser:
        webbrowser.open(url)

    try:
        if a.viewer:
            run_viewer(runner)
        else:
            while True:
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop = True
        httpd.shutdown()


def under_mjpython() -> bool:
    """True when launched by MuJoCo's mjpython (required for the viewer on macOS)."""
    import mujoco.viewer
    return getattr(mujoco.viewer, "_MJPYTHON", None) is not None


def run_viewer(runner: Runner):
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
