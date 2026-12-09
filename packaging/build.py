#!/usr/bin/env python3
"""Build the double-clickable NHRL Sim app for this computer's OS and CPU, zip it, and optionally smoke-test it.

    python -m venv .venv-app && . .venv-app/bin/activate          (Windows: .venv-app\\Scripts\\activate)
    pip install -r packaging/requirements-app.txt
    python packaging/build.py --smoke-test

Output: dist/NHRL-Sim-<version>-<platform>.zip (contains "NHRL Sim.app" on macOS, a "NHRL Sim" folder on Windows,
plus "HOW TO RUN.txt"); on Linux a .tar.gz of the "NHRL Sim" folder (keeps the executable bit and symlinks). Build in a clean venv: anything else installed (matplotlib, PIL, ...) can end up in the bundle.
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import platform
import re
import shutil
import subprocess
import sys
import tarfile
import time
import urllib.error
import urllib.request
import zipfile

ROOT = pathlib.Path(__file__).resolve().parent.parent
NAME = "NHRL Sim"
DIST, WORK = ROOT / "dist", ROOT / "build"

HOW_TO_RUN = {
    "darwin": """NHRL Robot Combat Sim (macOS)
=============================

1. Unzip, then drag "NHRL Sim.app" into Applications (or anywhere you like).
2. Double-click it. Your browser opens with a loading page, then the game's start screen (a few seconds).

The first time, macOS will say it can't verify the app (it isn't signed with a paid Apple developer ID):
  - Click "Done" (not "Move to Trash").
  - Open System Settings > Privacy & Security, scroll down to "NHRL Sim was blocked..." and click "Open Anyway",
    then confirm. You only need to do this once.
  - If it says the app is "damaged", run this in Terminal once, then double-click it again:
        xattr -dr com.apple.quarantine "/Applications/NHRL Sim.app"

There is no window or Dock icon: the browser tab IS the app. To quit, press Quit in the page, or just close the tab
(the sim stops by itself a few seconds later). Double-clicking again while it runs reopens the page.
The log is in ~/Library/Logs/NHRL Sim/nhrl-sim.log.
Keyboard: WASD/arrows drive, Q/E weapon, Space pause, Enter fight/reset, V 2D/3D, Esc menu.

Play online: press "Host online game" in the side panel and send your friend the link it shows (they open it in
their browser and drive P2). On the same Wi-Fi the network link works; from anywhere, both install Tailscale (free,
tailscale.com) and join the same tailnet. If macOS asks whether NHRL Sim may accept incoming connections, allow it.
""",
    "win32": """NHRL Robot Combat Sim (Windows)
===============================

1. Right-click the zip > "Extract All..." (running it from inside the zip does NOT work).
2. Open the extracted "NHRL Sim" folder and double-click "NHRL Sim.exe".
   A black console window shows progress, and your browser opens the game's start screen after a few seconds.

The first time, Windows SmartScreen may say "Windows protected your PC" (the app isn't code-signed):
click "More info" > "Run anyway".

To quit: press Quit in the page, close the console window, or just close the browser tab (the sim stops by itself a
few seconds later). Keep the "_internal" folder next to the .exe.
Keyboard: WASD/arrows drive, Q/E weapon, Space pause, Enter fight/reset, V 2D/3D, Esc menu.

Play online: press "Host online game" in the side panel and send your friend the link it shows (they open it in
their browser and drive P2). On the same Wi-Fi the network link works; from anywhere, both install Tailscale (free,
tailscale.com) and join the same tailnet. If Windows Firewall asks about NHRL Sim, allow it on private networks.
""",
    "linux": """NHRL Robot Combat Sim (Linux, x86-64)
=====================================

Runs on most desktop distributions from about 2020 on (glibc 2.31 or newer: Ubuntu 20.04+, Debian 11+, Fedora 32+ ...).

1. Extract it:   tar xzf NHRL-Sim-*-linux-x86_64.tar.gz
2. Run it:       "./NHRL Sim/NHRL Sim"
   (or double-click "NHRL Sim" inside the folder, if your file manager runs programs).
   Your browser opens with a loading page, then the game's start screen (a few seconds).

To quit: press Quit in the page, press Ctrl+C in the terminal, or just close the browser tab (the sim stops by itself
a few seconds later). Keep the "_internal" folder next to the program.
Started without a terminal, it logs to ~/.local/state/nhrl-sim/nhrl-sim.log.
If no browser opens, open the address the terminal prints (http://127.0.0.1:8765 or the next free port).
Keyboard: WASD/arrows drive, Q/E weapon, Space pause, Enter fight/reset, V 2D/3D, Esc menu.

Play online: press "Host online game" in the side panel and send your friend the link it shows (they open it in
their browser and drive P2). On the same Wi-Fi the network link works; from anywhere, both install Tailscale (free,
tailscale.com) and join the same tailnet. If you run a firewall (ufw, firewalld), allow the port the page shows.
""",
}


def version() -> str:
    v = os.environ.get("NHRL_APP_VERSION")
    if not v:
        try:
            v = subprocess.run(["git", "describe", "--tags", "--always", "--dirty"], cwd=ROOT,
                               capture_output=True, text=True, check=True).stdout.strip()
        except Exception:
            v = "dev"
    return v.lstrip("v")


def platform_tag() -> str:
    m = platform.machine().lower()
    if sys.platform == "darwin":
        return "mac-apple-silicon" if m == "arm64" else "mac-intel"
    if sys.platform == "win32":
        return "windows-arm64" if m in ("arm64", "aarch64") else "windows"
    return f"linux-{m}"


def run(cmd, **kw):
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run(cmd, check=True, **kw)


def build(ver: str) -> pathlib.Path:
    m = re.match(r"\d+(\.\d+){0,2}", ver)                   # macOS bundle versions must be numeric
    env = dict(os.environ, NHRL_APP_VERSION=m.group(0) if m else "0.0.0")
    run([sys.executable, "-m", "PyInstaller", "--noconfirm", "--clean", "--distpath", DIST, "--workpath", WORK,
         ROOT / "packaging" / "nhrl_sim.spec"], env=env)
    if sys.platform == "darwin":
        app = DIST / f"{NAME}.app"
        run(["codesign", "--force", "--deep", "--sign", "-", app])          # ad-hoc: required on Apple Silicon
        run(["codesign", "--verify", "--deep", "--strict", app])
        shutil.rmtree(DIST / NAME, ignore_errors=True)                     # the bare COLLECT folder; the .app has it all
        return app
    return DIST / NAME


def executable(target: pathlib.Path) -> pathlib.Path:
    if sys.platform == "darwin":
        return target / "Contents" / "MacOS" / NAME
    return target / (NAME + (".exe" if sys.platform == "win32" else ""))


def smoke_test(target: pathlib.Path, port: int = 8799):
    """Start the built app headless, wait for the real server, check a frame, press Quit, and expect a clean exit."""
    exe = executable(target)
    print(f"Smoke test: {exe}", flush=True)
    p = subprocess.Popen([str(exe), "--no-browser", "--port", str(port)])
    base = f"http://127.0.0.1:{port}"
    t0 = time.time()
    try:
        while True:
            if p.poll() is not None:
                raise SystemExit(f"app exited early with code {p.returncode}")
            if time.time() - t0 > 240:
                raise SystemExit("app didn't finish starting in 240 s")
            try:
                with urllib.request.urlopen(base + "/spec", timeout=3) as r:
                    j = json.load(r)
                if j.get("error"):
                    raise SystemExit(f"app failed to start: {j['error']}")
                if "spec" in j:
                    break
            except OSError:
                pass
            time.sleep(0.5)
        print(f"  server up after {time.time() - t0:.1f} s; app mode = {j.get('app')}", flush=True)
        assert j.get("app") is True, "frozen build should run in app mode"
        assert j.get("tiresJit") is True, "compiled tire model (numba) isn't active in the build: see the app log"
        req = lambda path, body: urllib.request.urlopen(urllib.request.Request(
            base + path, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"}), timeout=120)
        with req("/match", {"arena": "12lb", "hType": "benny", "oType": "apollo", "mode": "pn", "opp": "turret"}) as r:
            assert json.load(r)["ok"]
        req("/action", {"action": "play"}).close()
        time.sleep(2)
        with urllib.request.urlopen(base + "/state", timeout=10) as r:
            s = json.load(r)
        assert s["t"] > 0.5, f"sim time only {s['t']}"
        with urllib.request.urlopen(base + "/scene", timeout=30) as r:
            assert len(json.load(r)["geoms"]) > 10
        print(f"  match ran: sim t = {s['t']:.2f} s", flush=True)
        smoke_online(req, base)
        req("/action", {"action": "quit"}).close()
        p.wait(timeout=20)
        assert p.returncode == 0, f"exit code {p.returncode}"
        print("  quit cleanly. Smoke test passed.", flush=True)
    finally:
        if p.poll() is None:
            p.kill()


def smoke_online(req, base: str):
    """Online play: "Host online game" opens a guest listener; a guest (here: through 127.0.0.1 with a forwarding header,
    which the server treats as remote, so no firewall or network is involved) joins with the token, gets the shared
    state stream and drives P2; "Stop hosting" shuts it."""
    from urllib.parse import parse_qs, urlparse
    with req("/online", {"on": True}) as r:
        j = json.load(r)
    assert j["ok"] and j["joinUrls"], f"hosting didn't start: {j}"
    u = urlparse(j["joinUrls"][-1])
    token = parse_qs(u.query)["join"][0]
    guest = f"http://127.0.0.1:{u.port}"
    hdr = {"X-Forwarded-For": "203.0.113.7", "Content-Type": "application/json"}
    with urllib.request.urlopen(urllib.request.Request(guest + "/spec?join=" + token, headers=hdr), timeout=10) as r:
        assert json.load(r)["role"] == "guest"
    try:
        urllib.request.urlopen(urllib.request.Request(guest + "/spec?join=wrong", headers=hdr), timeout=10)
        raise SystemExit("a wrong join token was let in")
    except urllib.error.HTTPError as e:
        assert e.code == 403
    urllib.request.urlopen(urllib.request.Request(guest + "/keys?join=" + token, data=json.dumps(
        {"id": "smoke", "keys": ["arrowup"]}).encode(), headers=hdr), timeout=10).close()
    with urllib.request.urlopen(urllib.request.Request(guest + "/stream?join=" + token, headers=hdr), timeout=10) as r:
        line = r.readline()
    assert line.startswith(b"data: ") and json.loads(line[6:])["guest"] is True, line[:80]
    with req("/online", {"on": False}) as r:
        assert json.load(r)["joinUrls"] == []
    print(f"  online: guest joined on port {u.port}, got the stream, hosting stopped", flush=True)


def zip_it(target: pathlib.Path, ver: str) -> pathlib.Path:
    linux = sys.platform.startswith("linux")
    out = DIST / f"NHRL-Sim-{ver}-{platform_tag()}{'.tar.gz' if linux else '.zip'}"
    out.unlink(missing_ok=True)
    readme = DIST / "HOW TO RUN.txt"
    readme.write_text(HOW_TO_RUN["linux" if linux else sys.platform if sys.platform in HOW_TO_RUN else "win32"],
                      encoding="utf-8")
    if linux:
        # tar keeps the executable bit and any symlinks PyInstaller made (zip files lose them with some extractors)
        with tarfile.open(out, "w:gz", compresslevel=6) as t:
            t.add(target, target.name)
            t.add(readme, readme.name)
    elif sys.platform == "darwin":
        # ditto keeps the bundle's symlinks and code signature intact (zipfile would break the signature)
        stage = DIST / "zip-stage"
        shutil.rmtree(stage, ignore_errors=True)
        stage.mkdir()
        run(["ditto", target, stage / target.name])
        shutil.copy(readme, stage / readme.name)
        run(["ditto", "-c", "-k", "--sequesterRsrc", stage, out])
        shutil.rmtree(stage)
    else:
        with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
            for f in sorted(target.rglob("*")):
                z.write(f, f.relative_to(target.parent))
            z.write(readme, readme.name)
    print(f"Wrote {out} ({out.stat().st_size / 1e6:.0f} MB)", flush=True)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--smoke-test", action="store_true", help="run the built app headless and check a match runs")
    ap.add_argument("--no-zip", action="store_true")
    a = ap.parse_args()
    ver = version()
    print(f"Building {NAME} {ver} for {platform_tag()} with Python {platform.python_version()}", flush=True)
    target = build(ver)
    if a.smoke_test:
        smoke_test(target)
    if not a.no_zip:
        zip_it(target, ver)


if __name__ == "__main__":
    main()
