# Packaging NHRL Sim as a double-click app

The sim is a Python program that runs a local web server and opens the game in the browser. The packaged app is the same
thing with Python and every library bundled (PyInstaller), so the person you send it to needs nothing installed.

| Platform | You send | They run |
| --- | --- | --- |
| macOS, Apple Silicon (M1–M4…) | `NHRL-Sim-<ver>-mac-apple-silicon.zip` | `NHRL Sim.app` |
| macOS, Intel | `NHRL-Sim-<ver>-mac-intel.zip` | `NHRL Sim.app` |
| Windows 10/11 (x64) | `NHRL-Sim-<ver>-windows.zip` | `NHRL Sim\NHRL Sim.exe` (extract the zip first) |

Each zip has a `HOW TO RUN.txt` with the first-launch steps for unsigned apps (macOS: System Settings → Privacy &
Security → Open Anyway; Windows SmartScreen: More info → Run anyway). Zips are about 70–90 MB (the app unpacks to ~180 MB).

## Building: GitHub Actions (all platforms)

PyInstaller only builds for the OS and CPU it runs on, so `.github/workflows/build-apps.yml` builds on GitHub's
macOS (Apple Silicon), macOS (Intel) and Windows machines, and smoke-tests each build (starts it headless, runs a
12 lb match for 2 s, presses Quit).

- **A release:** commit, then tag and push. The three zips appear on the repo's Releases page:
  ```bash
  git tag v0.1.0 && git push origin v0.1.0
  ```
- **A test build:** GitHub → Actions → "Build apps" → Run workflow. The zips are under the run's Artifacts.

The repo is public, so anyone can download a Release's zips without a GitHub account: send them
https://github.com/AHarnishPM/nhrl-mujoco-sim/releases/latest. (Artifacts from a manual run need a GitHub login.)

## Building locally (this computer's platform only)

```bash
uv venv --python 3.13 .venv-app        # or: python3.13 -m venv .venv-app
uv pip install --python .venv-app/bin/python -r packaging/requirements-app.txt
.venv-app/bin/python packaging/build.py --smoke-test
```

Output: `dist/NHRL Sim.app` (or `dist/NHRL Sim/` on Windows) and `dist/NHRL-Sim-<ver>-<platform>.zip`. Use a clean
venv: anything else installed in it (matplotlib, Pillow, …) can end up in the bundle.

## How the app behaves (run.py `--app`, on automatically when frozen)

- **Start:** a tiny loading server answers on the port at once and the browser opens a "Starting…" page; mujoco is
  imported and the robots calibrated after that, then the real server takes the port and the page reloads into the game.
  If startup fails, the error and the log path show on that page.
- **Port:** 8765, or the next free one. Double-clicking again while it runs just reopens the page.
- **Quit:** a Quit button in the side panel and on the start screen. Closing the last tab also quits: each page registers
  a random id (`/hb?id=`, on load and every 15 s, hidden tabs too) and unregisters on `pagehide` (`sendBeacon('/bye?id=')`).
  When no page is left for 6 s the app exits, so a reload (old id out, new id in, in either order) keeps it running. A page
  not heard from for 3 min (browser killed: no goodbye) is dropped. If no page ever opens, it exits after 3 min.
  Tested: reload keeps it running; closing the tab in real Chrome quits in ~7 s. (Claude's in-app browser pane closes tabs
  without a `pagehide`, so there only the 3 min fallback applies.)
- **macOS:** no Dock icon or window (`LSUIElement`); the browser tab is the app. **Windows:** a console window shows
  progress; closing it quits.
- **Log:** `~/Library/Logs/NHRL Sim/nhrl-sim.log` (macOS) or `%LOCALAPPDATA%\NHRL Sim\nhrl-sim.log` (Windows), when there
  is no terminal. MuJoCo's own `MUJOCO_LOG.TXT` goes in the same folder.
- `python run.py --app` gives the same behaviour from source, for testing.
- Not in the app: `--viewer` (MuJoCo's native window), bench/tune, and `models/meshes/huey_legacy`.

## Signing (optional, removes the security warnings)

- **macOS:** an Apple Developer ID ($99/yr). Sign with `codesign --options runtime --sign "Developer ID Application: …"`
  instead of the ad-hoc `-` in `build.py`, then `xcrun notarytool submit … --wait` and `xcrun stapler staple`. In CI,
  the certificate and an app-specific password go in repo secrets.
- **Windows:** an OV/EV code-signing certificate (or Azure Trusted Signing), applied with `signtool` to `NHRL Sim.exe`.

## Notes

- mujoco is pinned to 3.7.0 in `requirements-app.txt`, the version used day to day. 4.x changes the package layout
  (`mujoco-core` / `mujoco-studio`); test a build before moving to it.
- Windows: some antivirus tools flag new PyInstaller apps. If that happens, unsigned builds have to be allowed by hand;
  signing fixes it.
