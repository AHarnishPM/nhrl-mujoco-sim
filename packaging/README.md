# Packaging NHRL Sim as a double-click app

The sim is a Python program that runs a local web server and opens the game in the browser. The packaged app is the same
thing with Python and every library bundled (PyInstaller), so the person you send it to needs nothing installed.

| Platform | You send | They run |
| --- | --- | --- |
| macOS, Apple Silicon (M1–M4…) | `NHRL-Sim-<ver>-mac-apple-silicon.zip` | `NHRL Sim.app` |
| macOS, Intel | `NHRL-Sim-<ver>-mac-intel.zip` | `NHRL Sim.app` |
| Windows 10/11 (x64) | `NHRL-Sim-<ver>-windows.zip` | `NHRL Sim\NHRL Sim.exe` (extract the zip first) |
| Linux x86-64 (glibc 2.31+: Ubuntu 20.04+, Debian 11+, Fedora 32+ …) | `NHRL-Sim-<ver>-linux-x86_64.tar.gz` | `tar xzf` it, then `"./NHRL Sim/NHRL Sim"` |

Each zip has a `HOW TO RUN.txt` with the first-launch steps for unsigned apps (macOS: System Settings → Privacy &
Security → Open Anyway; Windows SmartScreen: More info → Run anyway). Linux gets a `.tar.gz` instead of a zip, so the
executable bit survives extraction. Zips are about 115 MB (the app unpacks to ~310 MB; ~130 MB of that is Numba + LLVM, see Notes).

## Building: GitHub Actions (all platforms)

PyInstaller only builds for the OS and CPU it runs on, so `.github/workflows/build-apps.yml` builds on GitHub's
macOS (Apple Silicon), macOS (Intel), Windows and Linux machines, and smoke-tests each build (starts it headless, runs a
12 lb match for 2 s, presses Quit).

- **A release:** commit, then tag and push. The four downloads appear on the repo's Releases page:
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
  progress; closing it quits. **Linux:** run from a terminal (progress there, Ctrl+C quits) or double-click (logs to a file).
- **Compiled tire model:** the first launch (and the first after an update) compiles it with Numba, about 1.7 s more
  start-up (Apple Silicon: 2.7 s to the game vs 1.0 s later); the result is cached in the log folder's `numba-cache/`.
  The log says `Tire model: compiled (numba …)`; if numba fails it says `Python` and the sim still runs, just slower.
- **Log:** `~/Library/Logs/NHRL Sim/nhrl-sim.log` (macOS), `%LOCALAPPDATA%\NHRL Sim\nhrl-sim.log` (Windows) or
  `~/.local/state/nhrl-sim/nhrl-sim.log` (Linux, `$XDG_STATE_HOME` if set), when there is no terminal. MuJoCo's own `MUJOCO_LOG.TXT` goes in the same folder.
- **Online play:** "Host online game" in the side panel (`POST /online`, run.py `OnlineHost`) opens a second listener on
  all interfaces, on the next free port after the app's (only while hosting, so the firewall asks about incoming
  connections only when someone plays online), and shows the guest links (Tailscale ones if Tailscale is running).
  "Stop hosting" closes it. Guest pages don't count as open pages for quitting. The smoke test hosts, joins as a guest
  (through 127.0.0.1 with a forwarding header, so no network is needed), reads the stream and stops hosting.
- `python run.py --app` gives the same behaviour from source, for testing.
- Not in the app: `--viewer` (MuJoCo's native window), bench/tune, and `models/meshes/huey_legacy`.

## Signing (optional, removes the security warnings)

- **macOS:** an Apple Developer ID ($99/yr). Sign with `codesign --options runtime --sign "Developer ID Application: …"`
  instead of the ad-hoc `-` in `build.py`, then `xcrun notarytool submit … --wait` and `xcrun stapler staple`. In CI,
  the certificate and an app-specific password go in repo secrets.
- **Windows:** an OV/EV code-signing certificate (or Azure Trusted Signing), applied with `signtool` to `NHRL Sim.exe`.

## Notes

- Numba (`requirements-app.txt`) compiles the per-step tire model: ~1.4–1.6x faster sim, results identical to the Python
  version. 0.68.1, except Intel Macs: 0.62.1, the last release with macOS x86_64 wheels (it pulls numpy 2.3). The spec ships
  `hueysim/tires_jit.py` as a real .py (`module_collection_mode`) because numba's cache needs a source file;
  `NUMBA_CACHE_DIR` points at the log folder so nothing is written inside the signed bundle. The smoke test fails if the
  compiled model isn't active. Tested locally on Apple Silicon; the Intel Mac, Windows and Linux builds are checked by CI only.
- mujoco: the app installs `mujoco-core==4.1.0` (the `mujoco` module itself) rather than the `mujoco` meta-package, which in
  4.x also pulls MuJoCo Studio, its wasm build, glfw and PyOpenGL that the app never uses. Same version as `requirements.txt`. **Intel Macs** get `mujoco==3.7.0`: MuJoCo has no x86_64 macOS wheels after 3.10.0.
  Upgrading an existing build venv from 3.x: uninstall `mujoco` first (4.x moved the module into mujoco-core).
- **Linux:** built inside the `python:3.13-bullseye` container (Debian 11, glibc 2.31) rather than straight on the
  Ubuntu runner: a PyInstaller build only runs where glibc is at least as new as on the build machine, so an older build
  machine reaches more distros (the mujoco / numba / numpy wheels need 2.27+). x86-64 only; an ARM Linux build would be one
  more matrix line (`ubuntu-24.04-arm` + an arm64 container) but isn't built. Checked by CI only.
- Windows: some antivirus tools flag new PyInstaller apps. If that happens, unsigned builds have to be allowed by hand;
  signing fixes it.
