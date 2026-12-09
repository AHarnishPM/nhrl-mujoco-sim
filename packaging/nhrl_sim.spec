# PyInstaller spec for the double-clickable NHRL Sim app. Build with `python packaging/build.py` (it calls this).
#   macOS:   dist/NHRL Sim.app   (no Dock icon or terminal: the browser page is the app; Quit button in the page)
#   Windows: dist/NHRL Sim/NHRL Sim.exe + _internal/   (a console window shows progress; closing it quits)
#   Linux:   dist/NHRL Sim/NHRL Sim + _internal/   (run from a terminal, or double-click: then it logs to ~/.local/state/nhrl-sim)
# Builds for the OS and CPU it runs on only: CI (.github/workflows/build-apps.yml) builds each platform.
import os
import pathlib
import sys

from PyInstaller.utils.hooks import collect_data_files, collect_dynamic_libs

ROOT = pathlib.Path(SPECPATH).resolve().parent
NAME = "NHRL Sim"
VERSION = os.environ.get("NHRL_APP_VERSION", "0.0.0")

# Data the sim reads at run time, at the same paths relative to the hueysim package as in the repo
# (model.ROOT = hueysim/..). models/meshes/huey_legacy is unused.
datas = [(str(ROOT / "hueysim" / "web"), "hueysim/web"),
         (str(ROOT / "presets"), "presets")]
for f in sorted((ROOT / "models").rglob("*")):
    if f.is_file() and "huey_legacy" not in f.parts and f.name != ".DS_Store":
        datas.append((str(f), str(f.parent.relative_to(ROOT))))
datas += collect_data_files("trimesh")            # trimesh reads its resources/ at import
datas += collect_data_files("mujoco", includes=["plugin/*", "*.dylib", "*.so*", "*.dll"])
binaries = collect_dynamic_libs("mujoco")

# Not used by the game; keeps the bundle smaller (the native viewer needs glfw + a GL context: not supported in the app)
excludes = ["tkinter", "matplotlib", "IPython", "PIL", "pytest", "mujoco.viewer", "mujoco.mjx", "mujoco.usd",
            "jax", "torch", "pandas", "networkx", "sympy", "lxml", "shapely", "rtree"]

a = Analysis(
    [str(ROOT / "run.py")],
    pathex=[str(ROOT)],
    binaries=binaries,
    datas=datas,
    hiddenimports=["hueysim.server", "hueysim.sim", "scipy.spatial", "trimesh"],
    excludes=excludes,
    noarchive=False,
    # numba caches compiled code next to a real source file (keyed on its path and mtime): ship tires_jit as a .py,
    # not only inside the PYZ, so the kernel compiles once (~1 s) and later launches load it from NUMBA_CACHE_DIR
    module_collection_mode={"hueysim.tires_jit": "py"},
)
pyz = PYZ(a.pure)

mac = sys.platform == "darwin"
exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name=NAME,
    console=not mac,             # Windows: keep the console (progress + close-to-quit); macOS: a .app with no terminal; Linux: no effect
    argv_emulation=False,
    upx=False,
)
coll = COLLECT(exe, a.binaries, a.datas, name=NAME, upx=False)

if mac:
    app = BUNDLE(
        coll,
        name=f"{NAME}.app",
        bundle_identifier="edu.cornell.crc.nhrlsim",
        version=VERSION,
        info_plist={
            "CFBundleShortVersionString": VERSION,
            "CFBundleVersion": VERSION,
            "LSUIElement": True,          # no Dock icon: there is no window, the browser tab is the UI
            "NSHighResolutionCapable": True,
            "LSMinimumSystemVersion": "11.0",
        },
    )
