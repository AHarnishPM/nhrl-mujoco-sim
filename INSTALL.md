# Installing the NHRL MuJoCo sim

You need Python 3.10 or newer (tested on 3.13) on macOS, Linux or Windows, plus a web browser.
You don't need a GPU or a compiler: every dependency installs from prebuilt wheels.

## 1. Unzip

Unzip `nhrl-mujoco-sim.zip` anywhere. It creates a folder called `huey-mujoco-sim/`.

## 2. Create a virtual environment and install

macOS / Linux:

```bash
cd nhrl-mujoco-sim
python3.13 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt -r requirements-fast.txt
```

Use Python 3.13 (from python.org) if you can; 3.10+ works. If `python3` is Anaconda's (check with
`python3 --version`), name the version as above so the venv doesn't inherit it.

Windows (PowerShell):

```powershell
cd nhrl-mujoco-sim
py -3.13 -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt -r requirements-fast.txt
```

If PowerShell refuses to run `Activate.ps1`, run
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once and try again.

`requirements.txt` installs four packages: `mujoco`, `numpy`, `scipy` and `trimesh`. That is
everything the sim needs.

**Faster (included above):** `requirements-fast.txt` adds Numba, which compiles the tire
model (the biggest Python cost per physics step). Same results bit for bit; about 1.3–1.7× faster
overall, most at close range. If Numba is missing, or doesn't support your numpy yet, the sim
quietly uses the Python version. `NHRL_NO_JIT=1` forces the Python version.

## 3. Run

```bash
python run.py
```

This builds the model, calibrates the drive (a few seconds) and opens the control panel at
<http://127.0.0.1:8765>. Stop it with Ctrl+C. Next time, activate the venv (step 2's `source` /
`Activate.ps1` line) and run `python run.py`.

Useful options:

| Command | What it does |
| --- | --- |
| `python run.py --port 9000` | use another port (if 8765 is taken) |
| `python run.py --no-browser` | don't open a browser tab |
| `python run.py --config presets/bink_pn_tuned.json` | start from saved settings |
| `python run.py --viewer` | also open MuJoCo's native window (on macOS, run `mjpython run.py --viewer`) |

The browser panel has its own 3D view (button or V key), so you only need `--viewer` if you
want MuJoCo's native window. Driving keys and robot/arena selection are covered in the README.

## Optional: tool scripts

These are only needed to import new robot CAD, regenerate floor textures or tune gains:

```bash
pip install -r requirements-tools.txt
```

This adds `fast-simplification`, `Pillow`, `opencv-python`, `cascadio` (STEP import) and `optuna`
(the default sampler for `python -m hueysim.tune`). For tuning alone, `pip install optuna` is enough.

## Troubleshooting

| Problem | Fix |
| --- | --- |
| `launch_passive requires that the Python script be run under mjpython` (macOS) | Run `mjpython run.py --viewer`, or drop `--viewer` and use the browser's 3D view |
| `Address already in use` | Another copy is running, or the port is taken: close it or use `--port 9000` |
| The 3D view stays blank | Your browser needs WebGL (any current Chrome, Firefox, Safari or Edge has it). Use the 2D view meanwhile |
| `ModuleNotFoundError: mujoco` | The venv isn't active: run the `source .venv/bin/activate` (or `Activate.ps1`) line again |
| The sim runs slower than real time | Lower **Sim speed (× real time)** in the panel. Don't raise the timestep above 0.2 ms: the gyro goes unstable |
