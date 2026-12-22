# CLAUDE.md — NHRL MuJoCo combat-robot guidance sim

Context file for Claude (or a person) picking up this project. It is a compressed record of the
original design conversation (Dec 2026, Aaron + Claude): what exists, why it's built the way it
is, what was measured, and what's still open. Read this first. Then use `README.md` for user-facing
docs and `INSTALL.md` for setup. The longer write-ups are in `docs/reports/`.

---------------------------------------------------------------------------------------------------

## 1. What this is and who it's for

- **Team:** Combat Robotics at Cornell (CRC), Autonomous subteam. Aaron led it for two years and now
  supports the new leads. Robots compete at **NHRL** (National Havoc Robot League).
- **Goal:** a tunable test bench for the team's **autonomous drive logic**. The real pipeline uses an
  overhead camera, detects both robots, and a Python controller (`ram_ram`) drives our robot into
  the opponent. The sim lets you compare and tune guidance laws (current PID pointing,
  proportional navigation (PN), intercept/lead pursuit) against scripted or human-driven
  opponents, with realistic drive and **weapon-gyro** physics.
- **Robots:**
  - Huey: the original 3 lb autonomous robot.
  - **Bink:** a 3 lb Peter Bar Kit (PBK) vertical spinner, now the main autonomous platform.
  - **Apollo:** a 12 lb vertical spinner built by the Kinetic subteam.
  - **Benny R. Johm** ("Benny", "BRJ"): a 12 lb invertible hub-motor drum by the Kinetic subteam
    (built 2024–25, weapon revamped 2025–26).
  - **Nardo**: an 18 lb-class (15.65 lb fork config modelled) cleated **shuffler** (cam-driven walking treads, no wheels) with a
    4-bar lifter, by the Sportsman subteam (2024, revamped 2025).
  - **Jörmungandr** ("Jorm"): an 11.86 lb one-tooth vertical spinner by the Sportsman subteam (Fall 2025), same drive as Apollo/Benny.
  - **Beater B. Barker** ("Beater"): a 14.1 lb (minibot bonus) beater-bar vertical spinner by the
    Kinetic subteam (2023–24) with a **counter-rotating anti-gyro flywheel** on its own motor.
  - **Mech Tyson**: a 3 lb vertical spinner by CRC "Team 5" (Dec 2026): two-tooth bar behind a full-width wedge, belted 4WD.
- **Two sims exist:**
  1. `html_sandbox/*.html` is a single-file kinematic browser game, built first. It's for fast
     what-ifs and has no real physics.
  2. **The MuJoCo sim (this package)** has a CAD-based robot registry, a motor/ESC/battery model,
     belts, tires and weapon gyro. It's run from a browser control panel (2D + three.js 3D).

### Aaron's priorities and working style (follow these)
- **Drive physics plus weapon gyro matter most.** Impact physics doesn't: without modelling armor
  compression you can't get impacts right, so don't spend effort there. "The only real thing I care
  about from weapon physics is the gyro that affects drive."
- Model the weapon as a spinning hinge joint. Belts don't need to be simulated for the weapon (the
  drive belts are modelled as equality couplings, which is fine).
- **Don't automate weapon spin-up/down logic.** He wants manual weapon-power sliders (keys Q/E etc.).
  His real strategy is to lower weapon speed while navigating and raise it before a straight-line
  attack.
- 3-minute matches are informational. Evaluate **from a starting state to the first hit or two**,
  not whole matches.
- **Stop and let him playtest** before any big retune after a physics/model change.
- Give frequent short progress updates on long tasks.
- Ask before spending time on BrettZone match videos (only if the sim looks "super out of whack").
- He'll provide CAD (Fusion), design reports and BOMs for new robots. Robots come in configs
  (wedge / fork / hammersaw …) that should become separate selectable robot ids.
- Accuracy target: "as close to real life as possible" from the BOM, the electronics datasheets and
  the reports. When a number is a guess, say so (in `robot.json` notes and the README).

---------------------------------------------------------------------------------------------------

## 2. Quick start

```bash
python3.13 -m venv .venv && source .venv/bin/activate      # once (then just `source .venv/bin/activate`)
pip install -r requirements.txt -r requirements-fast.txt   # mujoco 4.1.0, numpy, scipy, trimesh + numba (compiled tires)
python run.py                            # game at http://127.0.0.1:8765 (start screen: arena, P1 / P2 robots + drivers)
python run.py --tuning                   # the tuning panel (ours vs opponent, stats per mode), as before Dec 6 2026
python run.py --config presets/bink_pn_tuned.json
python -m hueysim.bench --scen bink:turret,box3:evade --secs 30 --seeds 2 --jobs 4
python -m hueysim.tune --mode pn --budget 60 --jobs 4 --out tuned.json
# per-robot PN profile (Optuna TPE; resumable; writes presets/pn/<robot>_<arena>.json):
caffeinate -ims python -m hueysim.tune --mode pn --robot benny --arena 12lb --fixed hWpn=0.65 --budget 80 --jobs 7 --profile
python -m hueysim.tune --mode pn --robot benny --arena 12lb --fixed hWpn=0.65 --validate-only --top 8 --val-seeds 4 --jobs 7 --profile
python tools/dev/characterize_robot.py apollo        # wheel loads, weapon rpm, top speed, gyro turns
```
Tools need `pip install -r requirements-tools.txt` (fast-simplification, Pillow, opencv, cascadio, optuna).
Tuning needs `optuna` (default sampler). Batch workers set `NHRL_HEADLESS=1` (no visual meshes: same
physics, ~130 MB per worker instead of 550–780 MB). Aaron's Mac: MacBook Air M2, disk nearly full, so
use `--jobs 7` (6 if the panel is open too) and keep it plugged in.
Tested (Dec 6 2026, the repo's `.venv`): Python 3.13.12 (python.org build), mujoco 4.1.0, numpy 2.5.5, numba 0.68.1,
scipy 1.18.1, trimesh 5.2.2, optuna 5.1.0. **Activate `.venv` first:** on Aaron's Mac a bare `python`/`python3` is anaconda's
3.11 (numpy 2.2, no working numba), which runs the sim noticeably slower. `.claude/launch.json` uses `.venv/bin/python`.
Measured (Dec 6 2026): Python 3.13 vs 3.11 makes no difference with numba (both ~4.5x real time, Bink vs Bink); numba is what
matters. Scores were identical across 3.11/3.13 and numba on/off.
On macOS the native `--viewer` needs `mjpython`. The browser 3D view (V key) replaces it.

---------------------------------------------------------------------------------------------------

## 3. Repository map

```
run.py                      entry: builds Sim, starts Runner thread + HTTP server (ui "game" default / "tuning" with --tuning), optional native viewer
hueysim/
  params.py                 every slider (SPEC): key, type, range, default, apply:"reset" (rebuild) vs live
                            + per-slot physics sliders generated from model.SLOT_KEYS; legacy-key upgrade()
  model.py                  robot registry (models/robots/*/robot.json), ARENAS, motor/weapon math,
                            MJCF builder build_xml(P), outline() for 2D drawing, weapon_u() throttle map
  sim.py                    Sim: build/apply_live/calibrate, camera model, control tick, contact scoring,
                            hit/flip/energy stats, adaptive timestep, snapshot() for the UI; drivers for both slots
  damage.py                 weapon bite (impulse per tooth catch) + damage (hit points, wheels, KO)
  tires.py, tires_jit.py     tire/slider/foot friction outside MuJoCo's solver; optional Numba kernel for the tire loop
  control.py                Python port of the team's ram_ram (PID, Estimator, Ram: legacy/pn/intercept)
  opponents.py              scripted opponents + keyboard_command() (PVP-aware)
  server.py                 stdlib ThreadingHTTPServer: UI, /state, /param, /keys, /action, /config, /match, /robots,
                            /scene, /mesh/<id>, /floor/<png>, /vendor/<js>, /stream (SSE state push); host/guest roles (--online)
  bench.py                  headless scenario evaluation (points/min), sweeps
  tune.py                   gain search (Optuna TPE default / random), resume from log, --validate-only, --profile
  web/index.html            control panel (2D canvas + three.js 3D view); web/vendor = three.js 0.170 (MIT)
models/
  robots/<id>/robot.json    bink, bink_noplow, box3, box12 (placeholder), apollo, benny, beater, mommy_issues, nardo_fork, jormungandr, mech_tyson
  meshes/bink/, meshes/apollo/, meshes/benny/, meshes/beater/, meshes/jormungandr/, meshes/mech_tyson/   visual STLs + convex collision hulls (col_*.stl) + derived json
  meshes/huey_legacy/       old Huey meshes (unused)
  textures/nhrl_floor_{3lb,12lb}.png   floors rebuilt from real footage (section 9)
presets/                    bink_pn_tuned.json, bink_legacy_tuned.json, bink_tuning_raw.json, old_huey_model/
presets/pn/                 PN profiles per robot + arena: bink_3lb.json, benny_12lb.json (auto-loaded by the panel)
tuning_runs/                (gitignored) tuning logs: <mode>_<robot>_<arena>.jsonl, *_recheck.json, console output
tools/
  robot_import/build_apollo.py     CAD STL -> Apollo model (picks parts by component id)
  robot_import/build_benny.py      CAD STEP -> Benny model (picks parts by CAD name, CAD colours): use this as the template
  robot_import/build_beater.py     CAD STEP -> Beater model (imports Benny's helpers; BOM masses; mirrors missing parts)
  robot_import/build_nardo.py      CAD STEP -> Nardo fork config (walker treads, 4-bar lifter, feet; rebuilds the side walls, moves the battery)
  robot_import/build_jormungandr.py CAD STEP -> Jörmungandr fork config (drops stray hammersaw plates/mold/duplicate uprights; BOM + guessed electronics masses)
  robot_import/build_mech_tyson.py CAD STEP -> Mech Tyson (drops the stacked billet copy; BOM motors + guessed materials/electronics)
  robot_import/build_bink.py       kit STEP -> bink + bink_noplow (both front armor configs; part names from the STEP records)
  robot_import/split_hulls.py      cuts a single hull of a concave plate into slabs from the visual mesh (Apollo's uprights, when the STL isn't at hand)
  robot_import/build_mommy.py      CAD STEP -> Mommy Issues (arm weapon, floor sliders, paint by face normal from the render)
  floor_reconstruction/            homography/clean/render helpers used to make the floors
  make_floor.py                    procedural fallback floor
  dev/characterize_robot.py        physics sanity check for any robot id
html_sandbox/               bink_guidance_sim.html (current), huey_guidance_sim.html (older)
docs/reports/               bink_mujoco_tuning_report.md, huey_html_slider_effects_report.md
docs/sources/               the team's Kinetic semester reports (Fall 2023 – Spring 2026) and BOMs (PBK, Apollo,
                            Beater, Mech Tyson) the robots were built from, + notes (nardo, jormungandr, mech_tyson); see docs/sources/README.md. CAD files are not in git
INSTALL.md, README.md, requirements*.txt
```

---------------------------------------------------------------------------------------------------

## 4. Conventions (get these right or everything breaks)

- **Units:** SI inside MuJoCo; the UI speaks ft, ft/s and deg/s.
- **Body frame:** +x forward, +y left, +z up. Origin on the floor (z = 0 at the wheel contact).
- **CAD import frames:**
  - Fusion STL exports have been in inches. Apollo was x lateral, y up, z forward, so
    body = (z − z0, x, y − y_ground) × 0.0254 and CAD +x = robot **left**.
  - Always confirm the frame by checking where the weapon and forks are.
- **Camera / control frame (matches the real pipeline):**
  - 700 px = arena width, whatever the arena. That's 87.5 px/ft in the 8 ft cage and 43.75 px/ft
    in the 16 ft cage.
  - Image y points down; orientation is CCW in degrees.
  - `control.PXFT` is a **module attribute** changed by `set_arena_ft()`. Never
    `from control import PXFT`.
  - Gains that are per pixel (the speed PIDs) are therefore half as strong in the 16 ft cage.
    Angle gains are unaffected.
- **Camera centre ≠ body origin:** `footprint()` gives `cam_offset`, the centre of the footprint
  bbox, which is what the CV sees.
- **Slots:** our robot is slot `h` (body name `huey`), the opponent is slot `o` (body `opp`). Every
  per-robot slider is `h<Key>` / `o<Key>` from `model.SLOT_KEYS`: Mass, BattV, DriveKv, DriveGear,
  DriveR, DriveEff, DriveIlim, TireMu, WpnKv, WpnR, WpnIlim, WpnRatio, WpnDrag, FlyKv, FlyR, FlyIlim,
  FlyRatio, FlyDrag. Throttles are `hWpn`/`oWpn` and `hFly`/`oFly` (default 0.75). Picking a robot
  loads its spec values into that slot (`slot_defaults`). The server returns the changed keys so
  the UI updates.
- **Geom naming (scoring depends on it):**
  - `{p}_c_body_*`, `{p}_c_wedge_*`, `{p}_c_weapon_*` are collision parts, scored as body / wedge /
    weapon.
  - `{p}_t_<wheel>` are tire cylinders; `{p}_vis` is the visual mesh.
  - Joints are `{p}_<wheel>_j`, `{p}_wpn_j` and `{p}_fly_j`. Actuators are `{p}_drive_l`,
    `{p}_drive_r`, `{p}_weapon`, `{p}_flywheel`. Every robot gets a fly body/joint/actuator (a
    massless dummy when it has no flywheel) so indices stay fixed.
- **Collision bitmasks:** bit 1 = robots and walls, bit 4 = floor. Floor contype/conaffinity is 4;
  robot parts default to 5. Weapon geoms are 5 or 1 depending on `wpnFloor` (whether the weapon
  can touch the floor).
- **Friction:** MuJoCo takes the **max** of two geoms' frictions, so the floor plane is set very low
  (0.05) and tire μ lives on the tires. Walls and the roof have `priority=1` so `bodyMu` wins there.
  This fixed robots "climbing walls in reverse". Tire friction on the floor no longer goes through
  MuJoCo at all (next bullet).
- **Walker feet (Nardo):** feet are box geoms (contype 1, conaffinity 0) with normal-only floor pairs; `Tires._feet` applies the cleat model to each
  tread body. **`<pair>` elements do NOT inherit geom-default solref/solimp**: the foot pairs set a stiff `solref="0.003 1" solimp="0.95 0.99 0.001"`
  explicitly (soft defaults made the robot sink 5 mm and walk slowly).
- **Tire model (`hueysim/tires.py`, Dec 2026):** MuJoCo's convex contact pushes *sliding* contacts
  apart (one-step normal spike ~50× weight, then ~10 ms airborne) under every solver setting tried,
  so skidding wheels chattered, driven wheels spun up in the air and robots lost ~30% of their
  sideways grip ("icy" floor, fake pitch bob). Now:
  - Tire-floor contacts are normal-only (`<pair condim="1">` in `build_xml`; tire geoms contype 1).
  - After every `mj_step`, `Tires.update` applies regularised Coulomb friction per tire (friction
    ellipse, backward-Euler so it's stable), via `xfrc_applied` with a one-step lag.
    eps = max(`tireCreep`, `tireSlip` × wheel ground speed).
  - **Always advance the sim with `tires.step(m, d, tires, n)`**, never bare `mj_step`
    (Sim.step, calibrate, characterize_robot.py).
  - Speed (Dec 6 2026): `Tires.update` was the biggest Python cost per step (31 µs vs mj_step 26 µs for Bink vs Bink).
    Now it's a lean pure-Python loop (19 µs; plain floats, one pass over the contact list) plus an **optional Numba
    kernel** `hueysim/tires_jit.py` (3 µs; `requirements-fast.txt`; `NHRL_NO_JIT=1` turns it off; falls back to Python
    if numba is missing or fails). The two paths are **bit-identical**: keep the same operations in the same order in
    both, and use `math.sqrt` rather than `** 0.5` (Numba lowers `** 0.5` to a hardware sqrt; libm `pow` can differ in the last bit).
    Not in the packaged app yet (Numba's disk cache needs a writable source tree).
  - Rubber: the robot's TireMu both ways. **Cleats** (wheel `"tread": "cleat"`: Apollo rears,
    Benny and Beater all four): μ = slide + (peak − slide)·exp(−(v_slip/v_break)²),
    v_break = max(`cleatBreakV`, `cleatBreakSlip` × vroll). Peak `cleatMuLong` 1.3 / `cleatMuLat` 1.2
    (teeth set in the wood); sliding `cleatSlideLong` 1.1 / `cleatSlideLat` 0.85. All estimates.
    Aaron: sliding cleats still grip ("light scratching", they rip chunks out of the plywood
    wherever they drive), so sliding keeps most of the grip.
  - Cleat plates (Ti, 20 teeth in claw pairs: hooked + slender) are nearly bidirectional, so no
    forward/reverse asymmetry is modelled. Aaron: the hooked side faces the same way on every
    wheel, rearward at the contact patch. The CAD had Benny rr, Beater fl + rr and Jörmungandr rl flipped; the
    build scripts mirror them (`FLIP_CLEATS`).
  - Big drifts at speed are real physics (turn radius v²/(μg) ≈ 12 ft at 20 ft/s). Aaron watched
    Benny film: at that speed it really is slippery; the team drives slow on purpose.
- **robot.json schema** (see `models/robots/apollo/robot.json`):
  - Identity and meshes: `id` (defaults to the folder name), `name`, `class` (3lb/12lb),
    `mesh_dir`, and either `visual_mesh` (one mesh, drawn in the slot colour: ours grey, theirs
    blue) or `visual_parts` (`[{mesh, rgba}]`, the robot's real paint). Wheels and the weapon take
    `mesh` or `visual_parts` the same way.
  - `team_markers`: body-frame positions of small discs (`[x, y, z]`, or `[x, y, z, nx, ny, nz]` to lie on a slope),
    red for ours and blue for theirs. Painted
    robots need these, because two identical painted robots are otherwise indistinguishable in 3D.
  - `collision`: `body_hulls`, `wedge_hulls`, `body_boxes`.
  - `footprint`: `x[min,max]`, `half_width` in the driving pose (lifters stowed): its centre is the point the camera reports.
  - Mass: `mass_lb`, `chassis_com_cad` (body frame, metres), `chassis_inertia_full` with
    `chassis_mass_nominal` (preferred; scaled with the mass slider), or the `chassis_inertia_box`
    fallback, plus `extra_masses`.
  - `wheels[]`: `name`, `side`, `driven`, `pos`, `radius`, `half_width`, `mass`, `mesh`,
    `mesh_offset`, optional `belt_ratio`, optional `tread` (`rubber` default / `cleat`). Non-driven wheels are coupled to the driven wheel on the
    same side by an equality joint: this wheel's angle = `belt_ratio` × the driven wheel's
    (default 1; Benny's front wheels are 27/37).
  - `drive`: `kv`, `gear`, `R`, `eff`, `ilim`, `battV`, `tireMu`.
  - `weapon`:
    - `type` is `vertical`, `arm` (a swinging hinge: Mommy Issues, see section 6) or `none`. Arm-only:
      `range` (deg, the servo hard stops), `control: "servo"`, `servo` {`stall_torque` N·m,
      `speed_s_per_60`, `band_deg`, `armature`, `damping`}, `sign_y` (2D drawing).
    - `axle` and `axis` are in the body frame. `[0,-1,0]` means the front of the blade goes up.
    - Mass properties: `mass`, `inertia` (3×3 about the axle), `tip_r`, `teeth` (teeth reaching tip_r:
      Apollo/Jörm 1, the rest 2; drives the bite depth), `half_width`.
    - Geometry: `hulls` (in the weapon body frame, origin at the axle) and `mesh`.
    - Motor: `kv`, `R`, `ilim`, `ratio`, `drag`, and optionally `throttle_map`.
  - Optional `team_marker_r` (disc radius, default 0.022 m).
  - Optional `hp_j`: hit points (J of absorbed hit energy); default by class, 3 lb 600 / 12 lb 6000.
  - Optional `sliders` (`[{name, pos, radius}]`, body frame: sphere centre): floor sliders, friction from
    `sliderMu` via `tires.py`.
  - Optional `flywheel` (Beater): `axle`, `axis` (opposite the weapon's), `mass`, `inertia`,
    `visual_parts`, motor `kv`, `R`, `ilim`, `ratio`, `drag`, optional `throttle_map`. Visual only
    (no collision); its mass is taken out of the chassis like the weapon's.
  - Optional `walker` (Nardo): `ecc` (cam eccentricity, m), `shaft_armature`, `shafts[]` (driven rear + coupled front per side), `treads[]`
    (`pin`, `pin_off`, `mass`, `com`, `inertia`, `feet`, `visual_parts`). `wheels` is empty; the driven map uses the shaft names `wl`/`wr`.
  - `weapon.type: "fourbar"` (Nardo lifter): same slider/servo handling as `arm`, plus `slider_deg` (slider 0..1 → crank degrees),
    `com`, `linkage` (coupler and rocker bodies) and `closure` (the `connect` that closes the loop).
- **Weapon COM is put exactly on the axle.** The inertial pos is 0. A real 2 mm CAD imbalance at
  13k rpm would make about 4.7 kN of fake vibration.

---------------------------------------------------------------------------------------------------

## 5. Physics model — what's modelled and the lessons learned

- **Integrator / step:** `implicit` integrator.
  - Timestep is 0.2 ms when the robots are apart and 0.1 ms within `nearDist` (1.2 ft) of contact **while a
    spinning weapon can reach the other robot** (`Sim._spinner_in_reach`: weapon > 50 rad/s and its tooth circle
    within 5 cm of the other robot's collision-geom bounding spheres; checked every 1 ms; `fineSpin` = off restores
    the old rule). Fast teeth need the fine step so they don't pass through plates; pushing, lifting (Nardo,
    Mommy Issues) and arm contact run at 0.2 ms, about 2× faster (Dec 2026, Aaron reported lag when lifting).
  - Per-step Python is kept lean: `_scan_contacts` filters the contact list with one lookup-table index
    (`_interest`, ours-theirs and ours-wall pairs) and loops over the few left; `tires._sliders` uses scalar maths
    (`np.cross` on 3-vectors costs ~20 µs in numpy 2.x: don't use it in per-step code).
  - **Above 0.2 ms the gyro goes numerically unstable.** An early "gyro instability" turned out to
    be a numerical artifact of `implicitfast` at 0.25 ms.
  - With these settings the sim runs at about real time with two robots.
- **DC motor + ESC current limit**, via MuJoCo `general` actuators with affine gain/bias:
  - torque = eff·G·Kt·(u·V − G·Kt·ω)/R, with Kt = 60/(2π·kv).
  - `forcerange` = ESC current limit × Kt × G × eff.
  - u is the control in [−1, 1].
  - R should include the battery's internal resistance and wiring, not just the motor.
- **Weapon drag:** linear joint damping, set from "% of no-load speed lost" (`WpnDrag`). Use it to
  match measured rpm.
  - Check whether the measured plateau is **voltage- or current-limited**. The steady current
    without a limit is ≈ drag% × V/R. Apollo's (~75 A) is under its 120 A limit. Benny's would be
    ~270 A, so its plateau is set by the ESC limit and drag is fitted so that limit × Kt = d·ω at
    13,200 rpm. That ~1.8 kW also matches Benny's measured 3,600 mAh per 3 min at top speed.
  - `weapon_steady_omega` takes the current limit into account: min(gain·u/(slope+d), limit/d).
- **`weapon_u(spec, stick)`:** if the spec has a `throttle_map` (stick → motor drive fraction), the
  slider means stick %. Apollo's map values are also fractions of full speed (linear, unlimited
  model). Benny's are drive fractions chosen to hit the measured rpm with the current limit.
  Other robots stay linear.
- **Gyro:** it isn't scripted. It emerges from rigid-body dynamics of the spinning weapon body.
  - Rule of thumb: a side lifts when yaw rate × L > m·g·(half track), with L = I·ω.
  - Turning yaw × lateral L gives a **roll** torque, so one side lifts.
  - Measured Bink turn cap ≈ 111/(power + 0.011) °/s, i.e. ∝ 1/weapon power. The HTML sandbox
    uses this formula.
- **Anti-gyro flywheel:** a second hinge body on the weapon axle spinning the other way, with its own
  motor/ESC model and drag (`flywheel_prms`, `flywheel_steady_omega`, `weapon_u(spec, u, "flywheel")`).
  Cancellation = I_f·ω_f / (I_w·ω_w), shown in the HUD (`snapshot` H/O `flyRpm`, `cancel`).
  `characterize_robot.py` prints rpm/cancellation and turn tests with the flywheel off and at 75%.
- **Drive belts:** non-driven wheels are equality-coupled to the driven wheel on the same side.
  Apollo is 1:1 (front driven). Bink's fronts are 1:1 and its rears 17T → 20T (`belt_ratio` 0.85). Benny drives the **rear** wheels and belts to the front
  at 27T → 37T (`belt_ratio` 0.730), so its 50 mm front wheels roll ~8% slower than the 39.6 mm
  rear cleats and scrub, like the real robot.
- **Calibration** (`Sim.calibrate`, used by intercept and PN for speed/turn scaling): a straight run
  down the middle fits v(t) = vmax(1 − e^(−t/τ)). The result is capped at the motor no-load speed,
  so a short run in a big cage doesn't underestimate it. Spin rate is measured with the weapon at
  the current power. It recalibrates at round reset when its inputs have changed (marked dirty), not
  on every slider move.
- **Cage:** closed box: walls 0.6 m (3 lb) / 1.2 m (12 lb), plus an invisible roof. Before this,
  robots got thrown over 8" walls. Floor: ¾" plywood painted with Behr Pro i300 dead-flat (NHRL
  wiki).
- **Scoring is contact-type based** (section 8). Hit detection uses the contact point and parts, a
  new-contact rising edge (≥ 50 ms gap) and pre-impact velocities from history. An old "hit" check
  also required closing speed > 1.5 ft/s, which stopped grinding/pushing from being counted as hits.
- **Weapon bite + damage (`hueysim/damage.py`, Dec 2026).** Aaron asked for "more bite" and damage after
  all. The impact-physics caveat in section 1 still holds (no armour compression); these are tunable
  models, not first-principles physics.
  - Why: the tooth moves 6–15 mm per step, so it can't catch edges. Measured baseline (stock scenarios):
    the weapon lost 12–39% of its energy per hit (median), but only 3–8% of that reached the target as
    motion; the soft contact ate the rest.
  - Bite: per tooth pass (T = 2π/(ω·teeth)) while the weapon touches the other robot, bite = radial
    closing speed into the weapon circle (relative to the attacker chassis, using **qvel from before the
    step**, because that step's soft contact has already shoved the target) × T. bite < `biteMin` = skim
    (soft contact as before). Else impulse λ = `biteK`·f·λ_plastic along the tooth's relative velocity at
    the contact, through G = J_weapon − J_target and M⁻¹ (mj_solveM), so the weapon slows, the target flies
    and the attacker recoils, with momentum conserved. On a catch qvel is reset to the pre-step value first, and
    the weapon geoms' contype/conaffinity go to 0 for 0.6 T (restored by `Bite.reset()` at every round
    reset). Arms/lifters don't bite.
  - Result (median per hit, off → on): Apollo vz 1.4 → 4.2 m/s, rpm drop 22 → 39%; Benny vz 1.9 → 2.6 m/s;
    Bink opp flips/min 2.3 → 6.8. Target KE stays ~5–10% of the weapon energy lost: that's correct for a
    light tooth into a heavy robot (the rest is the "damage" energy). No measurable slowdown.
  - Damage: E = λ·v − ½λ²·w (energy the impulse dissipates) → body HP (×`dmgWedge` 0.4 on wedges), wheel
    HP (`wheelHP` share; at 0 → `Tires.mu_scale` 0 for that tire: no grip), weapon → nothing (Aaron: weapons
    work until they break; don't model weapon damage or rpm loss). HP 0 → KO: all ctrl 0, round over,
    `sKO`/`sKOd`. `dmgCarry` keeps HP across rounds until a KO / Reset stats / Repair.
  - All estimates: `biteK` 0.3, `biteFull` 5 mm, `biteMin` 0.5 mm, HP 600/6000 J, wheel 15%, wedge 0.4.
- **Bugs already fixed** (don't reintroduce them):
  - Box opponent with a hidden spinning weapon (gyro slowed its turns). Weapon ctrl is now 0 when
    there's no weapon.
  - Weapon drag not applied.
  - Weapon/floor bitmask.
  - Hits computed with post-impact velocities.
  - Tuner overfitting its seeds (always validate on fresh seeds).

---------------------------------------------------------------------------------------------------

## 6. Robots

### Bink (Peter Bar Kit, 3 lb) — `bink` (plow), `bink_noplow` (plain front armor)
- **Sources:** kit STEP `000-PBK-Mk2.2.STEP` (SolidWorks, Nov 2026; Aaron: use this one over anything older; the zip also has Mk2.1,
  the same robot with no plow), `PBK_BOM_Mk1.5.xlsx`, battery page (Palm Power 5S 850 mAh, 140 g).
- **Build:** `python tools/robot_import/build_bink.py "<path>/000-PBK-Mk2.2.STEP"` (~1 min; writes both robots). CAD frame: mm, x lateral
  (+x = left), y up, z forward. cascadio names the nodes `NAUO<n>`; the script reads the part numbers from the STEP's assembly records.
- **Front configs:** the STEP draws both front armor sets in the same place: 302 (plain blocks) and 312 (mounts for the 310 plow, 2 mm Gr5 Ti).
  The old model (before Dec 22 2026) had both at once in `bink` and nothing in `bink_noplow`.
- **Drive:**
  - Repeat Drive Max 2100 kv, 27:1, 66 g each. AM32 dual ESC (2–6S), modelled current-limited at **8 A**, R 0.22 Ω, eff 0.85. 5S at 19.5 V under load.
  - Belts: 17T motor pulley → **17T front hub, 20T rear hub** (tooth count of the hubs; the 171 / 207 mm belts agree), so rear
    `belt_ratio` 0.85 and equal surface speeds (0.992). The old model had 1:1, i.e. rear tires always scrubbing 17% fast.
  - LEGO tires 37×22 front (r 18.5 mm), 43.2×14 rear (r 21.6 mm). μ 0.8 on painted plywood (estimate).
- **Weapon:** 2× AR500 90 mm disks on TPU hubs, 275 g, I_axial 1.146e-4, Repeat 2836 1800 kv, 45 A ESC, drag 10% (guess). Belt 195-3M on smooth
  lands (motor can r 14.0, hub r 16.4), cord 1.3 mm outside from the belt length → ratio **1.157** (was 1.12, no source).
- **Mass:** `bink` 3.0 lb: parts by volume × density, the TPU prints take the rest (0.48 g/cc). Guesses: weapon motor 75 g, ESCs + receiver +
  wiring 30 g, where the battery sits. `bink_noplow` uses the same part weights → **2.855 lb**. 74% / 70% of the weight on the front wheels.
- **Paint:** CAD colours; the uncoloured carbon plates dark grey, the TPU armor left white (the team's real print colours are unknown).
- **Results:**
  - Top speed ≈ 9.4 ft/s. Spin ≈ 1,750°/s with the weapon off, ~230°/s at 50% weapon.
  - Weapon ≈ 13,650 rpm at 50%, L ≈ 0.16 N·m·s.
  - Bench with the unchanged Bink gains, old → new model (25 s, 4 seeds, 3 lb set): 22.9 → 21.7 pts/min. The gains were tuned on the old one.
- **Box robots:** `box3` is a 3 lb pusher on the Bink drive. `box12` is a 12 lb **placeholder**:
  made-up 6S gearmotor and r 40 mm wheels.

### Apollo (Kinetic subteam, 12 lb vertical spinner) — `apollo` (fork config)
- **Sources:**
  - Fusion STL (ASCII, inches, 1.8 M triangles, one solid). It was too big to upload, so it came in
    split parts rejoined with `cat`.
  - `Apollo_BOM_V2.xlsx`, and the Kinetic semester reports for Fall 2025 and Spring 2026.
  - Manufacturers' pages.
- **Build:** run `python tools/robot_import/build_apollo.py apollo.stl`. It splits the mesh into
  2667 connected components after welding vertices at 4 digits. The **component ids in the script
  depend on that exact welding** (float32 round-trip); the script asserts the key bounding boxes.
- **CAD fixes:** the right long UHMW stabilizing fork was missing, so the left one (id 1943) is
  mirrored. The right rear wheel's cleat screws were missing too, so the left ones (7–11) are
  mirrored. Dropped a stray screw (2277) and the spacer where the second fork mounts (1057). Part
  1040 (a TPU piece on one wheel guard only) was kept as-is; its left twin may also be missing.
  There is only the fork config; the CAD had no wedge config.
- **Masses:**
  - BOM weights where listed. Units in that BOM are mixed oz/g: check the "Weight in 1 Copy [lb]"
    column.
  - Everything else is volume × density (steel for small parts, printed ~0.45–0.6 g/cc, urethane
    1.1), scaled so the total is **12.0 lb**.
  - Chassis 4.13 kg, weapon 1.15 kg, wheels 35–50 g each.
- **Load:** **88% front / 12% rear**, which matches the report's "most weight over the front
  wheels". COM is 16 mm toward the battery side.
- **Weapon:**
  - Blade: 3/8" **steel** cross blade, 878.8 g (implied density 7.85). I_axial is 2.96e-3 kg·m²
    with pulleys, bolts and interfaces; the blade alone is 2.81e-3, matching the report's
    153.6 oz·in².
  - tip_r 108 mm.
  - Motor: BadAss 3520-880 kv, 0.014 Ω. Modelled R 0.034 incl. battery and wiring. V-Good 120 A.
  - Belt ratio **1.43** from the CAD grooves (sleeve r 0.975", pulley r 1.407"). The reports say
    the pulleys were later enlarged and the belts inverted, so the real ratio may differ.
  - Drag 10.6% fitted to the measured **13,200 rpm** plateau.
- **Throttle map** (Spring 2026 frequency test): stick 50% → 10,500 rpm, 60% → 10,820, 70% → 12,720,
  80–100% → 13,200. **They compete at 60%.**
- **Drive:**
  - Per side: BadAss 2320-1090 kv (0.056 Ω, modelled R 0.076) + Repeat Ultra Mk2 **14:1** on the
    front wheel. Rear wheel belted 1:1. Repeat AM32 35 A ESC.
  - Battery: GNB 6S LiHV 4500 (22.8 V nominal, 26.1 V full), modelled at 24 V.
  - Front urethane tread r 1.45"; rear cleated r 1.545" (cleat tips). μ 1.0 (guess).
- **Sim behaviour:**
  - Top speed 23.6 ft/s (16 mph) at no load. **Open question:** the Fall report says "over 8 mph".
    If the real robot is ~8–10 mph, lower kv/voltage or raise the gear ratio.
  - 0→90% weapon in ~2.9 s.
  - L ≈ 3.3 N·m·s at 60% stick (≈ 17× Bink). A side lifts above ~210°/s of yaw.
  - Full spin turns reach ~280°/s with up to 40° of roll.
  - The stabilizing forks touch the floor when it pitches or brakes hard. All of this matches the
    reports.
- **Paint** (from the team's photo): blue top plates, gold blade, black pulleys, gold front plates
  and billet back wall, white UHMW/TPU armour (wheel guards, outer guards, forks, uprights,
  adapters), black CF bottom plate, blue front wheels, white rear wheels with gold cleats,
  dark-grey electronics, metal fasteners. The palette and part mapping are `PALETTE` / `paint()` in
  `build_apollo.py`. The visuals are one STL per colour (`apollo_body_<colour>.stl`, etc.).
- **Visual mesh budget:** exterior parts at full detail; motors, battery and gearboxes ≤ 1500 faces;
  fasteners ~60–200; tiny hidden parts dropped. Body ≈ 171k faces, weapon 14k.
  The user explicitly asked: compress **internal** parts hard and keep exterior quality, because
  earlier over-decimation let wheels poke through the guards.

### Benny R. Johm (Kinetic subteam, 12 lb hub-motor drum) — `benny` (big-wedge config)
- **Sources:**
  - Fusion STEP + USDZ export of the post-revamp CAD (Dec 2026).
  - Kinetic semester reports for Fall 2024, Spring 2025, Fall 2025 and Spring 2026.
  - A Fusion render from the team (big wedge, gold drum/rings/cleats, black chassis, grey top
    plate). It's in the conversation only, not the repo.
  - Team: drive motors, gearboxes and ESCs are the same as Apollo's; 120 A weapon ESC of the same
    brand; BadAss 3530-890kv weapon motor (321 g, Rm 0.014 Ω).
- **Build:** `python tools/robot_import/build_benny.py "Benny R. Johm.step"` (needs cascadio).
  - Tessellates with cascadio. Parts are picked by **CAD path names**, so re-exports don't break it.
  - Colours: glTF linear → sRGB, collapsed onto a palette.
- **STEP gotchas** (all handled in the script):
  - One solid is split into several bodies **by face colour** (`<name>_<6 hex>`). Merge them before
    taking volumes. This was the bug that made the Ti rings 3× too heavy and deleted the top
    plate's faces.
  - Mixed or inverted face winding: `fix_winding`, then invert if the volume is negative.
  - The top plate's faces come through black in the STEP but are grey in the render and USD:
    `COLOUR_OVERRIDE`.
  - The USD has materials but only generic `MeshInstance_N` names. Use the STEP.
- **Dropped:** parked steep-wedge set (~120 mm above the robot); a stray slotted steel piece below
  it; `"WeaponPulley"?` (a 72 mm steel disc overlapping the drum's dead end, not in any report).
- **Rebuilt:** the front urethane and front cleats are missing in both exports. They're made as a
  tread ring + the rear cleat scaled to r 50 mm. 50 mm is the radius at which the big wedge sits
  flush with the floor (the reports: wedges "flush with the ground with front and back cleats").
- **Frame:**
  - CAD mm, x = rearward, y = port → starboard, z = up. The robot is symmetric about z = 0
    (invertible).
  - The import levels the ground line (front cleat tips r 50 / rear cleat tips r 39.6), so Benny
    sits **5° nose-up**.
  - The billet is tapered, so its top plate slopes ~10° in the body frame. Correct per CAD.
- **Masses:**
  - Aaron: per-part weights aren't reliable. Targets are **12.0 lb total, COM centred left/right,
    COM between the battery and the weapon fore/aft**. The model gives 40% of the way from the
    battery to the weapon axle, with the lateral offset zeroed explicitly.
  - Breakdown: metal by volume × density (S7 blade 1,297 g, 6061 uprights 342 g each, which matches
    the report's 332 g; Ti rings 76 g each; Ti big wedge 140 g); fixed motor/ESC/battery masses;
    printed parts share the remainder (~0.74 g/cc effective).
  - Totals: chassis 3.58 kg, weapon 1.48 kg, wheels 90–100 g; 72% front / 28% rear.
- **Weapon:**
  - 2-tooth S7 drum, 3.5" dia, tip r 44.45 mm. 13,200 rpm → 137 mph, which matches the report.
  - I_axial 1.20e-3 kg·m² (blade 1.135e-3 + TPU shock absorber + half the motor as the spinning
    can). Direct drive, ratio 1.
  - Drag 21.6%, so the 120 A limit holds the measured 13,200 rpm plateau (old blade, Spring 2025).
  - Throttle map: 50% stick → 10,000 rpm, plateau from ~75% stick.
- **Drive:**
  - Per side: 2320-1090 + Ultra Mk2 14:1 on the rear cleat wheel inside the billet (cleat only,
    r 39.6). AM32 35 A ESC.
  - Front wheels big (r 50) on a shoulder bolt with bronze bushings, belted 27T → 37T.
  - Battery: 6S LiHV 4500 shared with Apollo → 24 V. tireMu 1.0 is a guess.
- **Sim behaviour:**
  - Top speed ~23 ft/s at no load (same open question as Apollo).
  - Weapon 0 → 90% in ~2.5 s. L ≈ 1.6 N·m·s at full speed (~half Apollo's).
  - Turning is capped ≈ 250°/s at ≥ 60% weapon with up to 38° of roll; ≈ 560°/s at 30%. The
    reports mention gyro flips.
  - The hard-reverse test in `characterize_robot.py` hits the far wall (a test artifact, as with
    Apollo).
- **Configs not built yet:** steep wedge / wedgelets (the STEP has a parked set), forks
  (short/long/tooth), wall, wheel-guardless. Each should become its own id (`benny_steep`,
  `benny_forks`, …), ideally from a STEP per config.

### Beater B. Barker (Kinetic subteam, 2023–24) — `beater` (medium-wedge config)
- **Sources:** Fusion STEP + USDZ, `Beater_B._Barker_BOM.xlsx` (weights in column "Weight in 1 Copy
  [lb]"), CRC Kinetic Fall 2023 and Spring 2024 reports, three Fusion screenshots (conversation only).
- **Build:** `python tools/robot_import/build_beater.py "Beater B. Barker.step"`. CAD frame: mm,
  x = lateral (+x = port = left), forward = −y, z up; ground = cleat tips (z ≈ −11.25).
- **Weight:** Aaron: model at the BOM's **14.113 lb** (minibot bonus). BOM lines are spread over the
  CAD bodies they name; 247 g with no CAD body is a lump above the battery. Caveats (told Aaron):
  the BOM counts both battery lines (242 g + 592 g), and the Spring 2024 report says the limit was
  13.2 lb. The real battery (SMC 4400, 140×45×45) is bigger than the one drawn in the CAD.
- **Aaron: the COM is definitely inside the wheels (it drove normally); if it isn't, recheck. The
  CAD may be missing screws or electronics.** The script asserts it. It was missing the left-rear
  wheel's bearings/spacers/cleat screws, the starboard drive-motor cover and 3 guard screws:
  `mirror_missing()` copies them from the other side. Result: COM 24 mm ahead of mid-wheelbase,
  66% front load.
- **Weapon:** S7 beater bar 803 g; I 1.77e-3 (report MATLAB 1.72e-3); 2820-910kv, 100 A, belt 1.284
  (the competition 1.8" pulley: report 17,856 rpm no-load at 25.2 V). Drag 10.8%.
- **Flywheel:** brass 3" × 0.125" tube + Al disks/rod/pulley, 720 g; 2814-1120kv, 60 A, belt 1.0645,
  drag 11.4%. Aaron: use the report's cancellation figure if it exists (word of mouth was 40%).
  Report Table 5: **42.8%** at weapon 16,071 rpm (old 2" pulley) and flywheel 19,885 rpm (75%).
  I_f is set to 0.3459·I_w = 6.11e-4 (CAD gives 6.87e-4, which would be 48%). With the 1.8" pulley at
  full weapon that's 38.3%; the Spring report blames a gyro wheel-lift loss on exactly this.
- **Drive:** 2315-1110kv + Longbox 19.2:1 + 25T, belted to front 22T and rear 27T; modelled as front
  driven at 16.896:1, rear `belt_ratio` 22/27. Cleat-tip radii 30.2 / 37.0 mm (equal surface speed).
  Lumenier 51 A, 24 V, μ 1.0 (guess). Sim top speed 11.1 mph vs report 10.8.
- **Wedges** sit exactly flush in the CAD; their hulls are lifted 1.5 mm, otherwise they carried the
  whole nose (front wheels at 0% load) and tripped the robot.
- **Other configs not built:** flat fork (± fork), small wedge fork, big wedge. Future ids
  `beater_fork`, `beater_bigwedge`, …

### Mommy Issues (CRC, 3 lb "for fun" arm bot) — `mommy_issues`
- **Sources:** Fusion STEP + USDZ (Dec 2026; the USDZ only adds the render's fabric/leather textures),
  "Group 2 Base Kit BOM.xlsx" (its project line says "3lb Group 1 2022"), and the team's Fusion render
  (conversation only). Aaron: the CAD is incomplete, so best guesses are expected.
- **Build:** `python tools/robot_import/build_mommy.py "Mommy Issues.step"`. CAD frame: mm, x lateral
  (+x = left), y up, z forward (the face plate is at +z). Body origin on the floor under the drive axle.
- **Aaron's decisions:**
  - Model it at the BOM's **4.40 lb**, as designed. The ¼" 6061 box is 1117 g by CAD volume.
  - The arm is a **position servo** (Aaron changed it from throttle control: "I like servo style control
    better", accuracy to the BOM/CAD not needed). Weapon slider 0 = all the way down, 1 = all the way up;
    hard stops where the hands hit our body; strength like a servo the size of the 2826 weapon motor.
    The arms wrap round under the robot (they don't stop at the floor).
  - The arm is **manual only**: the AI never moves it.
- **Guesses:**
  - Drive gearbox 23:1. The CAD draws the 2204 straight on the wheel; direct drive would be ~70 m/s.
  - Drive motor R 0.14 Ω (incl. pack, ESC and wiring); ilim 30 A (pack-limited: the 80 A car ESCs don't
    limit current).
  - Servo: 30 kg·cm (2.94 N·m) stall, 0.10 s/60°, armature 2e-3 kg·m², 6° proportional band (`SERVO` in
    `build_mommy.py`).
  - Tire μ 0.9, slider μ 0.25, receiver 15 g, PLA domes.
- **Face:** the front plate's cut-outs carry a black inlay (`face:1`); the nose is a zero-thickness
  black sliver in the CAD, drawn 0.25 mm proud to avoid z-fighting. Never decimate the shell or face.
  Paint by face normal follows the render: red fabric sides/back, black fabric top, grey front, gold
  front-corner trim, gold sign plates, silver posts. The signs' engraved symbols (sad face, heart and
  arrow) are decals not in the STEP, so they're not drawn.
- **Sliders:** robot.json `sliders` (sphere `pos`, `radius`) → `{p}_s_<name>` sphere geoms on the
  chassis with a normal-only floor pair. `tires.py` applies Coulomb friction (`sliderMu`) on the chassis.
- **Arm weapon** (`weapon.type: "arm"`, `model.is_arm`):
  - Hinge about +y (positive = swing forward). `range` [−71.5°, 233.8°]: the hard stops where the hands
    hit our own body, the top plate behind and the chassis underside in front (MuJoCo doesn't collide a
    body with its parent, so the joint limit is the stop). The floor is in the way from ~121° when level
    (`arm_floor_contact_deg` in the derived json); past it the servo pushes the robot up.
  - Servo = DC-gearmotor actuator at the output (`model.servo_prms`: gain = stall torque, slope =
    stall/no-load speed, forcerange = stall). `Sim.arm_u`: u = clip((θ_target − θ)/band, −1, 1) with
    θ_target = `model.arm_target(spec, w)` = hi + w·(lo − hi). Weapon geoms always meet the floor.
  - The weapon slider (`hWpn`/`oWpn`) is the position: 0 → 233.8°, 1 → −71.5°, upright = 0.766
    (`weapon.competition`, which `slot_defaults` loads when the robot is picked). Q/E nudge it 0.1 like
    any weapon; an RC weapon lever writes it directly.
  - Snapshot `H.arm` / `O.arm` (deg); the HUD shows "arm N°"; the 2D view draws the signs reaching
    forward/back.
- **Sim behaviour** (`characterize_robot.py mommy_issues`, which has an arm branch):
  - 45% of the weight on the sliders. Top speed 9.7 ft/s; spin 1,700°/s.
  - Wheelies to ~24° on a full-throttle launch.
  - Servo: upright → 100% in 0.12 s, → 50% in 0.14 s, → 0% (wrapped under) in 0.42 s with ~30° nose
    lift; peak 10.4 rad/s. A single jump 0% → 100% flips it over backwards (the arm levers out from under).
  - Usually self-rights from inverted, but the arm flip can leave it balanced on its end: a 64-pose drop sweep landed upright
    59% of the time on MuJoCo 4.1.0 (72% on 3.7.0; both land on end sometimes). Inverted, the wheels don't reach the floor.

### Nardo (Sportsman subteam, 2025 revamp, fork config) — `nardo_fork`
- **Sources:** `Final Assembly.step` (Fusion, mm; fork config, 8 treads), Sportsman Fall 2023 / Spring 2024 reports, Nardo BOM, the 2025 revamp BOM, all
  read from the CRC drive and summarised in `docs/sources/nardo_notes.md` (read it: it lists every guess). Aaron: use the fork config; the spikes are
  "literal track spikes" but their material is unknown (aluminum modelled, BOM-consistent; steel adds ~0.46 lb); the battery is drawn outside the CAD,
  so it's moved into the rear under the top plate.
- **Build:** `python3 tools/robot_import/build_nardo.py "Final Assembly.step"` (imports Benny's helpers). Classifies parts into chassis / shafts / treads /
  lifter links, rebuilds the missing aluminum side walls, copies the feet onto the protrusion treads (the export lacks them; BOM lists 32), asserts the
  closure of the four-bar and the tread/shaft geometry. Mass by CAD volume × density with BOM weights where known; target **15.65 lb** (BOM 17.591
  minus the 1.94 lb of wedges), COM ~6 mm left of centre.
- **Walker model:** per side a driven rear shaft body (hinge about the lateral axis) and a front shaft locked to it by a `joint` equality; each tread is a chassis
  child on two slide joints (x, z) so it stays level, pinned to its eccentric point on the rear shaft by a `connect`. Four treads per side at 90° phases.
  Cam eccentricity **6.22 mm from the CAD** (the report says 0.75 in): mean speed 0.9·e·ω, bob 0.293·e ≈ 1.8 mm. Sim speed matches theory within 1–4%.
- **Drive:** BadAss 2820-1820 kV (Rm 0.016, modelled R 0.04), 19.2:1 (16:1 P6S × 18T/15T belt, belt tooth counts **inferred**), AM32 80 A, 22.2 V → about
  **4 ft/s (2.75 mph) at full throttle**, versus the report's 6.5–8.4 mph. Open: ask the team what it really did. Spin turn ≈ 425°/s at full stick.
- **Lifter** (`weapon.type: "fourbar"`, `model.is_arm` is true for `arm` and `fourbar`): crank 53.2 / coupler 101.6 / rocker 89.0 / base 139.3 mm,
  closed with a `connect`. Slider 0 = stowed (crank 70°), 1 = raised (crank 150°, 80° of travel, ~4.4 in of hook rise): the top is where the front bar (rocker) stands vertical, per Aaron's description of the real robot (the rocker peaks at 90.1° near 153° and swings back past it). ServoCity 32 RPM planetary at 22.2 V through
  30T → 40T, as a position servo (stall 42 N·m, 0.225 s/60°; armature and ESC limit are guesses). Manual only; the AI never moves it.
- **Paint** (Aaron's wedge-config photo): blue front/back plates, top plate + outer side walls fade from black (rear) to blue (front) in 16 colour bands
  (MuJoCo meshes have one colour each, so `build_nardo.py` slices them; see `GRAD_N`), white UHMW treads/walls, bare aluminum lifter arms and forks.
- **Speed:** two Nardos run at about real time (1.0×) at the 0.1 ms near-contact step. Larger steps change the walking result a lot (0.4 ms: wrong speed and turn
  direction), so don't raise the walker's timestep. Aaron: accuracy over speed, Nardo is retired.
- **Known behaviour:** the chassis hops at tread handover; the robot can't drive or self-right when inverted (it rests on the lifter arms); push strength
  and the `characterize_robot.py` walker block (speed vs throttle, ripple, backward-force ramp) are the checks to run after changing the model.
- **Not done:** `nardo_wedge` (+1.94 lb), hammer config, a PN profile (Bink's per-pixel gains are far too aggressive at 3–4 ft/s), scoring for lifter pins
  (`scoring` is all zero except what the contact classes give).

### Jörmungandr (Sportsman subteam, Fall 2025, fork config) — `jormungandr`
- **Sources:** Aaron's STEP ("Jason's Jormungandr assembly"; the USDZ was not needed), Fall 2025 Sportsman report, BOM, "speccer" spreadsheet, Spring 2026
  notes, all read from the CRC drive and summarised in `docs/sources/jormungandr_notes.md` (read it: it lists every guess). Spelled with ö.
- **Build:** `python3 tools/robot_import/build_jormungandr.py "<path>.step"` (~40 s; imports Benny's helpers). CAD frame: mm, x lateral (+x = right), y forward, z up.
  The script levels the ground line through the rear cleat tips and the front tread.
- **Stray bodies dropped (Aaron's instructions):** the hammersaw-config Ti plates (one of two overlapping top plates), the casting mold left in each rear wheel,
  two extra long uprights not under "Main Chassis" (one behind the robot), and a duplicate chassis bucket. `check_duplicates()` asserts none remain.
  Colour overrides follow his photo (black top plate/left wall, green guards, rust blade and forks).
- **Mass:** 11.86 lb (the competition weigh-in; BOM 11.76, wedge config 11.89). BOM weights, else volume × density, non-weapon masses scaled by 0.9883.
  **The CAD has no battery or ESCs**: a 386 g battery and a 153 g electronics lump are placed by guess, giving 84% front / 16% rear load (weapon is 38 mm ahead of
  the front axle). Where they really sit moves the rear traction a lot.
- **Drive:** same as Apollo/Benny (2320-1090 + Ultra Mk2 14:1, AM32 35 A, 6S at 24 V, R 0.076, μ 1.0 guess). Rear wheels driven (cleat), fronts belted 21T/13T
  (`belt_ratio` 1.615). **Front wheel radius 22.6 mm is an assumption** (CAD shows 19.0): weapon clearance then 5.8 mm (report 5.9–6.9) and front belt surface
  speed 0.991 of the rear. Sim top speed 15.9 mph vs speccer 14.9 / info page 15.
- **Weapon:** one-tooth blade, BadAss 3520-880 kV, 120 A ESC, ratio 1.405 (CAD, matches speccer "1.4 PR"), tip r 82.5 mm, 1.53 kg. `throttle_map` from the measured
  table (40% → 7,500 … 100% → 14,480 rpm), drag 3.7%; the sim reproduces 8,699 / 10,190 / 13,690 / 14,470 at 50/60/80/100%. Team cap 75% = `competition`.
- **Not done:** wedge config (not in the STEP), PN profile, bench `SCENARIO_SETS["12lb"]` entry (left out so tuning numbers stay comparable). It runs headless as ours
  and as the opponent (about 10–11 pts/min in the stock scenarios). Waiting on Aaron's playtest and answers on the front wheel and battery position.

### Mech Tyson (CRC "Team 5", 3 lb vertical spinner) — `mech_tyson`
- **Sources:** `Mech Tyson Full CAD.step` (Fusion, mm, Dec 6 2026; the USDZ was not needed) and the Team 5 BOM
  (`docs/sources/boms/Mech_Tyson_Team5_BOM.pdf`). The BOM has only two lines: BadAss 2310-900 weapon motor (58 g; the CAD draws
  the 2315 model) and two Repeat "Max Brushless 2006 Mk2" gearmotors (66 g each). `docs/sources/mech_tyson_notes.md` lists every guess.
- **Build:** `python3 tools/robot_import/build_mech_tyson.py "<path>.step"` (~10 s; imports Benny's helpers). CAD frame: mm, x lateral
  (+x = left), y up, z forward. Most part names are Fusion timestamps; parts are found by component names (Chassis, Weapon, wheelbase …).
- **Dropped:** `Top Plate:1 / Chassis:1_1`, an exact copy of the billet stacked 36.8 mm higher (its axle holes sit 37 mm too
  high; its floor overlaps the top plate). Claude decided this alone: confirm with Aaron or the team.
- **Geometry:** machined 6061 U-billet ("Billet Body", 1.3 mm walls) + hex-pocketed top plate; a two-tooth steel bar (tip r 38.0 mm,
  2 teeth) on a live shaft (shaft and pulley in one body) between two uprights; axle 55 mm up, so the lowest tooth passes 17 mm above the floor.
  The belt runs on the motor can: pulley r 15.25 / can r 14.55 = **1.047**. Wheels (printed, r 21.35 mm at the tread rib, pulley
  moulded in): rears driven, fronts `belt_ratio` 1.0 (no belts drawn; identical pulleys). Full-width printed wedge, plus the billet:
  **both 5.0 mm above the floor in the CAD** (kept as drawn; Bink's floor plow gets under it).
- **Guesses:**
  - Materials: steel bar; 6061 billet, top plate, uprights, shaft and braces; printed wedge, guards and wheels.
  - Not in the CAD: 4S 650 mAh 80 g battery in the rear bay, 32 g of ESCs/receiver/switch, 40 g of wiring.
  - Drive copied from Bink's Repeat Drive Max: 2100 kv, 27:1, R 0.22, 8 A (the Repeat page returned HTTP 429). 15.6 V.
  - Weapon: R 0.20, 30 A, drag 10%. Tire μ 0.8.
  - Total **2.55 lb as designed** (not weighed). Aaron (Dec 6 2026): keep 2.55 lb, don't scale to the 3 lb limit.
- **Sim behaviour:** 77% front load (COM 8 mm right of centre: the weapon is offset). 8.7 ft/s; weapon 12,070 rpm at 100%, 0 → 90%
  in 0.56 s, L 0.14 N·m·s, I 1.08e-4. Full-stick spin turns: 1,440°/s weapon off, tips at 60% weapon, gyro-flips at ≥ 82%.
  Runs headless as ours and as the opponent. No PN profile; not in `SCENARIO_SETS`.

### Adding a new robot (procedure that worked)
1. **Ask for CAD:** **STEP preferred** (it keeps part names and colours; see Benny), **one file
   per config with all components visible**, plus the design report and BOM. A photo or render of
   the finished robot helps spot parked or missing parts.
   - Fusion: File → Export, or right-click the top component → Save as STL.
   - Watch for one-sided drivetrains and hidden parts; mirror them if needed.
2. **Survey the parts:**
   - Weld vertices and split into connected components.
   - List components by volume and bbox. Render top/side/iso views (a numpy z-buffer renderer, or
     `MUJOCO_GL=egl` with `mujoco.Renderer`).
   - Identify the weapon, uprights, wheels (treads/cores/hubs), plates, battery, motors,
     wedges/forks.
   - Find the ground (lowest tread point) and the forward direction.
3. **Masses:** use BOM masses; estimate the rest; scale to the weigh-in weight. Compute chassis
   COM and full inertia, weapon inertia about the axle, and per-wheel masses.
4. **Collision:**
   - Convex hulls per part, slabbed along the long axis for concave parts. Wedge/fork parts go in
     `wedge_hulls`.
   - Weapon hulls are angular sectors of the blade (they keep the gaps between cross arms).
5. **Motors:** look up every motor (kv, Rm), ESC current and battery. Measure belt/pulley ratios
   from the CAD: count teeth with an FFT of radius vs angle in the groove (Benny: 27/37). Fit
   weapon drag to any measured rpm, and check whether that plateau is current-limited.
6. **Verify:**
   - Run `tools/dev/characterize_robot.py <id>`: wheel load split, rpm vs throttle, spin-up time,
     top speed, turn rate and roll vs weapon power.
   - Load it in the panel (2D outline + 3D).
   - Compare everything with the reports and tell the user which numbers are guesses.
7. Make each config its own robot id (for example `apollo_wedge`, `jormungandr_hammersaw`).

**Pending import:** other Jörmungandr configs (wedge, wall, hammersaw) need their own STEP; only the fork config is built.

---------------------------------------------------------------------------------------------------

## 7. Control / guidance knowledge

- **Real pipeline model (in `Sim.camera_bots`):**
  - 120 fps default, 80 ms latency, 1 px position noise, 1.5° orientation noise, 2% dropout.
  - A bbox is reported. The camera point is the footprint centre.
- **`control.Ram`:** Python port of the team's `ram_ram` (files pid.py, ram_helper.py, ram.py in
  their repo). The core is a turn PID on the error angle and a speed PID on distance.
  - Recovery / wall-escape sequence (`recovery` slider = their `can_recover`).
  - Mixers: their arcade mixer, plus optional turn-priority blending (`tp`).
  - **Inverted drive** (not in the team's files; Aaron asked for it for every robot): when upside
    down, (L, R) → (−R, −L) after the mixer (`Sim.invert_lr`, param `invertDrive`, default on). Tested:
    flipped, throttle runs backwards but turn sense is unchanged as seen from above. The flip flag
    comes from the true body up-vector with hysteresis (±0.3), because the real pipeline detects
    inversion with an IMU + image check with virtually no loss. Scripted opponents also invert;
    human keyboard/pad input is not transformed. Snapshot `inv: {h, o}`; HUD "(driving inverted)".
    Aaron: the team's weapon ESCs are **not** reversed when flipped, so the weapon keeps its direction.
- **Estimator:** least-squares velocity over `velWin` ms (needs ≥ 3 points). Both robots are
  predicted forward by `latComp` ms.
- **PN:**
  - Formulas:
    - LOS rate λ̇ = (r × v_rel)/|r|²; closing speed Vc.
    - Simple form ω = N·λ̇. The "true" form is N·Vc·λ̇/v (toggle `trueForm`, floor `vmin`).
    - Blended with pointing: weight is `alignFar` far away, ramping to full pointing inside
      `rNear`.
    - PN fades out inside `pnOff` and is at full strength beyond `pnFull`. Its turn command is
      capped at `pnMax`, and it's only active while |err| < `cutoff`.
    - Speed ∝ cos(err)^`speedExp`.
  - **Close-range bug, fixed:** λ̇ ∝ 1/r saturated the turn near contact. With turn-priority mixing
    this zeroed forward speed, so the robot veered and slowed right before impact. The fix is the
    fade-out plus the cap.
- **Theory takeaways** (from the conversation):
  - Required lateral-acceleration ratio ≈ N/(N−2).
  - Pursuing the intercept point is not "locked in". PN steers on LOS rotation and corrects
    continuously.
  - Against frantic jinkers, PN's benefit shrinks: use a short velocity window and a modest N.
  - A ~20% maneuverability edge helps PN close.
- **Findings:**
  - Sim (HTML sandbox, old Huey guesses): latency compensation matched to the true delay, a
    well-tuned pointing PID and a high speed gain give most of the improvement. PN at N ≈ 1.5
    mostly helps vs orbit/sidestep targets. Latency is the single biggest factor; performance
    collapses past ~100 ms. See `docs/reports/huey_html_slider_effects_report.md`.
  - MuJoCo Bink with gyro: **PN's lead term is useless.** The tuner drove N → 0.1, because gyro
    caps turning at ~200°/s with the weapon up.
  - Validated points/min:
    - Retuned legacy 19.0 ± 0.5
    - Tuned PN 18.4 ± 0.5
    - Old gains 16.4
    - Old PN defaults 8.6
  - Legacy wins vs wedge opponents; PN wins vs crossing targets (circling box 16.5 vs ~6.8). See
    `docs/reports/bink_mujoco_tuning_report.md`.
- **Tuned gains:**
  - Legacy: turnKp 0.0103, turnKd 0.002, speedKp 0.0111. Slider defaults still hold the team's
    current gains (0.008 / 0.0005 / 0.003); the tuned set is a preset.
  - PN (built-in default): pnTurnKp 0.0155, pnTurnKd 0.0007, pnSpeedKp 0.014, N 0.1, alignFar 0.33,
    cutoff 118, velWin 110, latComp 70, speedExp 1.1, tp 0.3.
- **Real-robot next steps suggested:**
  - Measure the pipeline latency (LED toggle filmed by the overhead camera).
  - Try the `bink_legacy_tuned` gains.
  - Model the weapon-speed switching strategy and retune.
  - Consider a hybrid: legacy vs wedges, PN vs crossing targets.
- These gains were tuned for Bink in the 3 lb cage.
- **Benny, 12 lb cage (Dec 2026, `presets/pn/benny_12lb.json`):** 60-candidate run (12 random, then
  Optuna TPE; Benny weapon 65%, opponents at competition settings, Benny's scoring weights). Aaron picked
  candidate #35 from a partial fresh-seed re-check: **15.23 ± 0.37 pts/min vs 9.86 ± 0.24 for the Bink
  gains** (Apollo 16.7 vs 14.4, Benny 14.8 vs 7.6, Beater 14.2 vs 7.6). The search-best #14 re-checked at
  14.65 ± 0.22. Notable: N 0.87 (vs 0.1 for Bink: some lead helps in the big cage), pnSpeedKp 0.0057 (per px,
  so ≈ 0.011 in 3 lb terms), velWin 51 ms, latComp 89 ms, rNear 2.6 ft. Weak spot during the search:
  circling opponents (20–50% timeouts). Awaiting Aaron's playtest. Apollo/Beater 12 lb profiles not trained.

---------------------------------------------------------------------------------------------------

## 8. Scoring, bench and tuning methodology

- **Contact classes:** ours → theirs, by part (weapon / wedge / body). Defaults:

  | Contact | Points | Slider |
  | --- | --- | --- |
  | Our weapon → their body | +1 | `sWB` |
  | Our weapon → their weapon or wedge | +0.5 | `sWC` |
  | Wedge on wedge | +0.25 | `sEE` |
  | Our wedge → their body | +0.25 | `sEB` |
  | Their weapon → our wedge | −0.5 | `sTE` |
  | Their weapon → our body | −1 | `sTB` |
  | Everything else | 0 | |

- A new event needs a ≥ 50 ms gap for that pair. A round ends at a ±1 event, after `roundEvents`
  (2) scoring events, or after a 6 s timeout.
- **Why partial credits:** the pre-tuning contact survey showed wedge-on-wedge was the first contact
  in 65–78% of Bink-vs-Bink rounds, and a clean weapon-on-body hit in only 5–9%. Scoring only clean
  hits would have made the tuner blind.
- **Bench scenarios** (equal weight), by arena (`bench.SCENARIO_SETS`):
  - 3 lb: `bink` turret / advance / juke / evade; `bink_noplow` turret / juke / jink; `box3` still / evade / circle
  - 12 lb: `apollo`, `benny`, `beater` × turret / advance / juke / evade / circle / jink (18)
- **Scripted opponents:** keyboard, still, circle (orbit at 2.2 ft), jink, turret / advance / juke
  (0.2 s reaction), evade (0.25 s reaction), wall avoidance. A perfect evader and a wall-hugging
  circler were unrealistic and were replaced.
- **NHRL drivers** (Dec 22 2026; Aaron: opponents should drive like real NHRL bots): `rusher`, `pusher`, `counter` (patient) and `nhrl` (random
  one each round), in `opponents.STYLES`: a state machine (wait, charge, push, back, loop, flank, pause) fitted to 18 BrettZone overhead fights
  tracked with NanoSegAaron. Data, method and limits: `docs/reports/nhrl_driving_study.md`; scripts + tracks: `tools/driving_study/`.
  Not in `SCENARIO_SETS` (scores stay comparable); use `--scen bink:rusher,bink:pusher,bink:counter`. First look (50 s each, noisy): the PN
  gains score 7.2 / 11.0 / 1.3 pts/min against them vs 13.5-18.5 against turret / juke / evade. The older scripts are unchanged (bit-identical).
- **Per-robot scoring** (`robot.json` "scoring", applied when the robot is ours, in the panel and in
  bench/tune via `params.robot_scoring`). Benny (Aaron, Dec 2026): sEB +0.5, sTE −0.4, sWC 0.
- **Opponents' weapon power** in bench/tune = their team's competition setting (`robot.json`
  weapon/flywheel "competition", `model.competition_throttles`): Apollo 0.6, Benny 0.65, Beater 1.0 +
  flywheel 0.75. Explicit oWpn/oFly in the params win.
- **PN profiles:** `presets/pn/<robot>_<arena>.json` (keys `params.PN_PROFILE_KEYS`), loaded by the panel on
  hType/arena change (`pnProfiles`). `tune --robot X --arena Y --profile` writes one; the 12 lb scenario
  set is `bench.SCENARIO_SETS["12lb"]` (apollo/benny/beater × 6 behaviours). The pn search space now
  also has rNear, pnOff, pnFullD, pnMax. Runs log to `tuning_runs/*.jsonl` (gitignored) and resume.
- **Where to run tuning:** Aaron's Mac natively (8 cores), started by him in Terminal. The Cowork Linux
  VM kills background jobs at the end of each 3-minute call, and the cloud workspace has 2 cores
  (~5× real time vs ~17× for the VM's 4 cores). Aaron asked to stop using the VM.
- **Tuning:**
  - Default sampler: Optuna multivariate TPE (`--sampler tpe`, n_startup 10, starting gains enqueued
    first). Every logged candidate, from either sampler, is loaded as a finished trial on restart.
    `--sampler random` = the original random search, then local refinement around the best four.
  - `--validate-only --top N --val-seeds K`: replays the top N logged candidates + the start on seeds
    1001.. one seed at a time (mean ± SE across seeds) and with `--profile` writes the winner.
  - Common random numbers (same seeds per candidate).
  - Validate the top candidates on unseen seeds and report mean ± SE.
  - Weapons were held constant for tuning (Bink 50%; Benny 65%, Aaron's choice; varying it comes later).

---------------------------------------------------------------------------------------------------

## 9. Arenas and floors

- `ARENAS`:
  - `3lb`: NHRL 8'×8' cage.
  - `12lb`: NHRL 16'×16' cage (the 30 lb cage, also used for 12 lb).
- **Floor textures (2048 px) were rebuilt from real footage**, with logos as they appear on the
  real floor:
  - **3 lb:** from Aaron's top-down match video (`huey_vs_prince_trimmed.mp4`). Each pixel is the
    median over 2 fps frames, which removes moving robots. For the housebot's corner, only frames
    after it moved were used. Lighting was normalized, then the floor was rectified.
  - **12 lb "Pro Tour":** from one perspective photo. Homography solved from the floor edges plus
    the floor's 180° symmetry pairs. The corner logo groups have 4-fold rotational symmetry, so
    each was rebuilt from a consensus of all 4 instances. The small corner PRO TOUR is a scaled
    copy of the centre one.
  - **Both:** pixels were classified into paint colours (floor gray, white, teal, pink, navy) after
    lighting normalization. Debris and scuffs were removed, then everything was re-rendered with
    unwashed colours, anti-aliasing and seams.
- **Start corners:** pink (top-left in the 2D view) for us, teal (bottom-right) for the opponent.
  Spawns follow this.
- Helpers are in `tools/floor_reconstruction/`. Claude must not draw logos itself; only images the
  user supplies (photos, logo PNGs) can be used.

---------------------------------------------------------------------------------------------------

## 10. UI / server notes

- **Panel layout in `--tuning` (Aaron's order, most-used first; the game UI groups them, see below):** buttons + HUD stay on top; every section is a
  collapsible dropdown, closed by default except the first. Order: Arena & robots → Controllers (USB RC)
  → Weapons → Weapon bite & damage → Logic options & PID → PN → Intercept → Estimation → Scoring → Stats → physics sections →
  Contact / step / camera / Sim → Keys & help. SPEC order sets the generated ones; `buildControls()`
  slots the static Controllers/Stats/Help blocks in and keeps open/closed state across rebuilds.
- **Damage HUD:** hit-point bars, wheels lost and KO per robot; Stats has dmg/taken J/min and KOs; **Repair** button = `/action repair`.
- **Panel:** sliders are auto-generated from `/spec`. "reset"-class params (robot types, arena,
  mass, wpnFloor) rebuild the model at the next reset. Changing robot or arena auto-resets.
- **Keys:**
  - Space pauses; Enter resets; V toggles 2D/3D.
  - Opponent driver = You: arrows/WASD + Shift + Q/E (Q/E adjust the robot you drive).
  - **PVP** (Our logic = Manual and Opponent driver = You): ours = WASD, Left Shift, Q/E;
    opponent = arrows, Right Shift, `,`/`.`.
  - Flywheel: Z/C adjust the robot you drive (ours in Manual, else the opponent); `[`/`]` = opponent.
  - Arm robots: the same keys nudge the servo position (E = back/up, Q = forward/down).
  - Shift keys are sent as `shiftleft` / `shiftright` (from `e.code`).
  - **Keyboard ramp** (Dec 6 2026; Aaron: drivers ease off a stick, keys slam 100 → 0): `keyRamp` (default 0.75 s, Aaron's pick, 0 → full
    and back) and `keyTurnRamp` (default 0 = instant) slew the keyboard's (speed, turn) per slot before mixing (`Sim.key_drive`,
    state `Sim.kb`, zeroed at round reset). RC pads are never ramped; the ramp picks up from the pad's command when it hands back.
    Why: a 0-throttle release is a full short-circuit brake, all four wheels skid, and the weapon gyro turns the skid (Apollo at 60%:
    −80…−90° within 0.4 s from 12–17 ft/s, ramp 0; about −20…−30° with ramp 0.75; −2…−5° with ramp 1.0). Real physics, not a bug: weapon off ~−15°, a symmetric
    robot turns either way, the opposite spin turns on acceleration instead, MuJoCo 3.7 the same. AM32 firmware (read Dec 6 2026):
    braking is not current-limited (drive only), so the real brake is if anything stronger than the sim's (capped at `ilim`);
    the throttle-down ramp in the ESC is milliseconds; in bidirectional mode reversal waits until the motor has slowed.
- **RC transmitters** (FS-i6X via USB / FS-SM100, X-Lite S/Pro as an OpenTX USB joystick):
  - Read in `index.html` with the browser Gamepad API (poll every 20 ms).
  - Mapping: per robot slot, arcade (thr + steering, steering + = right) or tank / radio-mixed
    (left + right), plus an optional weapon lever.
  - Presets assume AETR channel order. Learn picks the axis and sign by watching what moves.
    Calibration stores per-controller min/centre/max.
  - Saved in localStorage `nhrlSimPads`.
  - `POST /pad {h: {l, r, w, f}, o: …}` → `Sim.set_pad()`. `w` writes `hWpn`/`oWpn` and `f` writes
    `hFly`/`oFly` directly (optional `fly` channel in the panel).
  - The pad overrides the keyboard while fresh. It fails safe to (0, 0) after 0.3 s without
    updates and hands back to the keyboard after 5 s.
  - Snapshot `pad: {h, o}` = currently driving. The weapon channel also works while the AI drives
    our robot.
  - Tested headless with a fake gamepad (Playwright + Chrome), not yet with a real radio.
- **3D view:**
  - Reads `/scene` once per model version. `/mesh/<id>` sends binary vertex/face data straight from
    the compiled MuJoCo model.
  - `/state?poses=1` sends geom poses each frame. Poses are suppressed if the model version changed
    since the scene was loaded, and the UI then refetches.
  - Visible-geom colour comes from the **material** rgba when the geom has a material.
- **Native viewer:** the `launch_passive` viewer cannot swap models, and relaunching it crashed on
  macOS. It now shows only the starting model and closes itself when the model changes.
- **Snapshots:** each one includes per-robot 2D outlines (2D convex hulls of the collision hulls,
  cached per robot), so new robots draw correctly with no UI code changes.
- **Old settings files** (single global physics keys, `oppType`) still load via `params.upgrade()`.

- **Game UI (default, Dec 6 2026; Aaron's ask):** `python run.py` opens a game; `--tuning` gives the panel as it was.
  The UI mode is page-only (`Runner.ui`, `/spec` "ui"): the Sim, bench and tune are unchanged (verified: bench JSON
  byte-identical before/after on 3 lb and 12 lb scenarios).
  - Start screen over the frame: arena buttons, P1 / P2 robot (grouped by the arena's class; changing class swaps to
    `CLASS_DEFAULT` bink/bink or benny/apollo), top-down previews at one shared scale (`/robots` → `Sim._draw_geom`),
    driver (Human / AI / Script). FIGHT or Enter → `POST /match` (sets only the keys that changed, via `set_param`, so
    robot specs, scoring and PN profiles load; resets stats + damage; stays paused) → 3-2-1 countdown → `play`.
    The server starts paused in game mode; Esc reopens the menu (`hold`), Esc again resumes.
  - P1 / P2 naming: `GAME_LABELS` / `gameSec()` relabel the same SPEC sliders; event labels go through `GAME_EVENTS`
    (sim labels stay "ours"-relative). Points/stats are still P1's side.
  - Health bars: small kJ bars at the top centre of the frame, meeting in the middle (HTML overlay, so 2D and 3D; kept
    off the start corners), fade while a robot is under them (2D). KO banner "P1 WINS" etc.; Enter = rematch (reset +
    countdown; a KO repairs both).
  - Spawns: the game forces `randomSpawn` off at startup (run.py; the checkbox can turn it back on). Fixed spawns put
    each footprint centre on the incentre of its painted start triangle (`ARENAS[...]["corner_legs"]`, measured from
    the floor textures: 3 lb pink 1.95 ft, teal 1.5 ft; 12 lb both 3.9 ft), pushed out along the diagonal only if the
    robot at 45 degrees would touch a wall (`Sim._corner_offset`). Before this the fixed spawn was 120 px from each
    wall, outside the triangles. Bench / tune always use random spawns, so they're unaffected.
  - **Fighter intro (Dec 22 2026, Aaron's ask; param `intro`, default on, game UI only: SPEC `"ui": "game"`):** the 3-2-1 of a new match
    (FIGHT) runs `INTRO_S` = 2.8 / 2.8 / 1.6 s: 3 = P2 close-up, 2 = P1 close-up (camera slides across the face, viewer's left to right,
    moving in), 1 = pull back. Enter resets keep the short 3-2-1; Enter / Space skips (`skipIntro`, guests too). `Runner.intro`
    {id, len} is set in `start_match`, before the countdown, so each page loads the 3D scene first (`introReady`, 8 s limit); snapshot `intro`.
    In the 2D view the 3D canvas is laid over the 2D one just for the intro and dissolves into it. It has its own camera (`introCam`), so the
    user's 3D view is never moved. Framing comes from the drawn meshes (`robotBox`; `/scene` geoms carry `bot`: h / o). No WebGL or a slow
    link: the name cards run over the normal view.
  - **Panels (Dec 22 2026, Aaron's ask):** Arena & robots, Controls (keyboard ramps + RC), Weapons, Game options (`GAME_OPTION_KEYS`), then
    every other section inside "Developer Settings", then Keys & help. New SPEC sections land in Developer Settings by themselves
    (`PLAYER_SECS`). `--tuning` keeps the flat list.
- **Online multiplayer (Dec 6 2026, Aaron's ask; merged to main, in the packaged app):** hosting starts from the page's "Host
  online game" button (`POST /online {on}` → run.py `OnlineHost.set`: a second `serve()` on 0.0.0.0 at the next free port
  after the main one, which stays on localhost; "Stop hosting" shuts it, clears the token and the guests' keys) or at launch
  with `run.py --online` (main server on 0.0.0.0). A join token is made per hosting (`--join-token` to fix it); guest links
  (Tailscale name/IP via the `tailscale` CLI when its BackendState is Running, else a note; then the LAN IP) show in the
  terminal and the host page (`/spec` "joinUrls", "onlineNote", "canHost"). The app's smoke test (`build.py smoke_online`)
  covers hosting, a guest join, the stream and stopping. Roles in `server.py` `_role()`: **host** = loopback with no
  proxy headers (`PROXY_HEADERS`: a tunnel connects from localhost, so it must never be the host); **guest** = `?join=` or the
  `nhrl_join` cookie set on the first page load; else 403. A guest may: send keys (`Sim.set_remote_keys(page id, keys)`: union
  over guest pages; released after `REMOTE_STALE` 0.6 s, guest gone after `REMOTE_GONE` 5 s), send its pad for slot o, set
  `GUEST_PARAMS` (oWpn/oFly), run `GUEST_ACTIONS` (menu / menuClose / play / hold / pause / reset / countdown), and use the
  start screen exactly like the host (`/lobby`, `/match`: Aaron wants both players to change the same things). No settings
  panel, stats, repair, config or quit. While a guest is connected, P2's keyboard input is theirs (`Sim._remote_keys`), local
  PVP splitting is off (`pvp()` false, host drives P1 with the whole keyboard), and the host's pad for slot o is ignored.
  - **Shared start screen (Aaron: picks must update live so you can pick for the matchup):** `Runner.lobby` (MATCH_KEYS) +
    `lobby_v`, `menu_open`, `menu_was_running`; snapshot `menu: {open, by, sel, v}`. `action menu` opens it on every page
    (`open_menu`: picks start from P, opp = keyboard if a guest is here), `/lobby` merges a page's picks, `menuClose` closes
    it everywhere and resumes if the match was running, `countdown` closes it. Pages follow it in `syncMenu()` (per stream
    frame; ignores the server for 0.8 s after their own open/close and 0.4 s after their own edit, highlights the other
    player's changes with `.remote`). `start_match` applies the lobby merged with the presser's picks.
  - The 3-2-1 runs on the server (`countdown` → `Runner._loop` unpauses at `countdown_end`; snapshot `cd`).
  - Pages get state from **`/stream`** (server-sent events, 60 Hz, gzip with a sync flush per frame; `geom` only when the
    model version changes, `stats` every 0.25 s; the page merges frames into S) instead of fetching `/state` per frame
    (`/state` still exists). Measured 0.2 Mbps (2D) / 1.2 Mbps (3D) per page for Benny vs Apollo. The handler is HTTP/1.1
    keep-alive with Nagle off, so a guest's key POST costs half a round trip.
  - Tested in two browser tabs (host on localhost, guest on the LAN IP) and over Tailscale on Aaron's Mac (MagicDNS name and
    100.x IP: guest join, shared menu, match, P2 driving; Claude's in-app browser blocks requests to tailnet addresses, so that
    part was checked with curl). Not yet between two different computers. v0.2.0 (Dec 6 2026) is the first release with it.
- **Drivers are symmetric** (`Sim.driver(sl)`): `mode` (slot h) = AI_MODES | manual | SCRIPTS; `opp` (slot o) =
  keyboard | SCRIPTS | AI_MODES. A scripted h uses its own `OpponentBrain` with the robots swapped (`_sample_other`).
  An AI o gets its own `Ram` (`ram_o`, made on first use) seeing `camera_bots(sl="o")`, and reads params through a
  `ChainMap`: its mode, its own calibration (`calibrate("o")` → `self.ocal`, redone at reset when its inputs change;
  always on, regardless of autoCal) and, if `pnProfiles`, its robot + arena PN profile; everything else = the sliders.
  Nothing extra runs when o is scripted (the training case).

- **Packaged app (Dec 6 2026, Aaron's ask):** `packaging/` (PyInstaller spec, `build.py`, `requirements-app.txt`, README) +
  `.github/workflows/build-apps.yml` (macOS Apple Silicon / Intel + Windows + Linux x86-64; push a `v*` tag → GitHub Release).
  Linux (Dec 9 2026, Aaron's ask): built in the `python:3.13-bullseye` container (glibc 2.31; a PyInstaller build needs glibc ≥ the
  build machine's; the wheels need ≥ 2.27), shipped as a `.tar.gz` (keeps the executable bit), log in `~/.local/state/nhrl-sim`.
  CI-tested only (no Linux machine; Docker needs more disk than the Mac has free). `run.py --app`
  (automatic when frozen): loading page from a stub server before mujoco is imported, free port, reopens the page if already
  running, log + cwd in `~/Library/Logs/NHRL Sim` / `%LOCALAPPDATA%\NHRL Sim`, Quit button (`/action quit`, app only), quits when
  the last page id unregisters (`/hb?id=`, `/bye?id=`, `Runner.pages`). macOS app has no Dock icon (`LSUIElement`). Builds pin
  mujoco-core 4.1.0 (only the module: no Studio / glfw / PyOpenGL; Intel Mac: mujoco 3.7.0) and numpy < 2.5 (numpy 2.5 rejects `float()` of 1-element arrays: tires.py/damage.py now use `.item()`).
  The app bundles numba (compiled tire model): 0.68.1, or 0.62.1 on Intel Macs (last x86_64 macOS wheels). `tires_jit` ships as a
  real .py (`module_collection_mode`) so numba can cache the kernel in `NUMBA_CACHE_DIR` = the app's log folder `numba-cache/`
  (never inside the signed bundle); the smoke test fails if `/spec` "tiresJit" is false.
  Unsigned: first launch needs Privacy & Security → Open Anyway (macOS) / SmartScreen "Run anyway" (Windows).

---------------------------------------------------------------------------------------------------

## 11. HTML sandbox (`html_sandbox/bink_guidance_sim.html`)

- Single-file kinematic game; runs in any browser.
- Our robot runs a JS port of `ram_ram` with PN / intercept modes, the estimator and scripted
  opponents. Stats are push/min based.
- Bink numbers:
  - bV 9.5 ft/s, bW 1400°/s, first-order lag τ 0.23 s.
  - R = 0.36·PXFT body radius; weapon arc ±20°; 120 fps.
- Weapon power sliders `hWpn` / `oWpn` (default 0.6). The turn rate is capped by
  `turnCap(p) = min(bW, gyroK/(p + 0.011))` with gyroK 111 (fitted from MuJoCo). Q/E change the
  opponent's weapon.
- `huey_guidance_sim.html` is the older Huey version that the slider report was made with.

---------------------------------------------------------------------------------------------------

## 12. Open questions / TODO

- **Apollo:**
  - Top speed: sim says 23.6 ft/s at no load; the report says "over 8 mph". Needs a real
    measurement.
  - Tire μ is guessed (1.0).
  - Weapon ratio after the pulley enlargement is unknown.
  - Part 1040 is asymmetric.
- **Benny:**
  - Top speed: needs a real measurement.
  - Front tread/cleat radius is inferred (r 50 mm, from the wedge being flush).
  - The weapon plateau and drag come from the old blade (Spring 2025). The revamp blade may differ.
  - Per-part masses are rough; total and COM follow Aaron's description.
  - Other configs are still to build.
- **Beater:** flywheel inertia is set from the report's 42.8% (11% below the CAD); drag values come
  from rough battery tests; tireMu is a guess; the BOM weight includes two batteries.
- **Top speed (Apollo, Benny):** the sim matches the BOM maths (1090 kv × 24 V ÷ 14 on the real
  wheel radius ≈ 16 mph). Benny's website info "14.1 mph (max)" is a calculation (22.2 V, 2.75"
  wheel), not a measurement; the reports' "over 8 mph" is the only observation. Aaron is asking the
  mechEs about drive-rate caps and how speed was measured. Match video could settle it.
- **PN profiles were tuned on the old contact physics** (before `tires.py`). Benny's AI full-sends
  (no speed cap; speedExp 0.68): an AI max-drive-throttle slider + a retune were proposed.
- **Mommy Issues:** the drive gearing (23:1) is assumed, the arm servo is invented (Aaron's choice), and
  the drive motor R, current limit, tire and slider μ are guesses (section 6). Ask the team what gearbox
  the drive actually uses,
  and whether it was ever built and weighed. The PN gains were tuned for Bink, not this.
- **Mech Tyson:** weight, battery (4S assumed), Repeat gear ratio, ESCs, bar material and whether the 5 mm wedge gap is
  intended are all unconfirmed (`docs/sources/mech_tyson_notes.md` lists questions for the team). The stacked billet copy was dropped without asking.
- **Box12** is a placeholder. Replace it with real 12 lb robots: other Jörmungandr configs pending, and
  possibly an Apollo variant without the short forks (the team removed them at competition).
- **12 lb tuning:** only Benny has a profile (section 7). Apollo and Beater 12 lb profiles are not
  trained. Per-pixel gains mean half as much in the 16 ft cage (section 4).
- **Benny profile follow-ups:** Aaron is playtesting `benny_12lb` (#35). The re-check stopped after 5 of
  9 candidates (3 never re-checked). Weak vs circling opponents (20–50% timeouts). With the tuned gains
  Benny got flipped ~2× as often (68 vs 35 per 36 matches) — not penalized; a small flip penalty was
  offered but not decided.
- **Weapon-speed switching:** lower while navigating, raise to attack. It should be modelled
  (manual sliders exist), then gains retuned.
- **MuJoCo 4.1.0 (adopted Dec 6 2026; Aaron: small physics differences from 3.7.0 are fine, maybe more correct).** Bare `mj_step`
  15–36% faster, whole sim 1.06–1.34x (up to 1.37x at close range); no code changes. Compared with 3.7.0: `characterize_robot.py`
  steady numbers identical (wheel loads, rpm, spin-up, top speed, weapon-off spin); only chaotic tipping tests moved (full-stick
  turns at high weapon power, hard-reverse wheelies; e.g. Beater 82% + flywheel no longer flips, Mech Tyson tips faster). Nardo walking
  identical. Bench (60 s, 2–3 seeds): 3 lb 23.4 → 23.8 pts/min, 12 lb Benny profile 11.2 → 12.1, per-scenario shifts both ways
  (noise level). Mommy Issues lands upright after the arm flip less often (59% vs 72%, borderline). Waiting on Aaron's playtest;
  PN profiles were tuned on 3.x (and before tires.py), so a retune would be on top of that anyway.
  **Intel Macs stay on 3.7.0** (requirements.txt / requirements-app.txt markers): MuJoCo ships no x86_64 macOS wheels after 3.10.0.
- **Measure on the real robots:** pipeline latency, NHRL-floor tire μ, gyro-limited turn rate vs
  weapon power, top speeds. These are the inputs that move the optimal gains most.
- **Bite/damage** (section 5) are on by default, so bench/tune scores aren't comparable with runs from
  before them (including the Benny profile's 15.23 and the Bink numbers). Use a fresh tuning log or set `bite=false dmg=false`
  to compare. Its numbers are estimates waiting on Aaron's playtest. Possible later step: a flip/KO-aware retune.

---------------------------------------------------------------------------------------------------

## 13. Where the last session left off (Dec 3 2026, ~1 AM)

- Done that session (all pushed to origin/main): Beater B. Barker import + anti-gyro flywheel; inverted
  drive; per-robot scoring; opponents at competition settings; PN profiles + auto-load; tune.py rewrite
  (Optuna TPE, resume, --validate-only, --profile, headless workers); Benny 12 lb profile (#35); settings
  panel reordered into collapsible dropdowns (Arena & robots open, everything else closed).
- Aaron is moving to Claude Code on the desktop, working in `~/git/nhrl-mujoco-sim` directly, so
  tuning and benches can run on his Mac without copy-paste. The Cowork Linux VM is no longer used.
- Next likely asks: feedback from playtesting Benny's profile; maybe a flip penalty or more circling
  focus and a retune; Apollo / Beater 12 lb profiles; Benny/Beater other configs.
- Later (Dec 3 2026): Nardo fork config imported (`nardo_fork`; walker drive + four-bar lifter support in `model.py`/`tires.py`; section 6). Loads in the panel
  (2D and 3D) and runs headless as our robot and as the opponent. Uncommitted at the time of writing. Waiting on Aaron's playtest and the team's real
  Nardo top speed before any PN retune.
- Later (Dec 3 2026): Jörmungandr fork config imported (`jormungandr`; section 6). Loads and runs headless as ours and as the opponent. Uncommitted at the time of writing.
  Open: front wheel radius (22.6 mm assumed), battery/ESC position, tire μ; no PN profile yet.
- Later (Dec 6 2026): Mech Tyson imported (`mech_tyson`, 3 lb Team 5 vertical spinner; section 6). Loads in the panel (2D/3D) and runs headless
  both ways. Uncommitted at the time of writing. Waiting on Aaron's playtest and the team's answers (weight, battery, gearing, wedge height).
- Later (Dec 21 2026): model audit of every robot (renders, hull vs mesh gaps, weapon hook and cleat direction, STEP rebuilds vs committed files).
  Weapons, CAD frames and masses were right. Fixed: Beater's team markers floated 35 mm above the lid and Mech Tyson's 5.5 mm; Jörmungandr's rl cleat was mirrored;
  Nardo's footprint used the raised lifter (camera point 33 mm too far forward) and its starboard rear shaft lacked the driven pulley + collar
  (port-only in the CAD; now 15.67 lb, no "unaccounted" lump); Bink's rails and Apollo's uprights were single convex hulls that filled up to
  30-46 mm of air, now 8 slabs each. The Apollo STL isn't on the Mac, so its slabs were cut from the visual mesh and the matching
  `build_apollo.py` edit is untested. Still open: `col_top` on Apollo and Nardo spans the weapon slot.
- Later (Dec 22 2026): Bink rebuilt from the kit's Mk2.2 STEP with a proper import script (section 6): clean painted meshes, plow and plain-armor configs,
  rear belt 0.85, weapon ratio 1.157, plow in 14 hulls. Waiting on Aaron's playtest; the Bink PN / legacy gains were not retuned.
