# NHRL MuJoCo guidance sim

Any two robots from `models/robots/` fight in an NHRL cage in MuJoCo: the 8×8 ft 3 lb cage
or the 16×16 ft cage used for 12 lb (and 30 lb). Either robot can be driven by the team's
control logic (`ram_ram` port, PN + pointing, intercept) through the same camera model as the
real pipeline, by you (keyboard or RC transmitter), or by a script. Every value is a slider.

New to the project (person or Claude)? Read `CLAUDE.md` first: it records the design decisions,
conventions, measured results and open questions. Longer write-ups are in `docs/reports/`, and the
original browser-only kinematic sandbox is in `html_sandbox/`.

## Run it

```bash
pip install -r requirements.txt   # Python 3.10+; full steps in INSTALL.md
pip install -r requirements-fast.txt   # optional: Numba-compiled tire model, ~1.3-1.7x faster, identical results
python run.py                     # the game, at http://127.0.0.1:8765
python run.py --tuning            # the tuning panel (our robot vs the opponent, stats per logic mode)
```

**Without Python:** a double-click app for macOS, Windows and Linux (x86-64) can be built (it bundles Python
and every library). See [`packaging/README.md`](packaging/README.md). Push a `v*` tag and GitHub Actions builds
all of them and puts them on a GitHub Release.

**Game (default).** A start screen over the arena picks the cage, the **P1** and **P2** robots
(top-down previews at the same scale) and each one's driver: **Human** (keyboard / RC
controller), **AI** (current `ram_ram`, PN + pointing, intercept) or a **script** (still, turret,
advance, juke, jink, evade, orbit) or an **NHRL driver** fitted to real 3 lb fights (rusher, pusher,
patient, or a random one each round; see `docs/reports/nhrl_driving_study.md`). FIGHT (or Enter) builds the arena, counts down 3-2-1 and starts.
A new match opens with a **fighter intro** (about 7 s): a 3D close-up of P2 on "3", P1 on "2", each with a name
card, then the camera pulls back to your view on "1". Enter or Space skips it, and the checkbox under FIGHT turns
it off. Resetting a round (Enter) uses the short 3-2-1.
Both robots start in their painted corners (pink / teal), facing the centre. Each robot's hit
points show as a small **kJ health bar** at the top centre of the frame (it fades when a robot
drives under it); a knockout shows who won, Enter is a rematch and Esc reopens the menu. The
side panel is the same set of sliders, named for P1 / P2: Arena & robots, Controls, Weapons and Game options
are at the top, and everything else is inside **Developer Settings**. Points and stats are still counted from
P1's side. An AI-driven P2 calibrates its own speed and spin, and uses its own robot's PN profile
(`presets/pn/<robot>_<arena>.json`) if there is one, else the PN sliders.

**Tuning (`--tuning`).** The panel as it was: runs at once, "our robot" vs "the opponent",
stats per logic mode. The extra driver choices are there too. Benchmarks and tuning
(`hueysim.bench`, `hueysim.tune`) don't depend on the UI mode and give the same numbers as before.

The panel has a **2D top-down** view and a **3D view** (button or V key). The 3D view
follows robot and arena changes. `--viewer` still opens MuJoCo's native window
(`mjpython run.py --viewer` on macOS), but only for the starting model: it closes itself if
you change robot or arena, because relaunching it in the same process crashes on macOS.

**Driving**

| Setup | Our robot / P1 (grey, pink corner) | Opponent / P2 (blue, teal corner) |
| --- | --- | --- |
| Opponent driver = You (P2 = Human) | your logic | arrows / WASD, Shift = half power, Q / E = weapon −/+, Z / C = flywheel −/+ |
| **PVP**: both Human (Our logic = Manual, Opponent driver = You) | WASD, Left Shift, Q / E weapon, Z / C flywheel | arrows, Right Shift, `,` / `.` weapon, `[` / `]` flywheel |
| Our logic = Manual (P1 = Human), AI or scripted opponent | arrows / WASD, Shift, Q / E, Z / C | AI or script |

With no human driver, Q / E and Z / C adjust the opponent's (P2's) weapon and flywheel.

Keyboard throttle ramps like a stick: by default it takes 0.75 s to go from 0 to full and back
(**Keyboard throttle ramp** in Controls, or Arena & robots with `--tuning`; 0 = instant, as before). Releasing a key at once locks the
wheels, and on a spinner the weapon gyro turns that skid round by up to 90° (Apollo at 60% weapon). Real
drivers let off more gently. Steering has its own ramp, instant by default. An RC transmitter is never ramped.

On an **arm robot** (Mommy Issues) the weapon setting is a servo position instead of a power:
E moves the arm back, Q moves it forward (see [Mommy Issues](#mommy-issues)).

The flywheel keys only matter for robots with an anti-gyro flywheel (Beater). Each robot has its
own **flywheel power** slider next to its weapon power (default 75%, what the team ran), and the
HUD shows the flywheel rpm and how much of the weapon's gyro it cancels right now.

**Upside down:** our autonomous modes (legacy, PN, intercept) use inverted drive when the robot
is upside down. Seen from above, an inverted robot's throttle runs backwards while its turning
doesn't, so the left/right outputs are swapped and negated: (L, R) → (−R, −L). The flip signal is
taken as perfect, as with the team's IMU + image check (toggle: **Inverted drive**). This holds
for the AI on either robot; scripts always do it. Keyboard and controller driving stay raw.

Space pauses, Enter resets the round (in the game: with a countdown), Esc opens the game's menu. **Save settings / Load settings** export and import
JSON; `python run.py --config file.json` starts from one. Settings files saved before the
robot roster existed still load: the old single set of physics keys is applied to both robots.

## Driving with an RC transmitter

You can drive either robot with your real transmitter over USB, in the browser panel's
**Controls** panel (**Controllers** with `--tuning`). It's been set up for:

- **FlySky FS-i6X:** plug in its USB cable, or an FS-SM100 simulator dongle in the trainer port.
- **FrSky X-Lite S/Pro** (OpenTX/EdgeTX): plug in USB-C and pick **USB Joystick (HID)** on the
  radio. If it mounts as a drive, set Model Setup → USB Mode → Ask. If it still doesn't show up,
  turn the internal RF module off for that model.

Steps:

1. Plug the radio in and **move a stick**. Browsers only list a controller after it sends input.
   Chrome or Edge work best.
2. Pick it as **Controller** for our robot and/or the opponent. Two radios give you PvP. Picking it
   switches Our logic to Manual (or Opponent driver to You).
3. Pick a **preset**, then press **Learn** once for each control, because axis order and direction
   differ by OS and radio model:
   - **Arcade:** one stick drives, the other steers.
   - **Tank / mixed on the radio:** CH1 = left, CH2 = right. Use this if your radio model already
     does the robot's mixing, so the sim gets exactly what the ESCs would.
   - **Weapon:** any lever, knob or switch channel. Off → full maps to 0 → 100% on the weapon
     slider.
   - **Flywheel** (optional, Beater): another lever or knob for the anti-gyro flywheel slider. The
     team ran Beater with the left dial on the weapon and the right dial on the flywheel.
4. If the centre or ends look off (common with the FS-i6X's USB mode), press **Calibrate**.

Notes:

- With "controller sets weapon power" on, the weapon channel keeps working when our robot is on an
  autonomous mode. That lets you run your real strategy: weapon speed by hand while the guidance
  law drives.
- Settings are saved in the browser.
- If the controller stops sending for 0.3 s, that robot stops, like a receiver failsafe. After 5 s
  the keyboard takes over again.

## Online multiplayer

One machine runs the sim (the host, P1). A friend joins from their own browser as P2.

Press **Host online game** at the top of the side panel (the packaged app has it too). Or start the
sim already hosting:

```bash
python run.py --online
```

The page shows one or more guest links (`http://<address>:<port>/?join=<secret>`) with Copy buttons,
and the terminal prints them. Send one to your opponent. **Stop hosting** ends it: the guest is
disconnected and the link stops working. With the button, guests use a second port (8766 by default);
the sim's own page stays on localhost only. Your computer opens a port for others only while you're
hosting.

- **Getting them connected:** the easy way is [Tailscale](https://tailscale.com) (free for personal use,
  up to 6 users). Both of you install it and join the same tailnet (invite the friend, or share
  this machine with them). The link then works from anywhere, peer to peer and encrypted, with no
  router setup. Tailscale must be connected when you start hosting (otherwise the page lists only the
  LAN address and says so). A LAN address works only on the same network. macOS may ask whether
  Python / NHRL Sim can accept incoming connections, and Windows Firewall may ask about NHRL Sim: allow it.
- **What the guest can do:** drive P2 with WASD or arrows (Shift = half power), Q / E weapon, Z / C
  flywheel, or with their own RC transmitter or gamepad (the Controllers section on their page shows P2
  only). Space pauses and Enter starts a new round for both players.
- **Shared start screen:** both players use the same menu. Esc on either page opens it on both (the
  match pauses). Each player sees the other's picks live, with a highlight on what just changed, so you can
  pick a robot for the matchup. Either player can change the arena, both robots and both drivers.
  "Human" for P2 means the guest; it's the default while a guest is connected. FIGHT on either page
  runs the same 3-2-1 on both screens. Esc on either page closes it for both and resumes the match.
- **What stays with the host:** the settings panel (every slider), stats, repair, saving and loading
  settings. The host's page says whether a guest is connected.
- **Latency:** the guest's inputs reach the sim in about one round trip (20–40 ms in the same region,
  70–90 ms across the US). The host's inputs have none.
- **Safety:** anyone with the link can drive P2, so share it only with your opponent. A new secret is
  made each run (`--join-token X` keeps a fixed one). Requests without it are refused. Requests that
  come through a tunnel or proxy (cloudflared, ngrok, Tailscale Funnel) are never treated as the host.
- If the guest's page goes quiet for 0.6 s, P2's keys count as released (failsafe). After 5 s the
  guest counts as gone, and P2's keyboard is the host's again.
- **Bandwidth:** the state is pushed 60 times a second (server-sent events, gzip). Measured in a
  Benny vs Apollo match: 0.2 Mbps in 2D and 1.2 Mbps in 3D (robot poses each frame), plus a one-time
  1–5 MB of meshes when the 3D view opens. That's per guest, on the host's upload.

## Robots and arenas

Pick **Arena**, **Our robot** and **Opponent robot** in the **Arena & robots** section at the top of the panel. Picking a
robot loads its specs (mass, battery, drive motor, gearing, ESC limit, tire μ, weapon motor)
into that robot's own physics sliders, and the model rebuilds right away.

| id | What | Notes |
| --- | --- | --- |
| `bink` | Bink (Peter Bar Kit), 3 lb, titanium plow | from the kit's Mk2.2 STEP + BOM (`build_bink.py`) |
| `bink_noplow` | Bink with the kit's plain front armor, 2.85 lb | same STEP: 302 armor blocks instead of the plow and its mounts |
| `box3` | 3 lb box pusher, no weapon | Bink drive |
| `box12` | 12 lb box pusher, no weapon | **placeholder** drive specs until the team's 12 lb robots are imported |
| `apollo` | Apollo (Kinetic, 12 lb vertical spinner), fork config | from the CAD + BOM + Fall 2025 / Spring 2026 reports, see below |
| `benny` | Benny R. Johm (Kinetic, 12 lb hub-motor drum), big-wedge config | from the STEP (with CAD colours) + Fall 2024 – Spring 2026 reports, see below |
| `beater` | Beater B. Barker (Kinetic, 14.1 lb beater bar with an anti-gyro flywheel), medium-wedge config | from the STEP + BOM + Fall 2023 / Spring 2024 reports, see below |
| `mommy_issues` | Mommy Issues (CRC "for fun" 3 lb arm bot, 4.4 lb as designed): two rear wheels, front sliders, servo-driven sign arms | from the STEP + base-kit BOM; drive gearing, motor numbers and the arm servo guessed, see below |
| `nardo_fork` | Nardo (CRC Sportsman 2025 revamp, fork config, 15.65 lb): cleated shuffler (cam-driven walking treads) with a 4-bar lifter | from the STEP + reports/BOMs; gearing, lifter stops and servo, spike material guessed, see `docs/sources/nardo_notes.md` |
| `jormungandr` | Jörmungandr (CRC Sportsman, 11.86 lb vertical spinner), fork config | from the STEP + Fall 2025 report, BOM and speccer; front wheel size and battery position guessed, see `docs/sources/jormungandr_notes.md` |
| `mech_tyson` | Mech Tyson (CRC Team 5, 3 lb vertical spinner, 2.55 lb as designed): two-tooth bar behind a full-width wedge, belted 4WD | from the STEP + a two-line BOM; materials, battery, electronics and drive gearing guessed, see `docs/sources/mech_tyson_notes.md` |

Each robot is a folder with a `robot.json` (geometry, wheels, drive and weapon specs) and
optional meshes. Name collision meshes `col_*` and list them as `body_hulls`, `wedge_hulls`
or weapon `hulls`, because the scoring classifies contacts by those groups.

The camera frame is always 700 px = arena width (as in your pipeline), so in the 16 ft cage
one pixel is twice as far. Gains that are per pixel (the speed PIDs) act half as strongly
there; the angle-based ones don't change.

**Floors** (`models/textures/nhrl_floor_{3lb,12lb}.png`, 2048 px) are rebuilt from real cage
footage. The 3 lb floor (NHRL logo, octagon, pink/teal corners) comes from the median of a
top-down match video, so the robots disappear. The 12 lb floor (Pro Tour layout) comes from a
perspective-corrected photo. Both were then cleaned: lighting normalized, every pixel
classified into the paint colours, debris and scuffs removed, and repeated stencils
rebuilt from all their copies. They're re-coloured with unwashed paint colours and seams.
The helper code is in `tools/floor_reconstruction/`. `tools/make_floor.py` still makes a
plain procedural floor if you want one.

## Apollo

Built by `tools/robot_import/build_apollo.py` from the Fusion STL (fork configuration). The
right long stabilizing fork was missing in the export, so the left one is mirrored. A stray
screw and the spacer where the second fork mounts are dropped.

| Piece | Value | Source |
| --- | --- | --- |
| Mass | 12.0 lb total: chassis 4.13 kg, weapon 1.15 kg, wheels 35–50 g each | BOM part weights; unlisted parts from volume × density, scaled to the 12 lb weigh-in |
| Weight split | 88% on the front wheels, 12% on the rear (cleated) wheels; COM 16 mm left of centre (battery side) | CAD + masses (the Spring report says most weight is over the front wheels) |
| Weapon | Steel cross blade 879 g + pulleys, interfaces, bolts: I = 2.96e-3 kg·m² (blade alone 2.81e-3, which matches the report's 153.6 oz·in²); tip radius 108 mm | CAD, BOM, Fall report |
| Weapon motor | BadAss 3520-880kv, 0.014 Ω; 1.43:1 belt ratio (sleeve groove r 0.975 in, pulley groove r 1.407 in); V-Good 120A ESC; drag fitted so 100% gives 13,200 rpm | maker's page, CAD, Spring report |
| Weapon throttle | Slider = stick %. Speed follows the measured curve: 50% → 10,500 rpm, 60% → 10,820, 70% → 12,720, 80%+ → 13,200 | Spring 2026 frequency test |
| Drive | Per side: BadAss 2320-1090kv (0.056 Ω) + Repeat Ultra Mk2 14:1 on the front wheel; rear wheel belted 1:1; Repeat AM32 35A ESC | BOM, maker's pages |
| Wheels | Front urethane tread r = 1.45 in, rear cleated r = 1.545 in (cleat tips), tire μ 1.0 (estimate) | CAD |
| Battery | GNB 6S LiHV 4500 mAh (22.8 V nominal, 26.1 V full); sim uses 24 V under load | BOM |

Behaviour the sim produces (check against the real robot):

- Top speed is 23.6 ft/s (16 mph) at no load. The Fall report quotes "over 8 mph". If the
  real robot is closer to 8–10 mph, lower Drive kv or battery voltage, or raise the gear ratio.
- 0 → 90% weapon speed takes about 2.9 s at full stick.
- Angular momentum is about 3.3 N·m·s at 60% stick, roughly 17× Bink's. Apollo's weight over its
  wheel track resists about 12 N·m of roll torque, so it starts lifting a side above about 210°/s
  of turning at that weapon speed. A full spin
  turn reaches about 280°/s, with 40° of roll, and the stabilizing forks touch the floor when
  it pitches or brakes hard. This matches the reports' "chassis lifts while turning" and
  "forks stop it tipping forward".

## Benny R. Johm

Built by `tools/robot_import/build_benny.py` from the Fusion **STEP** export. Unlike Apollo's
STL, the STEP keeps part names and colours, so parts are picked by name and painted with the
CAD colours. The config is the big wedge (matches the team's render). Several things in the
STEP needed fixing:

- The STEP also holds a parked steep-wedge set about 120 mm above the robot and a stray slotted
  piece below it. Both are dropped.
- A 72 mm steel disc named `"WeaponPulley"?` overlaps the drum's dead end. It isn't in the
  reports, so it's dropped too.
- The STEP splits some solids into one body per face colour (e.g. the top plate's edges vs its
  faces), so these are merged back before volumes are taken.
- The top plate comes through with black faces. It's painted grey, as in the team's render and
  the USD.
- The **front urethane and front cleats are missing** from both the STEP and the USD. They're
  rebuilt: a tread ring plus the rear cleat scaled up, to a 50 mm contact radius. That's the
  radius at which the big wedge sits flush with the floor; the reports say the wedges were
  "flush with the ground with front and back cleats".

| Piece | Value | Source |
| --- | --- | --- |
| Mass | 12.0 lb total: chassis 3.58 kg, weapon 1.48 kg, wheels 90–100 g each. Per-part masses are rough (metal parts volume × density, 3D-printed parts share the rest) | weigh-in; the team says the part weights aren't reliable |
| COM | Centred left/right; fore/aft 40% of the way from the battery to the weapon axle; 72% of the weight on the front wheels | the team ("between the battery and the weapon") |
| Stance | Rests 5° nose-up on the big front wheels (r 50 mm) and the rear cleats (r 39.6 mm); invertible, symmetric top/bottom | CAD + rebuilt front wheel |
| Weapon | 2-tooth S7 drum, 3.5 in dia (tip r 44.45 mm), 1,297 g + TPU shock absorber + spinning half of the motor: I = 1.20e-3 kg·m² (blade alone 1.135e-3); hub motor, direct drive | CAD (revamp blade), Fall 2024 / Fall 2025 reports |
| Weapon motor | BadAss 3530-890kv (0.014 Ω, 321 g), 120A ESC (same brand as Apollo's) | team, maker's page |
| Weapon speed | Plateau 13,200 rpm = 137 mph tip, the measured value. It's **current-limited**: drag is fitted so the 120 A limit holds 13,200 rpm, which takes ~1.8 kW and matches the measured 3,600 mAh per 3 min at top speed. 50% stick → 10,000 rpm; the plateau is reached from ~75% stick | Spring 2025 frequency/battery tests (old blade) |
| Drive | Per side: BadAss 2320-1090kv + Repeat Ultra Mk2 14:1 straight onto the **rear** cleat wheel (inside the billet), Repeat AM32 35A ESC; front wheel belted from it, 27T → 37T (front turns 0.73× the rear, so it scrubs ~8%, as on the real robot) | team (same as Apollo), reports, pulley teeth counted in the CAD |
| Battery | 6S LiHV 4500 shared with Apollo; 24 V under load | Spring 2026 report |

Behaviour the sim produces (check against the real robot):

- Top speed is about 23 ft/s (16 mph) at no load: the same open question as Apollo.
- 0 → 90% weapon in about 2.5 s at full stick; L ≈ 1.6 N·m·s at full speed (about half of
  Apollo's).
- Gyro: turning in place is capped near 250°/s at 60%+ weapon, with up to 38° of roll (one side
  lifts), and about 560°/s at 30%. The reports describe Benny flipping over from gyro.
- The hard-reverse line in `characterize_robot.py` hits the far wall and the wedge levers the
  robot over. That's a test artifact; normal driving pitches only ±2°.

## Beater B. Barker

Built by `tools/robot_import/build_beater.py` from the Fusion STEP (same approach as Benny: parts
by CAD name, CAD colours). The CAD's config is the **medium wedges** (one Ti wedge per side, no
fork). A duplicate set of wedge nut strips is dropped. The CAD is missing some hardware on one
side, so it's mirrored from the other: the left rear wheel's bearings, spacers and cleat screws,
the starboard drive-motor cover, and three wheel-guard standoff screws.

Beater's weapon is a beater bar with a **counter-rotating brass flywheel** inside it, on its own
motor, ESC and throttle. In the sim the flywheel is a second spinning body on the same axle,
spinning the other way. Its angular momentum subtracts from the weapon's, so the gyro you feel
when turning shrinks. Nothing about this is scripted.

| Piece | Value | Source |
| --- | --- | --- |
| Mass | **14.113 lb**, BOM total (minibot bonus). BOM lines are spread over their CAD bodies by volume; 247 g of BOM mass with no CAD body (wiring, connectors, receiver, …) sits above the battery. Chassis 4.32 kg, weapon 0.90 kg, flywheel 0.72 kg, wheels 97 / 134 g | BOM. Note: the BOM total counts both the 242 g and 592 g battery lines, and the Spring 2024 report gives a 13.2 lb limit |
| COM | 24 mm ahead of mid-wheelbase, 49 mm up: **66% of the weight on the front wheels** | CAD + BOM; the report says the weapon's weight holds the front down |
| Weapon | S7 beater bar 803 g + PA6-CF pulley + screws: I = 1.77e-3 kg·m² (report's MATLAB: 1.72e-3); tip r 65 mm | CAD, BOM, Fall 2023 report |
| Weapon motor | BadAss 2820-910kv (0.047 Ω), V-Good 100 A ESC, belt 1.284:1 (the competition 1.8 in pulley) | BOM, Spring 2024 report, CAD |
| Flywheel | 3 in × 0.125 in brass tube 412 g + 2 Al support disks + pulley rod + pulley; BadAss 2814-1120kv (0.046 Ω), V-Good 60 A ESC, belt 1.064:1 | BOM, Fall 2023 report |
| Gyro cancellation | The report's **42.8%** (weapon 16,071 rpm with the old 2 in pulley, flywheel 19,885 rpm at 75%). The flywheel inertia is set to give exactly that: 6.11e-4 kg·m², **11% below** the CAD's 6.87e-4 (the CAD would give 48%) | Fall 2023 report, Table 5 |
| Drag | Weapon 10.8%, flywheel 11.4% of no-load speed, fitted to the battery tests (weapon + flywheel ~1.5 kW for 3.5 min; flywheel alone ~0.56 kW at 75%). Rough: those tests had melting connectors and a different pulley | Spring 2024 report |
| Drive | Per side: BadAss 2315-1110kv (0.102 Ω) + Longbox 19.2:1 + 25T pulley, belted to **both** wheels (22T front, 27T rear); Lumenier 51A ESC. The cleat tips (r 30.2 / 37.0 mm) run at the same surface speed front and rear. Contact is on the cleats (4-cleat drive at competition); μ 1.0 is a guess | BOM, Fall 2023 report Table 9, CAD |
| Battery | SMC 6S LiHV 4400 mAh, 24 V under load | Spring 2024 report |
| Wedges | The CAD wedges sit exactly flush with the floor. In the sim a flush wedge would carry the nose (the real cleats sink into the plywood), so the wedge collision hulls ride 1.5 mm up | — |

Against the reports (theirs are no-load calculations at 25.2 V; the sim is 24 V with drag):

| | Report | Sim |
| --- | --- | --- |
| Top speed | 10.8 mph | 11.1 mph (16.3 ft/s) |
| Weapon, full stick | 17,856 rpm, 272 mph, 2.3 s to 95% | 15,170 rpm, 230 mph, 2.4 s to 90%. Without drag at 24 V the sim's formula gives 17,010 rpm (= 17,856 × 24/25.2) |
| Flywheel at 75% | 19,885 rpm | 16,730 rpm (no drag at 24 V: 18,940) |
| Cancellation | 42.8% (2 in pulley), so 38.5% with the 1.8 in pulley at full weapon | 38.3% at full weapon / 75% flywheel; 47.8% at 80% weapon; 64% at 60% weapon |

Behaviour the sim produces:

- Turning in place at full stick: 1,300°/s with the weapon off. At 60% weapon it drops to
  280°/s with 35° of roll without the flywheel, and 810°/s with 5° of roll with the flywheel at
  75%. At full weapon, even with the flywheel, full-stick spins lift one side (~37° of roll). The
  Spring 2024 report describes this: Beater lifted its wheels in a quick turn against Junkernaut
  after the faster pulley raised the weapon's gyro. Their suggested fix was to throttle the weapon
  down more than the flywheel, and the sliders let you try that.
- The hard-reverse line in `characterize_robot.py` hits the far wall (a test artifact, as with
  the other 12 lb robots).

## Mommy Issues

A 3 lb robot the team designed for fun. It's an aluminium box with a face cut into its front plate,
two drive wheels at the back and two printed domes that slide on the floor at the front. The weapon
is an **arm**: a ¼" steel axle near the front carries two posts with signs on top. The real robot swings
it with a geared brushless motor; the sim drives it as a **position servo** instead (Aaron's choice). Built by `tools/robot_import/build_mommy.py` from the Fusion STEP and the team's
"Group 2 Base Kit" BOM. The CAD is incomplete, so several numbers are guesses (marked below).

| Piece | Value | Source |
| --- | --- | --- |
| Mass | **4.40 lb** as designed (over the 3 lb class: Aaron's choice; the mass slider can change it). The ¼" 6061 box is 1117 g by CAD volume (BOM: 2.63 lb of plate). 45% of the weight on the sliders, 55% on the wheels | BOM, CAD |
| Drive | Racerstar 2300 kv (2204) per rear wheel, BaneBots T40 cut to 2" × ½", 3S 2200 mAh at 11.5 V. **Assumed 23:1 gearbox**: the CAD draws the wheel straight on the motor bell, which would be ~70 m/s. R 0.14 Ω, ilim 30 A (pack-limited), μ 0.9: all estimates | BOM; gearing, R, μ guessed |
| Sliders | Two 1" printed domes, modelled as spheres. Friction comes from the **Floor sliders μ** slider (0.25, estimate), using the same normal-only contact + Coulomb force as the tires | CAD |
| Arm | 201 g (BOM bar stock + axle), COM 32 mm above the axle, I = 4.2e-4 kg·m² + 2e-3 servo gear-train armature | BOM, CAD |
| Arm servo | A strong standard-size servo, about the size of the 2826 weapon motor: **30 kg·cm (2.94 N·m) stall, 0.10 s/60°** (10.5 rad/s). Modelled as a gearmotor (torque falls linearly with speed) under a position loop: full power until within 6° of the target, then proportional. Not from the BOM/CAD (Aaron: servo-style control preferred) | chosen |
| Arm travel | Hard stops where the hands hit our own body: back −71.5° (signs on the top plate), forward 233.8° (round under the robot, against the chassis underside). The floor is in the way from ~121° when the robot is level, so beyond that the servo pushes the robot up | CAD |

**Driving the arm** (manual only: the AI never moves it). The weapon slider is the servo position:
**100% = all the way back** (−71.5°), **76.6% = upright** (where it starts), **0% = all the way down**,
round under the robot to the chassis bottom (233.8°). Each Q / E press moves it 10% (~30°); the
opponent uses `,` / `.` in PVP. An RC weapon lever or knob maps straight onto it, as for spinners.

Behaviour the sim produces:

- Top speed 9.7 ft/s, 1,700°/s spin in place. It wheelies up to ~24° nose-up on a full-throttle
  launch: the COM is high and only 35 mm ahead of the wheel axle.
- Servo moves: upright → fully back in 0.12 s; upright → 50% (81° forward) in 0.14 s; upright →
  0% (wrapped under) in 0.42 s, lifting the nose ~30°. Peak arm speed 10.4 rad/s (sign tips ~0.9 m/s).
- Jumping straight from 0% to 100% swings the arm back out from under the robot through the floor
  and flips it over backwards; stepping it back in smaller moves doesn't.
- Upside down, the arm usually rights it (the arms reach the floor first), but the flip can leave it
  balanced on its end (dropped from 64 slightly different poses: 59% landed upright on MuJoCo 4.1.0,
  72% on 3.7.0). Its wheels don't reach the floor when it's inverted, so the arm is the only way back.

## Nardo

Nardo (CRC Sportsman subteam) has no wheels. Each side has two shafts with eccentric cams, and four rigid treads ride on them so every tread stays level
while it circles. A tread on the floor walks the robot forward at about 0.9 x the cam radius x the shaft speed, and the next tread takes over every quarter
turn. The treads carry spikes (track spikes) on their undersides. The model runs the real linkage (the cam radius, 6.22 mm, comes from the CAD) and
puts friction on the spike feet through the cleat model in `hueysim/tires.py`.

The weapon is a 4-bar lifter. The weapon slider is its **position**, like Mommy Issues' arm: 0 = stowed, 1 = raised (about 4 in of hook rise, up to where the front bar stands vertical). Q/E move it, and the AI
never touches it. The HUD shows the crank angle ("arm N deg").

At full throttle the model walks at about 4 ft/s (2.75 mph), well under the reports' 6 to 8 mph, because the CAD cam radius is 6.22 mm, not the 0.75 in the report
quotes. The gear ratio (19.2:1), lifter stops, lifter servo limits and the spike material are guesses; `docs/sources/nardo_notes.md` lists them. Only the fork
config is built. Inverted, the robot sits on its lifter arms and cannot drive. No PN profile is trained for it: the Bink gains are far too aggressive for a walker.

## Jörmungandr

Jörmungandr (CRC Sportsman subteam) is a 11.86 lb one-tooth vertical spinner with the same drive as Apollo and Benny (BadAss 2320-1090 kV, Ultra Mk2 14:1, AM32 35 A, 6S). The rear wheels
are driven and cleated; the front wheels are belted to them (21T to 13T). The weapon is a BadAss 3520-880 kV on a 1.405 flat belt, and its throttle map reproduces the team's measured
rpm table (7,500 at 40% up to 14,480 at 100%). The team caps it at 75%, which is the opponent default.

Guesses: the front wheel radius (22.6 mm, the CAD shows 19.0 mm), where the battery and ESCs sit (the CAD has none; the robot comes out 84% front-heavy), and tire friction.
`docs/sources/jormungandr_notes.md` lists them. Only the fork config is built, and the leftover hammersaw plates, casting mold and duplicate uprights in the STEP are removed by the build script.
No PN profile is trained for it yet.

## Mech Tyson

Mech Tyson (CRC "Team 5", Dec 2026) is a 3 lb vertical spinner. A two-tooth steel bar (tip radius 38 mm) spins on a live shaft
between two uprights, in a notch at the front of a machined U-shaped billet, behind a full-width printed wedge. The BadAss
2310-900 kV weapon motor sits under the bar and the belt runs straight on its can (1.047:1). A Repeat gearmotor drives each
rear wheel, and the front wheels are belted 1:1. The belts aren't drawn, but every wheel has the same moulded pulley.

The BOM only lists the motors, so most numbers are guesses (`docs/sources/mech_tyson_notes.md` lists them):
- Materials: steel bar, 6061 billet, top plate and uprights, printed wedge, guards and wheels.
- Battery and ESCs: a 4S 650 mAh pack and the ESCs, neither in the CAD.
- Drive: Bink's Repeat Drive Max numbers (2100 kV, 27:1, 8 A).

It comes out at **2.55 lb as designed**, and Aaron chose to keep that rather than scale it to the 3 lb limit (the mass slider can change it). The STEP's top-plate
component holds a stacked copy of the billet, which the build script drops.

Behaviour the sim produces:
- Top speed 8.7 ft/s.
- Weapon: 12,070 rpm at 100% (0 → 90% in 0.56 s). Its L of 0.14 N·m·s is about Bink's at 50%.
- Weight split: 77% on the front wheels.
- Gyro: a full-stick spin turn tips it at 60% weapon and gyro-flips it at 82% and above.
- The wedge and billet sit 5 mm off the floor in the CAD, so Bink's floor-level plow gets under it.

No PN profile is trained for it.

## What's modelled (and from where)

| Piece | Model | Source |
| --- | --- | --- |
| Geometry | CAD meshes for looks; convex hulls of the plow, front/side armor, rails, butt and weapon disks for collision | Bink STEP |
| Mass | 3.0 lb total (slider) incl. 140 g battery; chassis COM from the CAD with BOM materials | CAD + BOM + battery page |
| Drive | Per side: Repeat Drive Max (2100 kv, 27:1) on the front wheel; a belt constraint drives the rear wheel at 17/20 of its rpm (17T front hub, 20T rear hub, counted in the CAD), so the 37 mm LEGO fronts and 43.2 mm rears roll at the same surface speed | BOM, Repeat |
| Drive motor | Torque–speed line from kv, winding resistance and battery voltage, capped by the AM32 current limit (8 A/side default) | Repeat AM32 dual ESC |
| Battery | 5S; "voltage under load" slider, default 19.5 V | Palm Power 5S 850 mAh |
| Weapon | One spinning hinge joint, 275 g, inertia 1.15×10⁻⁴ kg·m² from the CAD; 2836 1800 kv motor curve, 45 A ESC limit, 1.157:1 belt ratio (belt lands + belt length in the CAD), drag slider. Per-robot **target weapon power** (default 60% → ~16,400 rpm) | CAD, BOM |
| Gyro | Not hand-coded: it comes from the rigid-body dynamics of the spinning weapon on the chassis | — |
| Cage | ¾" plywood floor with Behr Pro i300 dead-flat latex; LEGO tire μ slider (default 0.8, an estimate). Closed box (walls + roof), as the real cages are | NHRL wiki |
| Tires | Floor friction is computed outside MuJoCo's contact solver (`hueysim/tires.py`): regularised Coulomb with a friction ellipse, so skids don't chatter. Titanium cleats grip harder while the teeth are set in the wood and keep most of it while sliding (Contact sliders; estimates) | tested |
| Physics step | Implicit integrator, 0.2 ms normally; 0.1 ms while a spinning weapon (> ~500 rpm) can reach the other robot (within `nearDist` and the tooth circle within 5 cm of the other robot's collision bounding spheres; `fineSpin` off = whenever the robots are within `nearDist`). Pushing, lifting and arm fights stay at 0.2 ms, about 2× faster. Larger steps make the gyro numerically unstable | tested |

### Weapon bite and damage (section "Weapon bite & damage")

A spinner's tooth moves 6–15 mm per physics step (Benny ~61 m/s at the tip, Apollo ~150 m/s), so
MuJoCo's soft contact can't catch an armour edge the way a real tooth does: hits just shoved the
target. `hueysim/damage.py` adds two layers on top. Both are on by default and each has an off switch.

- **Bite.** Each time a tooth comes round while the weapon touches the other robot, bite depth =
  how fast the target closes into the weapon's circle × the time between teeth (robot.json
  `weapon.teeth`: Apollo and Jörmungandr 1, the rest 2). Under `biteMin` (0.5 mm) the tooth skims and
  the soft contact handles it as before. Otherwise it catches: one impulse along the tooth's path, a
  share of the impulse that would stop the tooth dead (`biteK` 0.3 at a full bite of `biteFull`
  5 mm, less for shallower bites). It goes through the full inertia of both robots, so the weapon
  slows, the target is thrown along the tooth's path and the attacker recoils, with momentum
  conserved. That catch replaces the soft contact for that strike.
- **Damage.** The energy a catch absorbs comes off what the tooth hit: hit points for the body
  (600 J for a 3 lb robot, 6000 J for a 12 lb one, × `hpMul`; robot.json `hp_j` overrides), ×0.4 on
  wedges and forks, a wheel's own hit points (15% of the robot's) for a wheel, which then loses all
  grip. Hits on a weapon do no damage (weapons work until they break, and breaking isn't modelled).
  At zero hit points the robot is knocked out (no power); scoring `sKO` +2 / `sKOd` −2. Damage carries
  across rounds until a KO, **Reset stats** or **Repair**.

Measured on the stock scenarios (median per hit, before → after): Apollo throws the target
upward at 1.4 → 4.2 m/s (about 3 ft) with a 22 → 39% rpm drop; Benny 1.9 → 2.6 m/s (max 8);
Bink's opponents flip 2.3 → 6.8 times a minute. No measurable slowdown.

**All of these numbers are estimates** (`biteK`, the bite depths, hit points, the wedge factor).
There's still no armour compression, so tune them by feel and against match video, not from
first principles.

## What the physics says about Bink's driving (check these against the real robot)

| Measure | Weapon off | Weapon 60% (16.9k rpm) |
| --- | --- | --- |
| Top speed | 9.5 ft/s | 9.5 ft/s |
| 0 → 63% of top speed | 0.23 s | 0.23 s |
| Spin in place, full turn | ~1,400°/s | ~160°/s, wobbling, one side lifts |
| Turn rate at turn = 0.2 | ~350°/s | ~135°/s |
| Spin-up 0 → 60% from rest | — | ~1 s, no tipping (<0.4°) |

The weapon stores about 0.19 N·m·s of angular momentum. Turning at more than about 280°/s
needs more roll torque than Bink's weight can resist, and even gentler turns move load
from one side to the other, so turning is gyro-limited at about 110–180°/s.

## Batch runs and tuning

```bash
python -m hueysim.bench                                    # defaults vs 7 scripted opponents
python -m hueysim.bench --set mode=legacy --secs 120
python -m hueysim.bench --sweep pnTurnKp=0.004,0.008,0.012
python -m hueysim.tune --mode pn --budget 100 --out tuned_pn.json
```

Bink tunings (weapons fixed at 50%, scored with the contact-type points below) are in
`presets/`: `bink_legacy_tuned.json` (your `ram_ram` logic with new gains) and
`bink_pn_tuned.json` (also the built-in default). On fresh seeds they tie: 19.0 ± 0.5 vs
18.4 ± 0.5 points/min, against 16.4 for the current gains. `presets/old_huey_model/` holds
the earlier Huey tunings.

Scoring (sliders under "Scoring"): our weapon → their body +1, weapon clash +0.5, wedge
on wedge +0.25, our wedge → their body +0.25, their weapon → our body −1, their weapon → our
wedge −0.5. A round ends at a ±1 event or after N = 2 scoring events. Bench scenarios use
opponents `bink`, `bink_noplow` and `box3` (e.g. `--scen bink:turret,box3:evade`).

**Per-robot scoring.** A robot can override these when it's ours (`"scoring"` in its
`robot.json`; the panel loads them when you pick it). Benny: our wedge → their body **+0.5**
(a drum wins by getting under the opponent), their weapon → our wedge **−0.4** (the big wedge is
armour), weapon clash **0** (no impact physics, and Benny's drum stores less energy than
Apollo's or Beater's).

**Opponent weapon power.** In bench and tuning runs, opponents run at their team's competition
setting (`"competition"` in `robot.json`): Apollo 60% stick, Benny 65%, Beater full weapon with
the flywheel at 75%.

### PN profiles per robot and arena

Tuned PN + pointing gains live in `presets/pn/<robot>_<arena>.json`. The panel loads the one for
our robot and arena whenever either changes (toggle **Load the PN profile…**). `bink_3lb` is the
Bink tuning above. `benny_12lb` (Dec 2026) scored 15.2 ± 0.4 pts/min on fresh seeds against the
12 lb robots vs 9.9 ± 0.2 for the Bink gains; the big gains are against Benny and Beater (≈ 7.6 → 14–15).
Train one with:

```bash
python -m hueysim.tune --mode pn --robot benny --arena 12lb --fixed hWpn=0.65 --budget 150 --jobs 8 --profile
```

The search uses Optuna's multivariate TPE (`pip install optuna`), starting from the robot's current
profile or the defaults; `--sampler random` gives the older random search + local refinement.
In the 12 lb cage the default scenarios are Apollo, Benny and Beater × turret / advance / juke /
evade / circle / jink. The search also tunes the PN distance settings (`rNear`, `pnOff`, `pnFull`,
`pnMax`), since the 16 ft cage changes the scale. Every candidate is logged to
`tuning_runs/pn_<robot>_<arena>.jsonl`: if the run stops (laptop sleeps, Ctrl+C), the same command
continues where it left off (`--fresh` starts over). The winner is checked against the starting
gains on fresh seeds before the profile is written. With this much noise, re-check a wider field
afterwards (no search; replays the logged run's top candidates one seed at a time):

```bash
python -m hueysim.tune --mode pn --robot benny --arena 12lb --fixed hWpn=0.65 --validate-only --top 8 --val-seeds 4 --jobs 7 --profile
```

It prints each candidate's fresh-seed mean ± SE and per-opponent scores, writes
`tuning_runs/<name>_recheck.json`, and (with `--profile`) makes the winner the profile.

## Files

```
run.py                   start the game (default) or the tuning panel (--tuning), + optional native viewer
hueysim/params.py        every slider: range, default, live vs on-reset
hueysim/model.py         robot registry, arenas, MJCF builder, motor/ESC/battery model
hueysim/control.py       ram_ram port + PN + intercept + estimator
hueysim/opponents.py     keyboard + scripted opponents
hueysim/sim.py           physics loop, adaptive timestep, camera model, hit stats, calibration
hueysim/damage.py        weapon bite impulses + hit points / wheel damage / KOs
hueysim/server.py        real-time runner + HTTP API for the panel
hueysim/web/index.html   the panel: game start screen + health bars, or the tuning panel (2D canvas + three.js 3D view)
hueysim/web/vendor/      three.js 0.170 (MIT), served locally so it works offline
models/robots/<id>/      one robot.json per robot
hueysim/bench.py         headless scenario scoring (points/min), scenario sets per arena
hueysim/tune.py          gain search (Optuna TPE), resumable, fresh-seed re-check, PN profiles
presets/                 saved settings; presets/pn/<robot>_<arena>.json = PN profiles the panel auto-loads
tuning_runs/             tuning logs (not in git)
models/meshes/<robot>/   CAD-derived visual + collision meshes and derived inertias (bink, apollo, benny, beater, mommy_issues, nardo_fork, jormungandr, mech_tyson)
models/meshes/huey_legacy/  the old Huey meshes
models/textures/         generated floor textures (+ your logo.png)
tools/make_floor.py      floor texture generator
tools/robot_import/      CAD -> robot model scripts (build_apollo.py from STL, build_bink.py / build_benny.py / build_beater.py / build_mommy.py / build_nardo.py / build_jormungandr.py / build_mech_tyson.py from STEP)
tools/dev/characterize_robot.py  physics sanity check for any robot
docs/reports/            tuning and slider-effects reports
docs/sources/            the team's design reports and BOMs the robot models come from
html_sandbox/            the original single-file browser sandbox
CLAUDE.md                project context for whoever picks this up next
```
