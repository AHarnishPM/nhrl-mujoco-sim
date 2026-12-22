# Nardo (Sportsman subteam, 18 lb walker + 4-bar lifter): facts pulled from the CRC Drive

Pulled Dec 3 2026 from the CRC shared drive (read-only) for the import of the **2025 Nardo Revamp**.
Nothing here has been checked against CAD yet. Values marked **(inferred)** are my reading of the notes,
**(guess)** are not documented. When the STEP arrives, CAD wins over everything on this page.

## What the documents are

| Drive file | What it holds |
| --- | --- |
| `CRC_Sportsman_Fall_2023_Report` (Leonardo, "Leo") | The original walker: kinematics, cam maths, tread design. Nardo's drive is "mostly carried over Leo's" |
| `CRC_Sportsman_Spring_2024_Report` (Nardo) | The build: motor/gearbox, 4-bar lifter, chassis, fire/ESC problems, competition (Apr 20 2024), critiques |
| `Meeting Documentation` (Spring 2024) | Day-by-day design log: belt/pulley numbers, 4-bar parameter table, assembly order |
| `Nardo BOM` (tab "ACTUAL FINAL BOM") | Per-part weights from CAD, purchased parts and links |
| `Nardo Weight Spreadsheet` | Per-part weights (13.56 lb total: older/partial) |
| `Nardo circuit diagram` | Slides, text only: battery, switch, BEC, 2 drive ESCs, 1 weapon ESC, receiver |
| `Sportsman Post-Comp Debrief` (May 2024) | "Nardo lasted two seconds"; plan: re-run Nardo, change only the nut strips |
| `Nardo Revamp Bill of Materials (BOM)` (Jan 2025) | **The whole documented revamp**: 3 lines (below) |
| `NHRL Registration Questions` (Mar 2025) | "Method of movement is not wheel based", "4 bar lifter that's also a walker", "very tanky" |

The Spring 2025 and Fall 2024 Sportsman reports are about **Capsize** (a different robot), and the Fall 2025
report is **Jörmungandr**. They only mention Nardo in passing (Nardo's wedges, forks and nut strips failed;
"a walker system is slower"). There is no revamp design report.

## What the revamp changed (Nardo Revamp BOM, 2024-2025, $461)

1. **2 drive ESCs: AM32 Crawler 80 A, 2-8S, bidirectional** (RhinoESC). Replaces the Tiger F35A / HAKRC 35 A (Spring 2024
   fires). Capsize's report confirms the lesson: the old ESCs "were not bi-directional" and the gearboxes locked up.
2. **Aluminum nut-strip stock** (6061, 10 x 10 mm) to machine down. The 3D-printed PLA-CF nut strips were what broke.
3. **Weapon motor: ServoCity 32 RPM HD Premium Planetary Gear Motor** (was 16 RPM). Note: "increase the speed of the weapon".

Everything else is assumed unchanged from Spring 2024 (debrief: "take back to comp, only change nut strips").

## Drive: the shuffler

- Walker types get NHRL's 150% weight bonus: 12 lb class -> **18 lb limit**. Nardo weighed in at **17 lb 15 oz** (BOM total
  17.591 lb). Aaron to say which to model.
- **Per side**: 1 motor + gearbox, belt to the **rear** drive shaft (actuated from the back "because there is more space");
  2 drive shafts (front, rear); **4 cams per shaft** (16 total), **4 treads per side** (8 total). Each tread rides on a
  front cam and a rear cam through nylon bearings pressed into the tread, so each tread stays horizontal and every point
  on it moves on a circle of radius r (a coupling-rod parallelogram). Cams are staggered **90 degrees** along the shaft
  ("Stagger consequent cams by 90"). Cam pinned to the shaft with a steel dowel (Pitter Patter style).
- **Cam eccentricity r about 0.75 in** (Fall 2023: "about 0.75 in"; Jan 2024: standoff clearance `cam_rad + standoff_rad = 0.76 in`;
  a Jan 18 note also mentions a 1.43 in cam *diameter* "for 1 cm bounce"). **CAD decides.**
- Maths from the Fall 2023 report (use as test oracles):
  - n treads -> phase phi = 2 pi / n; bounce `dh = r (1 - sin(phi/2))` -> for n = 4: **0.293 r** (about 5.6 mm at r = 0.75 in).
  - Torque to hold weight: `T = r cos(theta) m g / 4`; force: `F_max = T_stall G / r` where r is the cam eccentricity, **not** the tread height.
  - Mean speed with one tread supporting at a time: **0.90 r omega** (my derivation; |sin| averaged over the 90 degree support arc). Chassis height
    rises/falls 0.293 r four times per revolution and its vertical velocity flips sign at each tread handover (0.707 r omega each way).
- **Tread geometry**: 3/8 in UHMW 2D plates. Chassis base plate sits at the *minimum* tread height ("the chassis runs along the ground"
  at the handover). Treads are **not top/bottom symmetric**: the bottom is at the chassis minimum, the top is above the lifter, so the robot
  drives inverted. Two of four treads per side have a **rear protrusion** that sticks out past the chassis to stop rear tip-over, and "round bits"
  that touch the floor when it is tilted/inverted; the protrusion treads alternate (not adjacent; the doc debated inner/outer). BOM: 4 with, 4 without, 5.86 oz vs 4.02 oz each.
- **Cleats**: rubber strips peeled off; **track cleats screwed into the UHMW** on the tread bottoms and the round protrusions (BOM "Feet" x 32, i.e. 4 per tread).
  They "significantly improved drive performance". Lube inside the tread bushings smoothed out choppy motion (cam/bearing friction).
  Cams too big or too small both caused lock-up ("driving one axle and the other being driven by the force of the cam").
- **Motor + gearbox (Spring 2024, modelled)**: BadAss **2820-1820 kV** + BaneBots **P6S 16:1** (BOM). The 20:1 line is an old plan (quantity 0).
  Notes also say 2820-1820 + Repeat Magnum 19:1, replaced when the Magnum went out of stock. 5 mm pinion press-fit. The same-motor family in the Kinetic
  reports (BadAss 23xx) is not it: this is the large 28xx.
- **Belt**: 0.25 in wide, 0.2 in pitch (XL) 9 in belt, centre distance **2.792-2.795 in**. Walker-axle pulley **18T** (settled after trying 20, 19, 13).
  Motor-side pulley tooth count is not stated; the numbers 1.123 / 0.936 in imply **15T** -> **1.2:1 reduction (inferred)**, so total about **19.2:1 (inferred)**.
  Pulleys are 3D-printed from a parametric CAD ("OD of 1 in" limit under the gearbox). **Check the CAD for tooth counts.**
- **Electronics**: TATTU R-Line v4 **6S 22.2 V 1550 mAh 130C**, 236 g. Drive ESCs: revamp = AM32 80 A (above); Spring 2024 = Tiger F35A 35 A.
  Weapon ESC: **BotBitz 30 A v2 (brushed)**. Power switch FingerTech mini (melted: "Caleb doesn't like them"). BEC for the receiver.
- **Performance notes**: Sim-style estimate in the Fall 2023 report: 16.2 lbf push, 6.5 mph (with the older 2315-1110 kV). Feb 2024 note: about 54 lbf, about 6 mph.
  Observed: "very slow", "a decent amount of drift" on the first test; drivetrain and ESCs "got very hot, even when properly specced"; **gearboxes locked
  up and drew about stall current** on rapid transmitter inputs (mitigated by lowering ESC startup power; cause never found). My no-load check with the inferred gearing:
  1820 kV x 22.2 V = 40,400 rpm / 19.2 = 2,100 rpm shaft -> **about 8.4 mph** at r = 0.75 in (before load, ESC limit and traction).

## Weapon: 4-bar lifter

- Based on **Torquedo** (RunAmok 4-bar simulation spreadsheet). Names (RunAmok): **A** = distance between the crank (B) and rocker (D) pivots on the
  chassis, **B** = crank, **C** = coupler/top bar, **D** = rocker. To be a lifter (vertical tip motion) **D > B**; A and C must **not** start parallel (binding),
  but the whole linkage is **tilted so the top bar C lies parallel to the chassis top at rest** (invertible: it is flush-ish, "the upper point when inverted").
  Parallel height `h = B sin(Omega) = D sin(theta)`.
- **Parameter table (Jan 2024, may be stale vs the final CAD)**: chassis 8 x 8 x 3 in, later **10 in wide** (belts inside) and extended for the battery;
  lifter slot 3 in; A **5.5 in** (note: "change to 6 in"), B **2 in**, C **4 in**, D **3.5 in** (RunAmok safe range 4.5-8.5 for the crank), start crank angle **50 deg**,
  pivot 0.75 in up, 1.62 in from the back, driven weapon pivot height 1.2 in, "fire time no load 0.5 s" (Torquedo's, timed), lifter lift height 1 in.
  Two mirrored 1/4 in 6061 bar sets (port/starboard) joined by axles and 60 / 45 mm standoffs; bars 7.5 mm thick, 10 mm bushings, 8 mm D-shaft.
- **Actuation**: weapon motor sits in the lifter gap; **1:1 spur gears** (motor gear -> weapon shaft gear, 32P 44T class) onto a keyed 8 mm shaft that drives
  the **rear (crank) axle**. Face-mounted clamp shaft collar lets the shaft **slip when driven into the hard stops** (a deliberate torque limit; it also loosened often).
- **Motor**: ServoCity HD Premium Planetary gearmotor, brushed, rated 12 V, run at 22.2 V: **16 RPM** in Spring 2024 (378 g, 0.833 lb),
  **32 RPM** in the revamp. Report: draws **4.1 A at 55 lb-in** (the torque to lift an 18 lb robot per the RunAmok sheet), **72 W continuous, 98 W burst**, **stall 20 A at 12 V**,
  91 W needed at 22.2 V. It is deliberately slow and under-powered so the driver can stop at the hard stops. Needs a datasheet lookup for Kt / no-load current / stall torque of the 32 RPM version.
- **Hard stops**: M6 bolts front and rear (no limit switches: "electrically finicky, vulnerable at high currents"); shaft collars adjust range; "Narayan's arc" gauge reads -4 mm to +4 mm.
  Report: smaller bolts would give a bit more range; extension against a cam-lifter was budgeted +1.5 in.
- **Strategy**: control not damage ("Goal to control rather than destroy"): forks (6 x 1/4 in 6061, 0.95 lb, total, M8 threaded-rod joined) for vertical spinners/beaters,
  **steel wedges (2 x 1.5 mm G90, 15.5 oz each, bent 25 deg, side flanges bent) bolted to the forks** for horizontal spinners; wedge pins the opponent onto the lifter.
  Spring 2024 comp ran without wedges in match 1 (Pajé, beater) and with in match 2 (Amphisbaena). Over weight in the wedge config: removed the centre fork under both wedge plates.
  The Fall 2024 report says Nardo's forks "were completely ineffective" and only the wedge config was used afterwards.
- **Lifter stability** (Spring 2024 section 3.2.1): chassis pivots about its front-most corner when lifting; lifter weight x COG arm vs opponent weight x contact arm.
  Nardo's front corner (fork/wedge tip) is ahead of the contact point, so both torques stabilise.

## Chassis and weights

- Nut-strip chassis from 2D parts: 1/4 in HDPE top + base plate (SendCutSend has no 1/4 in UHMW), 3/8 in UHMW front/back/outer walls, **3/8 in aluminum inner "side walls"**
  (support the walkers; slotted for belt tensioning), **1/4 in 6061 weapon uprights** (port/starboard). Nut strips: 3D-printed PLA-CF "floor-to-ceiling" (6 nuts each) + small
  ones for the uprights; machined **aluminum** in the revamp.
- **BOM (Spring 2024) per-subsystem lb**: chassis 5.450, drivetrain 3.409, weapon 5.770 (includes wedges 1.94 and forks 0.725), electronics 2.962 = **17.591**.
  Weight sheet (older): chassis 4.60, weapon 2.03, drivetrain 4.07, electronics 2.87 = 13.56. Part weights are in the BOM rows (e.g. drive motor 146 g, gearbox 6.5 oz each,
  weapon motor 378 g, battery 236 g, treads 1.465 + 1.004 lb per set of 4).
- The weapon motor gear / shaft gear and the rear weapon axle are the heaviest weapon-side items (about 0.2 lb each).

## Competition record (context only, not modelled)

Apr 20 2024: match 1 vs Pajé (beater bar, 2WD): stuck 8 s in, broken nut strips, side walker detached. Match 2 vs Amphisbaena (multibot, double beater + undercutter): held an early hit,
pinned the main bot on the wedge, then rear nut strips shattered and the battery fell out. Lessons: nut strips, drive speed ("drive speed is incredibly important for control"),
weapon too slow to be useful without pinning first.

## What the CAD said (Final Assembly STEP, fork config; imported Dec 3 2026)

The model is `nardo_fork` (`tools/robot_import/build_nardo.py`). CAD wins over the report numbers above where they differ:

- **Cam eccentricity is 6.22 mm** (from the bearing offsets), not the report's 0.75 in. Mean speed 0.9 e w: with the inferred 19.2:1 gearing and
  22.2 V that is about **2.75 mph at 100% throttle**, not 6.5-8.4 mph. The report's speeds look like they used the 0.75 in figure. Worth asking the
  team what Nardo really did on the floor.
- 8 treads (4 per side, 90 degree phases), 4 cams per shaft. Shafts at 128.7 mm (rear) and 27.1 mm (front) from the datum, height 16 mm.
  Four feet per tread (66 x 10 x 2 mm plates; 2 on the bottom, 2 on the top). The CAD export had no feet on the protrusion treads, so they are
  copied from the others (BOM lists 32 feet).
- The CAD is missing the aluminium side walls (rebuilt as 9.5 mm slabs) and shows the battery outside the robot (moved into the rear under the top plate).
- Fork config only; the 1.94 lb of wedges is not in this model. Weight modelled 15.67 lb (BOM 17.591 less the wedges = 15.65). COM is ~5 mm left of centre. The CAD has the driven pulley + collar on the port rear shaft only; the build script mirrors it to starboard.
- Lifter: crank 53.2 mm, coupler 101.6 mm, rocker 89.0 mm, base 139.3 mm. Stowed at crank 70 degrees (**inferred** from "coupler parallel to the top plate"); raised at 150 degrees (80 degrees of
  travel, about 4.4 in of hook rise), where the front bar stands vertical (Aaron, from the real robot; the report's "1 in lift" was only the early design).

## Decisions and guesses in the model

- **Spike material unknown.** Aluminum assumed (2.70 g/cc): the BOM weights only add up with aluminum; steel adds about 0.46 lb. Friction uses the cleat model
  (peak 1.25, sliding 0.98) like the other cleated robots; an estimate.
- Drive: BadAss 2820-1820 kV, Rm 0.016 ohm (modelled R 0.04 with battery and wiring), 100 A motor limit, AM32 80 A ESC, 22.2 V, 19.2:1 total
  (16:1 P6S x 18T/15T belt, **inferred**), efficiency 0.85.
- Lifter motor: ServoCity 32 RPM planetary (264:1, rated 12 V, 20 A stall at 12 V, about 21 N m stall) run at 22.2 V through the 30T to 40T gear.
  Modelled as a position servo like Mommy Issues' arm (the lifter slider is the target position: 0 stowed, 1 raised). Servo armature and ESC current limit are **guesses**.
- **The inverted robot cannot drive or self-right**: it rests on the lifter arms, which stick above the top feet. Nothing in the reports says otherwise.
- The chassis hops at tread handover (about 137 Hz in the model); the real robot has a 0.29 e bob of about 1.8 mm, which is what the model gives.

## Still open

1. Real top speed and push force of Nardo (CAD says 2.75 mph; report says 6-8). Gear ratio and belt tooth counts are inferred.
2. Spike material; floor friction for track spikes on painted plywood.
3. The lifter servo/ESC limits (the top stop is Aaron's description; the stowed stop is inferred).
4. Other configs: wedge (+1.94 lb), hammer. Each becomes its own id (`nardo_wedge`, ...).
5. No PN profile is trained for Nardo; the Bink gains are per-pixel for a 3 lb cage and are far too aggressive for a walker at 3-4 ft/s.
