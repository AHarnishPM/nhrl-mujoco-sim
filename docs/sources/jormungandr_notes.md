# Jörmungandr (Sportsman subteam, 12 lb vertical spinner): facts and guesses behind the model

Imported Dec 3 2026 from the STEP Aaron exported from Fusion ("Jason's Jormungandr assembly") plus documents on the CRC shared
drive (read-only): the Fall 2025 Sportsman report, the Jörmungandr BOM, the "speccer" spreadsheet (motor/ESC/gearing numbers and
measured weapon speeds), the Spring 2026 notes, and the robot-info page. The documents are not copied here. Values marked
**(guess)** are not documented; **(inferred)** are my reading of the CAD or notes. CAD wins over the reports where they differ.

## What is documented

- Weighed in at **11.86 lb** in the fork config at competition (BOM 11.76 lb; wedge config 11.89 lb). Modelled at 11.86 lb.
- **Drive**: same as Apollo and Benny. Per side BadAss 2320-1090 kV + Repeat Ultra Mk2 **14:1**, AM32 35 A ESC, 6S 2800 mAh GNB
  battery (modelled at 24 V). Rear wheels are driven; the front wheels are belted to them (21T driven, 13T coupled, so
  `belt_ratio` 1.615). Rear tread is cleated urethane. Speccer says 14.9 mph no-load at 22.2 V; the robot-info page says 15 mph.
  The sim gives 15.9 mph at 24 V.
- **Weapon**: one-tooth blade (rust/brown in the photo), BadAss 3520-880 kV, V-Good 120 A ESC, flat belt. Belt ratio **1.405** from the
  CAD matches the speccer's "1.4 PR". Measured speeds (stick % to rpm): 40 → 7,500, 50 → 8,700, 60 → 10,200, 70 → 12,000,
  75 → 13,200, 80 → 13,700, 100 → 14,480. The team caps the weapon at **75%** (`competition` 0.75). The model's `throttle_map` reproduces the
  table (sim: 8,699 / 10,190 / 13,690 / 14,470 rpm at 50 / 60 / 80 / 100%) and drag is 3.7% so the 100% plateau is 14,480 rpm.
- Weapon COM is put exactly on the axle (project rule). Blade + pulley + screws + bearings are the weapon body; weapon mass 1.53 kg,
  tip radius 82.5 mm.

## What the CAD showed and what I removed

The STEP had leftovers from other configs and export mistakes. Removed (Aaron told me about the first three; the rest follow from them):

1. **Hammersaw config plates** (Ti top and bottom): the second of the two overlapping top plates.
2. **Casting mold** left in each rear wheel (grey, over 100 mm): "left in by accident".
3. **Two extra long uprights** (`S-J-C-001`) that are not under "Main Chassis", including the one behind the robot.
4. **Duplicate chassis bucket** (the copy under "Main Chassis / Rear TPU Wedge").

`check_duplicates()` in the build script asserts no near-identical large solids remain. Colour overrides follow the photo: black top plate
and left wall, green guards and plate, rust blade and forks.

The **wedge config is not in the STEP**: only the fork config is modelled. A wedge config would be its own id (`jormungandr_wedge`).

## Decisions and guesses in the model

1. **Front wheel radius 22.6 mm (guess, flagged to Aaron).** The CAD front wheel is 19.0 mm radius, but two independent checks point to
   about 22.6 mm: the weapon clearance comes out at 5.8 mm (report says 5.9 to 6.9 mm) and the front belt's surface speed is then 0.991 of
   the rear urethane's (the belt ratio is chosen to match them). The front urethane is scaled radially to 22.6 mm.
2. **Battery and electronics position (guess; Aaron looked at it in the panel and said it looks good).** The CAD shows no battery or ESCs. I put a 386 g battery (42 × 115 × 38 mm) at CAD
   (-30, 100, 26) and a 153 g lump of ESCs, switch, receiver and wires behind it. The result is **84% of the weight on the front wheels**,
   16% on the driven rear wheels, largely because the weapon sits about 38 mm ahead of the front axle. The COM is inside the wheelbase.
   Where the battery really sits moves this a lot, and it sets how much the rear wheels can pull.
3. **Masses**: BOM weights where listed, volume × density elsewhere, then non-weapon masses scaled by 0.9883 so the total is 11.86 lb.
4. **Tire μ 1.0 (guess)**, same as Apollo and Benny. Cleat model parameters are the project's shared estimates.
5. **Drive R 0.076 Ω** includes battery and wiring, like Apollo's.
6. Wedge hulls are lifted 1.5 mm off the floor (`WEDGE_CLEAR`), as for Beater, so flush plates do not carry the nose.

## Still open

1. Front wheel diameter (about 45 mm?). Aaron said the wheels look about the right size; the front size was not confirmed separately.
2. Real top speed (the 15 mph figure is a calculation, as for Apollo and Benny).
3. Tire μ on the NHRL floor.
4. Wedge config (and any other config) needs its own STEP.
5. No PN profile is trained and the robot is not in `bench.SCENARIO_SETS["12lb"]` (kept so tuning numbers stay comparable).
   It runs in the bench as our robot and as an opponent (about 10 to 11 pts/min against the stock scenarios).
