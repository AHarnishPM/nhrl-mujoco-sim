# Source documents

The team documents the robot models were built from. Robot specs in `models/robots/*/robot.json`
cite these (motor/ESC choices, measured weapon speeds, battery tests, weights).

## Reports (CRC Kinetic subteam, semester reports)

| File | Robot(s) | Used for |
| --- | --- | --- |
| `reports/Kinetic_Fall_2023_Report.pdf` | Beater B. Barker | weapon/flywheel design, 42.8% gyro cancellation (Table 5), drive gearing and 10.8 mph (Table 9), weapon MOI |
| `reports/Kinetic_Spring_2024_Report.pdf` | Beater B. Barker | configs, battery tests (drag fits), 1.8 in pulley / 17,856 rpm, competition notes |
| `reports/Kinetic_Fall_2024_Report.pdf` | Benny R. Johm | original build |
| `reports/Kinetic_Spring_2025_Report.pdf` | Benny R. Johm | 13,200 rpm plateau, throttle test, battery use |
| `reports/Kinetic_Fall_2025_Report.pdf` | Apollo, Benny | Apollo design (weapon MOI, top speed note), Benny revamp |
| `reports/Kinetic_Spring_2026_Report.pdf` | Apollo, Benny | Apollo frequency test / throttle map, battery, Benny revamp |

## BOMs

| File | Robot | Notes |
| --- | --- | --- |
| `boms/PBK_BOM_Mk1.5.xlsx` | Bink (Peter Bar Kit) | the model is built from the newer kit STEP `000-PBK-Mk2.2.STEP` (Nov 2026; not in git) |
| `boms/Apollo_BOM_V2.xlsx` | Apollo | units mixed oz/g: use the "Weight in 1 Copy [lb]" column |
| `boms/Beater_B_Barker_BOM.xlsx` | Beater B. Barker | total 14.113 lb (counts both battery lines) |
| `boms/Mech_Tyson_Team5_BOM.pdf` | Mech Tyson | only the weapon motor and drive gearmotors filled in |

## Nardo (Sportsman subteam)

`nardo_notes.md` summarises the Sportsman Fall 2023 / Spring 2024 reports, the BOM and the 2025 revamp BOM (read from the CRC shared drive; the
documents themselves are not copied here), plus what the STEP showed and which numbers are guesses.

## Jörmungandr (Sportsman subteam)

`jormungandr_notes.md` summarises the Fall 2025 Sportsman report, the BOM and speccer (measured weapon rpm table), what the STEP showed (and which stray
bodies were removed), and which numbers are guesses.

## Mech Tyson (Team 5)

`mech_tyson_notes.md` lists what the STEP showed (and the stacked chassis copy that was dropped), the two BOM lines and every guess.

No BOM was provided for Benny. CAD files (STEP/STL/USDZ) are not stored here; they're large and
the import scripts in `tools/robot_import/` take their path as an argument.
