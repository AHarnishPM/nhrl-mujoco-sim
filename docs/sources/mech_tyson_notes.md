# Mech Tyson (CRC "Team 5", 3 lb vertical spinner): sources and guesses

Built by `tools/robot_import/build_mech_tyson.py` from `Mech Tyson Full CAD.step` (Fusion, mm; Dec 6 2026; the USDZ export
was not needed) and the Team 5 BOM (`boms/Mech_Tyson_Team5_BOM.pdf`, dated Dec 5 2026). Robot id `mech_tyson`.

## What the CAD shows

- A machined 6061 billet ("Billet Body") shaped like a U: 177.8 × 127 × 36.8 mm, 1.3 mm walls. The weapon sits in a
  76 × 88 mm notch at the front. A 2.3 mm hex-pocketed top plate covers it.
- A two-tooth steel bar, 19 mm thick, tip radius 38.0 mm, 36.3 cc. It sits on a live shaft between two 5 mm uprights; the
  shaft and the belt pulley are one body. The axle is 55 mm above the floor, so the lowest tooth passes 17 mm above the floor.
  The weapon centre is 12 mm right of the robot centre line.
- The weapon motor sits in the notch under the weapon. The weapon pulley (r 15.25 mm) lines up with the motor can
  (r 14.55 mm), so the belt runs straight on the bell, **1.047:1**. No belt is drawn.
- A full-width printed wedge (two side pieces plus a low centre bridge under the weapon), with a 45° front face.
  **Its bottom, like the billet's, is 5.0 mm above the floor**: the wheels (r 21.35 mm at the tread rib) stand 5 mm below the chassis.
- Four printed wheels with a belt pulley moulded into each one. A Repeat gearmotor drives each rear wheel. The fronts sit on
  stub axles. No belts are drawn, but the identical pulleys mean the fronts are belted 1:1 (4WD).
- Printed C-shaped wheel guards on both sides.

**Dropped:** `Top Plate:1 / Chassis:1_1`, an exact copy of the billet sitting 36.8 mm higher. Its axle holes are 37 mm
above the real axles and its floor overlaps the top plate, so it's a reference copy left visible in the top-plate component.

## BOM (only two lines filled in)

| Item | Mass | Used |
| --- | --- | --- |
| BadAss 2310-900 kv weapon motor | 58 g | yes. The CAD draws the 2315 model. Maker's data: Rm 0.165 Ω phase-phase, 16 A continuous, 4 mm shaft |
| Repeat "Max Brushless 2006 Mk2" beetleweight planetary gearmotor ×2 | 66 g each | yes |

## Guesses (all of them)

| Quantity | Value | Why |
| --- | --- | --- |
| Materials | steel bar (7.85); 6061 billet, top plate, uprights, shaft/pulley and braces; printed wedge, guards and wheels (1.2) | appearances; the "Billet Body" name |
| Battery | 4S 650 mAh, 80 g, in the rear bay between the gearmotors; modelled at 15.6 V | not in the BOM or CAD |
| ESCs, receiver, switch | 32 g, left side arm of the billet | not in the BOM or CAD |
| Wiring, screws, belts | 40 g, spread over the chassis | — |
| Total | **2.55 lb as designed** (not weighed; Aaron: keep it, don't scale to 3 lb) | sum of the above |
| Drive motor | 2100 kv, 27:1, R 0.22 Ω, AM32 8 A limit, eff 0.85 | copied from Bink's Repeat Drive Max (the Repeat page couldn't be read) |
| Tire μ | 0.8 | as Bink |
| Weapon ESC limit | 30 A | not in the BOM |
| Weapon R | 0.20 Ω (motor 0.165 + battery and wiring) | — |
| Weapon drag | 10% of no-load speed | as Bink; no measured rpm |

## What the sim gives (`tools/dev/characterize_robot.py mech_tyson`)

- 1.157 kg. Floor load: fl 35%, fr 42%, rl 11%, rr 12% (77% front).
- Weapon: 12,070 rpm at 100% (tip 107 mph), 0 → 90% in 0.56 s, L 0.14 N·m·s (Bink at 50%: 0.17). I_axial 1.08e-4 kg·m².
- Top speed 8.7 ft/s. Spin in place: 1,440°/s with the weapon off. A full-stick spin turn tips it at 60% weapon (56° of roll)
  and gyro-flips it at 82% and above. At 30% stick it turns ~430°/s at any weapon setting.

## Questions for the team

1. What does it weigh (or what is it built to)? Is the battery 4S, and what capacity?
2. Which Repeat gearbox ratio, and which ESCs (drive and weapon)?
3. Is the wedge meant to sit 5 mm off the floor? A floor-level plow (Bink's) gets under it in the sim.
4. What is the bar made of?
