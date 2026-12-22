# How real 3 lb NHRL bots drive (Dec 22 2026)

Purpose: make the scripted opponents behave like real ones. Source: BrettZone "Overhead High" video of 18 fights
(26 bots, the first 60 s of each, 17 minutes in total) from the Nov 2026 Pro Tour and the Dec 2026 World Championships.

## Method
- The floor was warped to a top-down square. Homographies were fitted to the visible walls and the four DAZN logos
  (4-fold symmetric), then corrected per fight, because the cameras moved during the events.
- NanoSegAaron at 30 fps found the robots; a tracker (motion + colour) kept the two identities. Robots were
  located in 77-100% of frames (median about 94%). Fixed floor logos that the model takes for robots are filtered out.
- The first 0.5 s after each contact is left out, so thrown robots don't count as driving.
- Real tracks and sim tracks go through the same code (`tools/driving_study/metrics.py`).

## What real drivers do
- **Opening:** they wait about 1.4 s (10th-90th percentile 0.6-3.3 s) before moving.
- **Contact is constant:** about 18 contacts a minute, typically 2.4 s apart.
- **Speed:** median 1.7 ft/s, 90th percentile 5.8 ft/s. They are nearly still 36% of the time, mostly in 0.3 s pauses.
- **They don't drive straight at each other:** 33% of movement is toward the opponent, 43% sideways, 24% away.
- **Attacks are short:** the final run-in starts from about 3.4 ft and lasts 0.3 s.
- **Walls:** 38% of the time is spent within 1 ft of a wall.

| Style | Bots grouped here | Median / p90 speed (ft/s) | Still | Contacts/min |
|---|---|---|---|---|
| Rusher | Fragment X, Chainsaw Kitty, Happy BirthSLAY! | 2.6 / 8.3 | 24% | 23 |
| Pusher | The Wall PT2, usawgi, Clyde | 2.1 / 5.3 | 31% | 17 |
| Patient | UNGA BUNGA, Who's Earl?, Jackalope, Sting Operation, John Undercutter | 1.1 / 4.5 | 48% | 14 |

The grouping is a judgement from the numbers and from watching; the other bots fall in between.

## The new drivers against the footage
`rusher`, `pusher`, `counter` ("patient") and `nhrl` (one of the three, picked each round). Bink vs Bink, 4 seeds x 20 s
per style, on seeds not used while adjusting them:

| | Real rusher | Sim | Real pusher | Sim | Real patient | Sim |
|---|---|---|---|---|---|---|
| Median speed (ft/s) | 2.6 | 1.7 | 2.1 | 1.7 | 1.1 | 1.1 |
| p90 speed (ft/s) | 8.3 | 5.1 | 5.3 | 5.1 | 4.5 | 4.4 |
| Still | 24% | 35% | 31% | 32% | 48% | 49% |
| Moving toward / sideways / away | 33/46/21 | 30/38/32 | 45/42/14 | 43/30/27 | 35/44/21 | 34/38/28 |
| Within 1 ft of a wall | 41% | 34% | 31% | 37% | 33% | 35% |
| Contacts/min | 23 | 20 | 17 | 21 | 14 | 18 |

For comparison, the older scripts moved toward the other robot 1-26% of the time, and only `advance` and `jink`
ever made a real run-in.

## Limits
- The rusher is slower than the real ones. Bink tops out near 9.5 ft/s and the weapon gyro limits its turning.
- Position only: no reliable front/back heading, so reversing can't be told from driving forward.
- Reaction delay (0.18-0.3 s), stick speed and aim error are estimates, not measurements.
- Styles were adjusted on the same fights they are compared with; only the sim seeds are new.
- 3 lb only. The drivers run in the 12 lb cage, but 12 lb driving was not studied.

## Files
`tools/driving_study/`: `index_fights.py` (fight list + video links), `detect.py`, `track.py`, `metrics.py`, `sim_tracks.py`,
floor corners and reference frames, and `tracks.npz` (every track: 2 robots x frames x (x, y) in ft at 30 Hz, y down, NaN = unseen).

Fights: UNGA BUNGA v Pinevictus, UNGA BUNGA v Fragment X, Fragment X v Chainsaw Kitty, Pinevictus v The Wall PT2, Pipeline v Clyde,
John Undercutter v Crab Rangoon, Showtime! v Happy BirthSLAY!, Who's Earl? v Jackalope, Pinevictus v usawgi, TurboFIEND v Sting Operation,
Colossus v Who's Earl?, Anubis v Fragment X (Dec); Eviscerator v Sir Slicey, Zenith v Prince, Zenith v Red Herring, Prince v Carmine,
Pipeline v Floodgate, Above Average v Zenith (Nov).
