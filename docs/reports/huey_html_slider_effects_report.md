# Huey Guidance Sim — Slider Effects Report

2026-12-01 · Aaron (written with Claude). Markdown copy of the Claude Doc
<https://claude.ai/artifact/T3v4jeuyBWhLtGfCz6ecZB>. This report is about the **HTML kinematic sandbox**
(`html_sandbox/huey_guidance_sim.html`), from before the MuJoCo sim existed; its robot numbers are guesses
for the old Huey, not Bink. The doc's charts are reproduced as tables.

## Bottom line

In the sim, tuned PN + pointing scores 2.8× higher than Huey's current logic overall: 1.13 vs 0.40, on a scale where intercept mode = 1.0. It wins against every opponent type. Most of that gain comes from three sliders, not from PN itself. PN adds a narrower benefit: catching targets that circle or sidestep.

- **Three sliders matter most:**
  - Latency compensation, matched to the true pipeline delay of about 80–100 ms.
  - The pointing PID, which has a sharp optimum at kp ≈ 0.010 and kd ≈ 0.00055.
  - A speed gain high enough that Huey never slows on approach (≥ 0.007).
- **PN works best as a light add-on to pointing:** N ≈ 1.5–2, simple form (ω = N·λ̇), and active only when Huey is within 60° of facing the target. N ≥ 4 hurts, mostly against opponents that charge at Huey.
- **Pointing with delay compensation alone (N = 0) scores 0.99,** almost as high, but drops from 30 to 9 hits/min against a circling target.
- **Your current logic mostly loses to tail-chasing:** 2 hits/min against a circling target and 5 against a sidestepping evader, with 60–80% of rounds timing out without a hit.

## How this was measured

Every number below comes from the sim (`huey_guidance_sim.html`), run headless at roughly 400× real time. It uses a fixed random seed per run, so every config faced identical spawns, noise and opponent decisions.

- **Score:** push per minute, where push = Huey's approach speed minus the opponent's approach speed at each hit, counting only when that is positive. That is the net momentum Huey drives into the opponent. Each opponent's push/min is divided by intercept mode's, then averaged, with the three weapon-facing opponents weighted 2×. 1.0 = intercept mode.
- **Hit:** contact within ±30° of Huey's front while closing faster than 1.5 ft/s. A round resets after each hit, and a round with no hit after 6 s counts as a timeout.
- **Opponents:**
  - Stationary.
  - Turret: faces Huey and holds still.
  - Advance: faces Huey and drives at it at 60% power.
  - Juke: faces Huey, and 60% of the time dodges for about 0.25 s when Huey closes inside 2.2 ft at over 3 ft/s.
  - Random jinks.
  - Sidestep evader, with a 250 ms reaction delay.
  - Orbit around the arena center.
- **Assumed hardware** (guesses): Huey 9 ft/s and 720°/s; opponent 7.5 ft/s and 600°/s. Camera at 60 fps with 80 ms latency, 1 px position noise, 1.5° orientation noise and 2% missed detections.
- **Search:** 400 random PN configs plus 288 local refinements, each run 3 seeds × 60 s against every opponent. The top 10 were re-run on 6 fresh seeds × 90 s, and the final rounded config on 8 more × 90 s. The slider sweeps hold every other slider at the tuned value and use 4 seeds × 60 s per point, so treat differences under about 0.05 as noise.

## Results by opponent

Headless sim runs · seeds 501–508 · 90 s per opponent per controller · intercept with speed kp 0.01.

| Opponent | Current logic hits/min | Intercept hits/min | Tuned PN hits/min | Current push (ft/s) | Intercept push | Tuned PN push |
| --- | --- | --- | --- | --- | --- | --- |
| Stationary | 40.0 | 45.2 | 46.3 | 6.0 | 8.1 | 8.0 |
| Turret | 39.9 | 45.4 | 46.2 | 5.9 | 8.1 | 8.0 |
| Advance | 36.4 | 49.4 | 52.9 | 1.5 | 4.0 | 4.1 |
| Juke | 39.2 | 47.2 | 49.0 | 4.1 | 6.4 | 6.4 |
| Random jinks | 14.7 | 33.7 | 34.4 | 4.1 | 5.9 | 5.7 |
| Sidestep evader | 4.6 | 25.8 | 33.6 | 5.6 | 8.2 | 7.5 |
| Orbit | 2.0 | 14.8 | 32.0 | 3.8 | 7.2 | 8.2 |

Against stationary and weapon-facing opponents, tuned PN hits 15–25% more often than current logic and about 2 ft/s harder. Against the evader and orbit, current logic barely lands at all. Push against an advancing opponent stays low for every controller, because that opponent is driving into Huey.

## What each PN slider does

Pointing kp, the velocity fit window, latency compensation and speed kp each swing the score by about 0.4–0.7. Most other PN sliders move it by less than 0.1 anywhere in their range. Rows are sorted by how much the score moved across the slider's sweep (headless sweeps · 4 seeds × 60 s per point · 6–7 points per slider).

| Slider | Score range in sweep | Raising it | Lowering it | Tuned default |
| --- | --- | --- | --- | --- |
| Pointing kp | 0.33 – 1.02 | Overshoots and weaves. At 0.03, push against an advancing opponent drops from 4.2 to 2.1 ft/s | Turns in too slowly. At 0.003, 63% of rounds against an advancing opponent time out | 0.010 (sharp peak: 0.0075 scores 0.88, 0.014 scores 0.90) |
| Velocity fit window (ms) | 0.46 – 1.02 | Velocity estimates lag, so Huey turns late on movers. At 255 ms, evader hits drop from 30 to 10/min | Noise gets amplified. At 30 ms, evader and orbit hits fall to 5 and 2/min | 80 |
| Latency compensation (ms) | 0.46 – 1.00 | Past the true delay, Huey over-predicts. At 200 ms, push against an advancing opponent drops to 1.1 ft/s | Huey aims where things were. At 0, push against a stationary target drops from 7.8 to 4.4 ft/s | 100 (true delay is 80) |
| Speed kp | 0.57 – 1.01 | No change above 0.007, because Huey is already at full speed | Huey slows on approach. At 0.003, push against a stationary target drops from 7.9 to 5.7 ft/s, and about 55% of evader and orbit rounds time out | 0.0075 |
| N | 0.68 – 1.03 | Over-leads. At N = 5, hits against an advancing opponent drop from 52 to 17/min | At N = 0 (pure pointing), orbit hits drop from 16 to 9/min | 1.5 |
| Pointing kd | 0.72 – 0.99 | Above 0.001, turning feels sluggish and push drops | At 0, Huey overshoots its aim (score 0.93) | 0.00055 |
| PN only if \|err\| < (deg) | 0.88 – 1.04 | PN runs while Huey is badly misaligned. Hurts above about 85°, mostly against an advancing opponent | 20–40° is nearly as good | 60 |
| Turn-priority mixing | 0.92 – 1.02 | More orbit hits (13 to 33/min) but slower impacts: stationary push drops from 7.9 to 7.2 ft/s | 0 is your current mixer, and best overall | 0 |
| Pointing weight (far) | 0.97 – 1.06 | Stronger aim at long range; orbit hits rise from 14 to 23/min | At 0, PN steers alone at range and misses an advancing opponent more | 0.67 |
| PN fades out inside (ft) | 0.99 – 1.06 | PN switches off earlier | 0 is best: at N ≈ 1.5 in simple form, PN doesn't need to fade out | 0 |
| PN full strength beyond (ft) | 1.01 – 1.07 | Above about 2.5 ft, orbit rounds time out more | 1.4–2 is best | 1.6 |
| Speed ∝ cos(err)^p | 0.97 – 1.03 | No effect above 0.5 | At 0, Huey drives at full speed while misaligned and misses an advancing opponent more | 2 |
| Max \|PN turn command\| | 1.00 – 1.04 | No effect above 0.55 | Below 0.4, slightly fewer jink hits | 0.85 |

The other sliders made no measurable difference with the tuned settings. Ramp ranges (full pointing inside / far weight beyond) moved the score less than 0.05. The N·Vc·λ̇/v toggle was within noise either way, and the v floor only matters when that toggle is on.

## Camera and sensing

Pipeline latency is the biggest single factor in the whole sim: the tuned PN controller goes from 1.02 to 0.09 as latency rises from 80 to 200 ms. You can't tune these values in software, but they show which hardware and pipeline work pays off. Each was swept with the tuned PN settings held fixed, including 100 ms of latency compensation.

| Factor | Score at each setting | What it means |
| --- | --- | --- |
| Pipeline latency (ms) | 0: 0.78 · 40: 1.01 · 80: 1.02 · 120: 0.67 · 160: 0.29 · 200: 0.09 | Past about 100 ms, performance collapses. At 0 ms the score also drops, because the 100 ms compensation now over-predicts. Measure the real delay and set compensation to match it. |
| Position noise σ (px) | 0: 1.04 · 2: 0.94 · 4: 0.80 · 6: 0.67 · 8: 0.56 | Each pixel of noise costs about 6%. Evader and orbit targets suffer most: evader hits drop from 30 to 3/min at 8 px. |
| Camera fps | 15: 0.71 · 30: 0.86 · 45: 1.00 · 60: 1.02 · 90: 1.01 · 120: 0.99 | 45 fps or more is enough. Going above 60 fps gains nothing unless it also cuts latency. |

## Your current logic's sliders

Retuning the current ram_ram gains tops out at about 0.65, and the result is fragile. The turn loop runs with 80 ms of uncompensated delay, so small gain changes flip it between working and failing.

| Slider | Score at each setting | Takeaway |
| --- | --- | --- |
| turn_pid kp | 0.003: 0.04 · 0.005: 0.64 · 0.008 (current): 0.40 · 0.012: 0.30 · 0.02: 0.08 | A narrow peak. Higher kp oscillates against the delay; lower kp barely turns. |
| turn_pid kd | 0: 0.24 · 0.0005 (current): 0.40 · 0.001: 0.68 · 0.002: 0.39 | Doubling kd damps the oscillation and is the best single change. |
| speed_pid kp | 0.003 (current): 0.40 · 0.007 or more: 0.53 | Stops Huey from slowing on approach. Flat above 0.007. |

The gains also interact badly. kp 0.006 with kd 0.001 and speed kp 0.01 scored 0.65, but kp 0.005 with the same kd and speed kp collapsed to 0.10, with 62–75% of rounds timing out. Even at the best setting, the evader and orbit opponents still time out 67–87% of rounds, because pure pointing ends in a tail chase.

If you keep the current controller, the cheapest real upgrade is latency compensation plus a higher speed kp. Before computing the error angle, predict both robots forward by the measured pipeline delay, using velocities fit over about 80 ms. That is what the PN controller does with N = 0, and it scored 0.99.

## Caveats and what to check on Huey

The tuned values fit this sim's guessed drivetrain and camera. The real robot will shift the optimum, especially for pointing kp and latency compensation.

- **Measure pipeline latency first.** Latency compensation should match it, and the score is very sensitive to both. Timestamp a frame at capture and again at motor command, or film an LED toggle with the overhead camera.
- **Plug in real drivetrain numbers:** top speed, spin rate and response time. Pointing kp scales with how fast Huey actually turns per unit of command.
- **The opponents are scripts.** The weapon-facing opponents are weighted 2× because you said most opponents prioritize keeping their weapon on Huey. A human who juke-dodges well will beat every controller here more often.
- **The sim models only net push at contact.** Weapon damage, wedges and traction are not modeled, so "push" is a proxy for who wins the collision.
- **Re-tune after hardware changes** using the sliders. The sweeps above show which sliders deserve attention: pointing kp/kd, latency compensation, velocity window and speed kp.
