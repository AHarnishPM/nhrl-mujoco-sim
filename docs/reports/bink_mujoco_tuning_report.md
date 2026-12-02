# Bink MuJoCo Tuning Report

2026-12-02 · Aaron (written with Claude). Markdown copy of the Claude Doc
<https://claude.ai/artifact/H8UgJbTCUtLrSEZWNE7871>. The chart in the doc is reproduced as a table here.

## Bottom line

Retuning raised Bink's score in the MuJoCo sim from 16.4 to about 19 points per minute. Your current logic with new gains scored 19.0 ± 0.5, and PN with tuned gains scored 18.4 ± 0.5, which is a tie within noise. Both weapons were held at a constant 50%.

- **The better gains on your current logic are worth +16%** (kp 0.008 → 0.0103, kd 0.0005 → 0.002, speed kp 0.003 → 0.0111). It's the cheapest change to put on the real robot.
- **PN's lead term doesn't help Bink.** The tuner pushed the navigation gain N to about 0.1, which effectively turns PN into plain pointing plus delay compensation. With the weapon spinning, gyro caps turning at about 200°/s, so Bink can't follow a lead angle anyway.
- **The two controllers win different matchups.** Your retuned logic is better against wedge Binks. Tuned PN is better against targets that move across Bink's path (circling box, jinking no-plow Bink) and against the no-plow turret.
- **Wedge-on-wedge is still the most common contact,** about half of all scoring events against wedge Binks. Clean weapon-on-body hits mostly happen against opponents without a matching wedge.

## Scoring method

Every contact between the robots is labelled by which part of each robot touched, and the label sets the points. Points reward getting our weapon onto something that matters, and penalize the reverse.

Each Bink's collision shapes are split into three parts taken from the CAD:

- **weapon:** the two AR500 disks
- **wedge:** the plow plus the front armor
- **body:** everything else, including the side armor, rails, butt and belly plate

A contact counts as a new event when that pair of parts hasn't touched for 50 ms. So a single collision scores once, but a separation followed by another collision scores again.

| Contact (ours → theirs) | Points | Why |
| --- | --- | --- |
| Our weapon → their body | +1 | The goal: a hit on a weak spot |
| Our weapon → their weapon or wedge | +0.5 | A clash. Some damage and control, but into their strongest part |
| Wedge on wedge | +0.25 | Neutral-to-good: we're nose-to-nose and not losing |
| Our wedge → their body | +0.25 | Control: we've got the plow on them, which usually sets up a hit |
| Their weapon → our wedge | −0.5 | Mirror of a clash, taken on our front |
| Their weapon → our body | −1 | Mirror of our best outcome |
| Body → body, their wedge → our body | 0 | Incidental contact |

The sliders under Scoring hold these weights.

**Rounds:** a round ends at the first ±1 event, after 2 scoring events, or after 6 s with no result. This keeps the score about the opening exchange from a starting state rather than whole matches, as you asked. The tuning metric is points per minute, averaged over the opponent scenarios. So it rewards both scoring well and scoring quickly.

**Why weight it this way:** before tuning, a contact survey (both weapons at 50%, about 140 rounds) found wedge-on-wedge was the first contact in 65–78% of rounds. Our weapon reached their body first in only 5–9%. Counting only clean weapon hits would have made the search blind in most rounds. Counting every front contact as a full hit would have rewarded stalemates. The partial credits sit between those two extremes.

## Process

Both controllers were tuned by random search plus local refinement on the full MuJoCo physics, then validated on random seeds the search never saw.

1. **Physics.** Both Binks use the CAD-derived model: Drive Max on belts with 37/43 mm LEGO tires, AM32 8 A limit, 5S at 19.5 V, painted plywood with μ = 0.8. Both weapons were fixed at 50% (≈14,100 rpm), and the gyro comes from the spinning weapon body. To make tuning affordable, the physics step went from 0.1 to 0.2 ms when the robots are apart and from 0.05 to 0.1 ms near contact. I checked that turn rates and heading drift stayed within run-to-run noise. At 0.25 ms the gyro starts to go numerically unstable, so 0.2 ms is the ceiling.
2. **Camera and control.** Same pipeline model as before: 120 fps, 80 ms latency, 1 px and 1.5° noise, 2% dropout. Ours runs the Python port of `ram_ram` or the PN mode.
3. **Opponent mix.** 10 scenarios, equal weight:
   - wedge Bink: turret, advance, juke, evade
   - Bink without plow: turret, juke, jink
   - box pusher (no wedge, no weapon): still, evade, circle
4. **Search.** For each candidate configuration, every scenario ran 2 seeds × 25 s.
   - PN: 60 configurations over 10 parameters. The first 30 were random; the rest were refinements around the best four.
   - Current logic: 24 configurations over its 3 gains.
5. **Validation.** Each search's top 3 were re-run on 3 unseen seeds. The final comparison in the next section ran all four configurations on 3 more unseen seeds × 30 s per scenario, about 30 rounds each, and reports mean ± standard error.

I also fixed one bug mid-run: the box pusher had kept Bink's hidden weapon spinning, so gyro was slowing its turns. Tuning was restarted after the fix.

## Results by opponent

Points per minute · MuJoCo sim · 3 unseen seeds × 30 s per scenario per config · weapons at 50%.
Overall: current logic tuned 19.0, PN tuned 18.4, current gains 16.4, PN old defaults 8.6.

| Opponent | Behaviour | Current gains | PN old defaults | Current logic, tuned | PN tuned |
| --- | --- | --- | --- | --- | --- |
| Wedge Bink | turret | 11.2 | 6.7 | **16.5** | 10.3 |
| Wedge Bink | advance | 15.5 | 2.2 | **18.6** | 12.8 |
| Wedge Bink | juke | 12.3 | 12.3 | **24.0** | 19.0 |
| Wedge Bink | evade | 12.2 | 8.8 | **16.8** | 12.5 |
| No-plow Bink | turret | 3.5 | 0.7 | 3.5 | **6.5** |
| No-plow Bink | juke | 12.3 | 3.0 | **16.8** | 14.6 |
| No-plow Bink | jink | 19.2 | 4.3 | 19.6 | **23.8** |
| Box pusher | still | 45.4 | 25.3 | 43.0 | **45.8** |
| Box pusher | evade | **28.0** | 15.8 | 24.1 | 22.0 |
| Box pusher | circle | 4.7 | 6.5 | 6.8 | **16.5** |

Against the four wedge Binks, your retuned logic is ahead by 4–6 points/min. Tuned PN leads against the no-plow turret and jinker, and roughly doubles the score against the circling box. The old PN defaults, tuned for the HTML sandbox, were worst almost everywhere.

## How each controller scored against each opponent

The opponent's front shape decides what kind of contact we get, more than which controller we run.

**Wedge Binks (turret, advance, juke, evade):** mostly nose-to-nose. In the validation runs, wedge-on-wedge made up about half of all scoring events. Clean weapon-on-body hits almost only happened against the evader, which turns away and exposes its side (8–9 per 3 runs). Most of the gap between the two tuned controllers comes from clashes.

- Your retuned logic got its weapon onto their wedge more often: 25–33 times per 3 runs, against 11–27 for PN.
- It also let their weapon reach our plow less often against the turret (11 vs 21). Against the advancer they're about even (19 vs 21).

That's why it leads against all four wedge opponents (16.5–24.0 vs 10.3–19.0 points/min).

**Bink without plow:** the hardest matchup is the turret, at 3.5 points/min for your logic and 6.5 for PN. Its weapon sticks 25 mm past its frame, and it keeps that weapon pointed at us. Our plow reaches its body (+0.25), but its weapon lands on our plow almost as often (−0.5).

- Against your retuned logic: our wedge on its body 35 times, its weapon on our wedge 32 times.
- Once it moves (juke, jink), our weapon starts landing on its body: 18–26 clean hits per 3 runs. Tuned PN does best against the jinker, at 23.8 points/min.

**Box pusher:** no wedge and no weapon, so every contact is positive. Against a standing box, every tuned setup scores about 43–46 points/min, roughly half clean weapon hits. The circling box is where the controllers split:

- PN tuned: 16.5 points/min.
- Everything else: 5–7 points/min, with your logic timing out in about 64% of rounds.

The circling box keeps changing bearing. My guess is that PN's estimate of the target's motion (which drives its delay compensation) copes with that better than pure pointing, but I haven't isolated it.

## Tuned values

Both tuned sets ship as presets: `presets/bink_legacy_tuned.json` and `presets/bink_pn_tuned.json`. The PN set is also the built-in default.

| Parameter | Before | Tuned |
| --- | --- | --- |
| **Current logic** turn_pid kp (per deg) | 0.008 | 0.0103 |
| turn_pid kd | 0.0005 | 0.0020 |
| speed_pid kp (per px) | 0.003 | 0.0111 |
| **PN** pointing kp (per deg) | 0.0095 | 0.0155 |
| pointing kd | 0.0010 | 0.0007 |
| speed kp (per px) | 0.007 | 0.014 |
| N (navigation gain) | 2.4 | 0.1 (PN effectively off) |
| pointing weight (far) | 0.38 | 0.33 |
| PN only if \|err\| < (deg) | 65 | 118 |
| velocity fit window (ms) | 60 | 110 |
| latency compensation (ms) | 20 | 70 |
| speed ∝ cos(err)^p | 0.5 | 1.1 |
| turn-priority mixing | 0.8 | 0.3 |

The common thread is a higher speed gain: both controllers now stay near full speed until contact instead of slowing on approach. The current logic also wants about 4× more derivative gain, probably to damp overshoot from the slow, gyro-limited turning.

Tuned PN still uses its velocity estimate, through the 70 ms delay compensation, but barely uses the lead term.

## Caveats and next steps

These gains fit the sim's guessed physics at a constant 50% weapon. Check them on the real Bink before trusting the exact numbers.

- **Measured inputs matter most:** pipeline latency, tire friction on the NHRL floor, and the gyro turn rate with the weapon up. Each one moves the optimal gains.
- **Weapon speed was held at 50%.** Your real strategy (lower to navigate, raise before an attack) changes the gyro limit during the approach. The tuning should be redone once that's modelled.
- **Scoring is a judgement call.** The +0.5 / +0.25 partial credits shape the result: raising the wedge-on-wedge value favors your logic, raising clean hits favors whichever controller does better against unwedged targets. The weights are sliders, so a re-tune with different values is one command.
- **The scripted opponents are simple.** None of them actively fights for the wedge angle the way a human driver does.
- **Next steps I'd suggest:**
  1. Try `bink_legacy_tuned` on the real robot, since it's a three-number change to code you already run.
  2. Model the weapon-speed switching.
  3. Consider a hybrid: your logic against wedge opponents, the PN set against crossing targets.
