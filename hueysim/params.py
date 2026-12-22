"""Every tunable value in the sim, in one place.

Each entry drives a slider / checkbox / dropdown in the browser UI and a key in
saved config JSON files. `apply` says when a change takes effect:
  live  - immediately
  reset - on the next round reset (the physics model is rebuilt)
"""

from __future__ import annotations

import copy

from .model import ROBOTS, slot_defaults

ROBOT_OPTIONS = [[rid, f"{r['name']} [{r['class']}]"] for rid, r in ROBOTS.items()]

_SLOT_SLIDERS = [  # suffix, label, min, max, step
    ("Mass", "Mass incl. battery (lb)", 0.5, 16, 0.05), ("BattV", "Battery voltage under load (V)", 6, 30, 0.1),
    ("DriveKv", "Drive motor kv", 300, 5000, 50), ("DriveGear", "Drive gear reduction", 1, 80, 0.5),
    ("DriveR", "Drive motor resistance (Ω)", 0.01, 1.5, 0.01), ("DriveEff", "Drivetrain efficiency", 0.4, 1.0, 0.01),
    ("DriveIlim", "Drive ESC current limit per side (A)", 1, 80, 0.5), ("TireMu", "Tire-floor friction μ", 0.2, 1.8, 0.05),
    ("WpnKv", "Weapon motor kv", 200, 4000, 50), ("WpnR", "Weapon motor resistance (Ω)", 0.005, 0.5, 0.005),
    ("WpnIlim", "Weapon ESC current limit (A)", 5, 200, 1), ("WpnRatio", "Weapon reduction (motor:weapon)", 0.3, 6, 0.01),
    ("WpnDrag", "Weapon drag (% of no-load speed lost)", 0, 40, 1),
    ("FlyKv", "Flywheel motor kv (flywheel robots)", 200, 4000, 10), ("FlyR", "Flywheel motor resistance (Ω)", 0.005, 0.5, 0.001),
    ("FlyIlim", "Flywheel ESC current limit (A)", 5, 200, 1), ("FlyRatio", "Flywheel reduction (motor:flywheel)", 0.3, 6, 0.001),
    ("FlyDrag", "Flywheel drag (% of no-load speed lost)", 0, 60, 0.5),
]


def _slot_section(slot, title):
    d = slot_defaults("bink", slot)
    out = [{"sec": title}]
    for suf, label, lo, hi, step in _SLOT_SLIDERS:
        apply = {"apply": "reset"} if suf == "Mass" else {}
        out.append({"key": f"{slot}{suf}", "type": "float", "label": label, "min": lo, "max": hi, "step": step,
                    "default": d[f"{slot}{suf}"], **apply})
    return out


# Drivers: either robot can be driven by the team's AI, a person (keyboard / RC controller) or a script.
# Our robot's driver is `mode` ("manual" = a person), the opponent's is `opp` ("keyboard" = a person).
AI_DRIVERS = [["legacy", "AI: current (ram_ram port)"], ["pn", "AI: PN + pointing"], ["intercept", "AI: intercept (lead pursuit)"]]
SCRIPT_DRIVERS = [["still", "Script: stationary"], ["turret", "Script: turret (faces the other robot, holds still)"],
                  ["advance", "Script: faces the other robot + advances"], ["juke", "Script: faces it, jukes when it closes in"],
                  ["jink", "Script: random jinks"], ["evade", "Script: sidestep evader (250 ms reaction)"], ["circle", "Script: orbit arena center"],
                  ["nhrl", "NHRL driver: random style each round"], ["rusher", "NHRL driver: rusher (spinner that keeps charging)"],
                  ["pusher", "NHRL driver: pusher (shoves and pins)"], ["counter", "NHRL driver: patient (waits, then lunges)"]]

SPEC: list[dict] = [
    {"sec": "Arena & robots"},
    {"key": "arena", "type": "select", "label": "Arena", "default": "3lb", "apply": "reset",
     "options": [["3lb", "NHRL 3 lb cage (8' x 8')"], ["12lb", "NHRL 16' x 16' cage (12 lb / 30 lb)"]]},
    {"key": "hType", "type": "select", "label": "Our robot", "default": "bink", "apply": "reset", "options": ROBOT_OPTIONS},
    {"key": "oType", "type": "select", "label": "Opponent robot", "default": "bink", "apply": "reset", "options": ROBOT_OPTIONS},
    {"key": "mode", "type": "select", "label": "Our robot's logic", "default": "pn",
     "options": AI_DRIVERS + [["manual", "Manual: you drive it (WASD; PVP)"]] + SCRIPT_DRIVERS},
    {"key": "opp", "type": "select", "label": "Opponent driver", "default": "keyboard",
     "options": [["keyboard", "You (arrows; WASD too unless PVP)"]] + SCRIPT_DRIVERS + AI_DRIVERS},
    {"key": "keyRamp", "type": "float", "label": "Keyboard throttle ramp: seconds from 0 to full (and back), like moving a stick; 0 = instant", "min": 0, "max": 2, "step": 0.05, "default": 0.75},
    {"key": "keyTurnRamp", "type": "float", "label": "Keyboard steering ramp: seconds from 0 to full turn; 0 = instant", "min": 0, "max": 1, "step": 0.05, "default": 0.0},
    {"sec": "Weapons"},
    {"key": "hWpn", "type": "float", "label": "Our robot: weapon power (Q / E); arm robots: servo position (0 = forward round under, 1 = back); Nardo lifter: 0 = stowed, 1 = raised", "min": 0, "max": 1, "step": 0.05, "default": 0.5},
    {"key": "oWpn", "type": "float", "label": "Opponent: weapon power (Q / E, or , / . in PVP); arm robots: servo position", "min": 0, "max": 1, "step": 0.05, "default": 0.5},
    {"key": "hFly", "type": "float", "label": "Our robot: anti-gyro flywheel power (Z / C; flywheel robots only)", "min": 0, "max": 1, "step": 0.05, "default": 0.75},
    {"key": "oFly", "type": "float", "label": "Opponent: anti-gyro flywheel power (Z / C, or [ / ] in PVP)", "min": 0, "max": 1, "step": 0.05, "default": 0.75},
    {"key": "spunUp", "type": "bool", "label": "Start rounds with weapons already at speed", "default": True},
    {"key": "wpnFloor", "type": "bool", "label": "Weapon can strike the floor", "default": True, "apply": "reset"},

    {"sec": "Weapon bite & damage"},
    {"key": "bite", "type": "bool", "label": "Bite: a tooth that catches throws the target (impulse along the tooth); off = MuJoCo's soft contact only", "default": True},
    {"key": "biteK", "type": "float", "label": "Full-bite strength: share of the impulse that would stop the tooth dead (estimate)", "min": 0, "max": 1, "step": 0.01, "default": 0.3},
    {"key": "biteFull", "type": "float", "label": "Bite depth for a full catch (mm; bite = closing speed × time between teeth)", "min": 0.5, "max": 30, "step": 0.5, "default": 5},
    {"key": "biteMin", "type": "float", "label": "Bite depth below which the tooth just skims (mm)", "min": 0, "max": 10, "step": 0.1, "default": 0.5},
    {"key": "dmg", "type": "bool", "label": "Damage: hits wear down hit points and wheels; at zero the robot is knocked out (no weapons damage)", "default": True},
    {"key": "hpMul", "type": "float", "label": "Toughness: hit points × (3 lb 600 J, 12 lb 6000 J of absorbed hit energy; estimate)", "min": 0.1, "max": 5, "step": 0.05, "default": 1.0},
    {"key": "wheelHP", "type": "float", "label": "Wheel hit points (share of the robot's); a wheel at zero loses all grip", "min": 0.02, "max": 1, "step": 0.01, "default": 0.15},
    {"key": "dmgWedge", "type": "float", "label": "Damage from hits on wedges / forks (× a body hit)", "min": 0, "max": 1, "step": 0.05, "default": 0.4},
    {"key": "dmgCarry", "type": "bool", "label": "Damage carries over between rounds (repaired after a KO, Reset stats or Repair)", "default": True},

    {"sec": "Logic options & PID gains (current / intercept)"},
    {"key": "pnProfiles", "type": "bool", "label": "Load the PN profile for our robot + arena when either changes (an AI-driven opponent uses its own robot's profile)", "default": True},
    {"key": "recovery", "type": "bool", "label": "Recovery / wall-escape logic (can_recover)", "default": True},
    {"key": "invertDrive", "type": "bool", "label": "Inverted drive: when upside down (IMU + image check), swap and negate L/R", "default": True},
    {"key": "turnKp", "type": "float", "label": "turn_pid kp (per deg) [current, intercept]", "min": 0, "max": 0.03, "step": 0.0005, "default": 0.008},
    {"key": "turnKd", "type": "float", "label": "turn_pid kd [current, intercept]", "min": 0, "max": 0.002, "step": 0.00005, "default": 0.0005},
    {"key": "speedKp", "type": "float", "label": "speed_pid kp (per px) [current, intercept]", "min": 0.001, "max": 0.03, "step": 0.0005, "default": 0.003},
    {"key": "tp", "type": "float", "label": "Turn-priority mixing (PN & intercept; 0 = your mixer)", "min": 0, "max": 1, "step": 0.05, "default": 0.3},

    {"sec": "PN tuning"},
    {"key": "pnTurnKp", "type": "float", "label": "Pointing kp (per deg)", "min": 0, "max": 0.03, "step": 0.0005, "default": 0.0155},
    {"key": "pnTurnKd", "type": "float", "label": "Pointing kd", "min": 0, "max": 0.002, "step": 0.00005, "default": 0.0007},
    {"key": "pnSpeedKp", "type": "float", "label": "Speed kp (per px)", "min": 0.001, "max": 0.03, "step": 0.0005, "default": 0.014},
    {"key": "N", "type": "float", "label": "N (navigation gain)", "min": 0, "max": 8, "step": 0.1, "default": 0.1},
    {"key": "trueForm", "type": "bool", "label": "ω = N·Vc·λ̇ / v   (off: ω = N·λ̇)", "default": False},
    {"key": "vmin", "type": "float", "label": "v floor in divisor (ft/s)", "min": 0.5, "max": 6, "step": 0.1, "default": 2},
    {"key": "alignFar", "type": "float", "label": "Pointing weight (far)", "min": 0, "max": 1, "step": 0.01, "default": 0.33},
    {"key": "rNear", "type": "float", "label": "Full pointing inside (ft)", "min": 0.3, "max": 4, "step": 0.1, "default": 1.0},
    {"key": "rFar", "type": "float", "label": "Far weight beyond (ft)", "min": 0.5, "max": 8, "step": 0.1, "default": 3.4},
    {"key": "pnOff", "type": "float", "label": "PN fades out inside (ft)", "min": 0, "max": 3, "step": 0.05, "default": 1.4},
    {"key": "pnFull", "type": "float", "label": "PN full strength beyond (ft)", "min": 0.5, "max": 5, "step": 0.05, "default": 3.1},
    {"key": "pnMax", "type": "float", "label": "Max |PN turn command|", "min": 0.1, "max": 1, "step": 0.05, "default": 0.85},
    {"key": "cutoff", "type": "float", "label": "PN only if |err| < (deg)", "min": 20, "max": 180, "step": 1, "default": 118},
    {"key": "speedExp", "type": "float", "label": "Speed ∝ cos(err)^p, p", "min": 0, "max": 3, "step": 0.1, "default": 1.1},

    {"sec": "Intercept tuning (uses the PID gains above)"},
    {"key": "icptK", "type": "float", "label": "Assumed own speed (× calibrated top speed)", "min": 0.3, "max": 1.5, "step": 0.05, "default": 1.0},
    {"key": "icptMaxT", "type": "float", "label": "Max lookahead (s)", "min": 0.1, "max": 2, "step": 0.05, "default": 0.8},
    {"key": "icptContact", "type": "bool", "label": "Solve for contact distance (not centers)", "default": True},

    {"sec": "Estimation & calibration (PN & intercept)"},
    {"key": "velWin", "type": "float", "label": "Velocity fit window (ms)", "min": 30, "max": 400, "step": 10, "default": 110},
    {"key": "latComp", "type": "float", "label": "Latency compensation (ms)", "min": 0, "max": 250, "step": 5, "default": 70},
    {"key": "autoCal", "type": "bool", "label": "Auto-calibrate top speed & spin rate from physics", "default": True},
    {"key": "calSpeed", "type": "float", "label": "Calibrated top speed (ft/s)", "min": 2, "max": 25, "step": 0.1, "default": 9},
    {"key": "calSpin", "type": "float", "label": "Calibrated spin rate at turn=1 (deg/s)", "min": 100, "max": 2500, "step": 10, "default": 720},

    {"sec": "Scoring (points per contact; a round ends at a ±1 event or after N scoring events)"},
    {"key": "sWB", "type": "float", "label": "Our weapon → their body", "min": -2, "max": 2, "step": 0.05, "default": 1.0},
    {"key": "sWC", "type": "float", "label": "Our weapon → their weapon or wedge (clash)", "min": -2, "max": 2, "step": 0.05, "default": 0.5},
    {"key": "sEE", "type": "float", "label": "Wedge on wedge", "min": -2, "max": 2, "step": 0.05, "default": 0.25},
    {"key": "sEB", "type": "float", "label": "Our wedge → their body", "min": -2, "max": 2, "step": 0.05, "default": 0.25},
    {"key": "sTB", "type": "float", "label": "Their weapon → our body", "min": -2, "max": 2, "step": 0.05, "default": -1.0},
    {"key": "sTE", "type": "float", "label": "Their weapon → our wedge", "min": -2, "max": 2, "step": 0.05, "default": -0.5},
    {"key": "sWW", "type": "float", "label": "Our weapon → wall (per hit, never ends a round)", "min": -2, "max": 2, "step": 0.05, "default": -0.5},
    {"key": "sBW", "type": "float", "label": "Our body / wedge / tires → wall (per touch, never ends a round)", "min": -2, "max": 2, "step": 0.05, "default": -0.1},
    {"key": "sKO", "type": "float", "label": "We knock them out (damage)", "min": -5, "max": 5, "step": 0.25, "default": 2.0},
    {"key": "sKOd", "type": "float", "label": "We get knocked out (damage)", "min": -5, "max": 5, "step": 0.25, "default": -2.0},
    {"key": "roundEvents", "type": "float", "label": "Scoring events per round (N)", "min": 1, "max": 5, "step": 1, "default": 2},



] + _slot_section("h", "Our robot physics (resets to the robot's specs when you change robot)") + \
    _slot_section("o", "Opponent physics (resets to the robot's specs when you change robot)") + [
    {"sec": "Contact"},
    {"key": "bodyMu", "type": "float", "label": "Armor / chassis / wall friction μ (both robots)", "min": 0.05, "max": 1.0, "step": 0.05, "default": 0.35},
    {"key": "tireSlip", "type": "float", "label": "Tire compliance: grip peaks at this slip ratio / tan(slip angle)", "min": 0.0, "max": 0.3, "step": 0.01, "default": 0.08},
    {"key": "tireCreep", "type": "float", "label": "Tire creep speed scale when parked (m/s)", "min": 0.0005, "max": 0.05, "step": 0.0005, "default": 0.002},
    {"key": "cleatMuLong", "type": "float", "label": "Ti cleats: peak μ along the rolling direction, teeth set in the wood (estimate)", "min": 0.2, "max": 2.5, "step": 0.05, "default": 1.3},
    {"key": "cleatMuLat", "type": "float", "label": "Ti cleats: peak μ sideways, teeth set in the wood (estimate)", "min": 0.1, "max": 2.0, "step": 0.05, "default": 1.2},
    {"key": "cleatSlideLong", "type": "float", "label": "Ti cleats: sliding μ along the rolling direction, wheelspin / lock-up (estimate)", "min": 0.1, "max": 2.5, "step": 0.05, "default": 1.1},
    {"key": "cleatSlideLat", "type": "float", "label": "Ti cleats: sliding μ sideways, teeth ploughing / scratching the wood (estimate)", "min": 0.1, "max": 2.0, "step": 0.05, "default": 0.85},
    {"key": "cleatBreakV", "type": "float", "label": "Ti cleats: slip speed where teeth tear out, parked (m/s)", "min": 0.005, "max": 0.5, "step": 0.005, "default": 0.03},
    {"key": "sliderMu", "type": "float", "label": "Floor sliders μ (Mommy Issues' printed domes on painted plywood; estimate)", "min": 0.05, "max": 1.0, "step": 0.05, "default": 0.25},
    {"key": "cleatBreakSlip", "type": "float", "label": "Ti cleats: slip ratio / tan(slip angle) where teeth tear out, rolling", "min": 0.02, "max": 1.0, "step": 0.01, "default": 0.15},

    {"sec": "Physics step"},
    {"key": "dtFar", "type": "float", "label": "Timestep when robots are apart (ms; >0.2 makes the gyro unstable)", "min": 0.02, "max": 1.0, "step": 0.05, "default": 0.2},
    {"key": "dtNear", "type": "float", "label": "Timestep near contact (ms)", "min": 0.01, "max": 0.5, "step": 0.01, "default": 0.1},
    {"key": "nearDist", "type": "float", "label": "Switch to the fine timestep inside (ft)", "min": 0.5, "max": 3, "step": 0.1, "default": 1.2},
    {"key": "fineSpin", "type": "bool", "label": "…and only while a spinning weapon can reach the other robot (off: whenever they're that close)", "default": True},

    {"sec": "Camera / sensing"},
    {"key": "fps", "type": "float", "label": "Control rate / camera fps", "min": 15, "max": 240, "step": 1, "default": 120},
    {"key": "latency", "type": "float", "label": "Pipeline latency (ms)", "min": 0, "max": 250, "step": 5, "default": 80},
    {"key": "posNoise", "type": "float", "label": "Position noise σ (px)", "min": 0, "max": 10, "step": 0.5, "default": 1},
    {"key": "oriNoise", "type": "float", "label": "Orientation noise σ (deg)", "min": 0, "max": 10, "step": 0.5, "default": 1.5},
    {"key": "dropout", "type": "float", "label": "Detection dropout (%)", "min": 0, "max": 30, "step": 1, "default": 2},

    {"sec": "Sim"},
    {"key": "simSpeed", "type": "float", "label": "Sim speed (× real time)", "min": 0.1, "max": 1, "step": 0.05, "default": 1},
    {"key": "trails", "type": "bool", "label": "Trails", "default": True},
    {"key": "grid", "type": "bool", "label": "1 ft grid over the floor (2D view)", "default": False},
    {"key": "ghost", "type": "bool", "label": "Show what the camera sees (latency + noise)", "default": True},
    {"key": "autoReset", "type": "bool", "label": "Auto-reset round after a hit", "default": False},
    {"key": "randomSpawn", "type": "bool", "label": "Random spawn positions", "default": True},
    {"key": "intro", "type": "bool", "label": "Fighter intro: the camera shows off each robot during a match's 3-2-1", "default": True, "ui": "game"},   # game UI only
]

DEFAULTS: dict = {s["key"]: s["default"] for s in SPEC if "key" in s}
RESET_KEYS = {s["key"] for s in SPEC if s.get("apply") == "reset"}
_BY_KEY = {s["key"]: s for s in SPEC if "key" in s}


def defaults() -> dict:
    return copy.deepcopy(DEFAULTS)


def coerce(key: str, value):
    """Validate and convert a value coming from the UI or a config file."""
    s = _BY_KEY.get(key)
    if s is None:
        raise KeyError(f"unknown parameter '{key}'")
    t = s["type"]
    if t == "float":
        v = float(value)
        return min(max(v, s["min"]), s["max"]) if s["max"] >= s["min"] else v
    if t == "bool":
        if isinstance(value, str):
            return value.lower() in ("1", "true", "yes", "on")
        return bool(value)
    if t == "select":
        opts = [o[0] for o in s["options"]]
        if value not in opts:
            raise ValueError(f"'{value}' is not one of {opts}")
        return value
    return value


# Settings files saved before the robot roster existed used one set of physics keys for both robots.
LEGACY_KEYS = {"battV": "BattV", "driveKv": "DriveKv", "driveGear": "DriveGear", "driveR": "DriveR", "driveEff": "DriveEff",
               "driveIlim": "DriveIlim", "mass": "Mass", "tireMu": "TireMu", "wpnKv": "WpnKv", "wpnR": "WpnR",
               "wpnIlim": "WpnIlim", "wpnRatio": "WpnRatio", "wpnDrag": "WpnDrag"}
LEGACY_OPP = {"bink": "bink", "noplow": "bink_noplow", "box": "box3"}


def upgrade(cfg: dict) -> dict:
    """Translate old settings keys; drop (and report) anything unknown instead of failing."""
    out = {}
    for k, v in (cfg or {}).items():
        if k in LEGACY_KEYS:
            out.setdefault("h" + LEGACY_KEYS[k], v)
            out.setdefault("o" + LEGACY_KEYS[k], v)
        elif k == "oppType":
            out.setdefault("oType", LEGACY_OPP.get(v, "bink"))
        else:
            out[k] = v
    return out


def merged(overrides: dict | None) -> dict:
    p = defaults()
    ov = upgrade(overrides)
    for t in ("hType", "oType"):               # a robot choice brings its own physics specs (explicit keys still win)
        if t in ov:
            p[t] = coerce(t, ov[t])
            p.update(slot_defaults(p[t], t[0]))
    for k, v in ov.items():
        try:
            p[k] = coerce(k, v)
        except (KeyError, ValueError) as e:
            print(f"settings: ignoring {k}: {e}")
    return p


# ----------------------------------------------------------------------------- PN profiles
# Tuned PN + pointing gains per (our robot, arena): presets/pn/<robot>_<arena>.json, written by
# `python -m hueysim.tune --profile`. The panel loads one when our robot or the arena changes.
PN_PROFILE_KEYS = ("pnTurnKp", "pnTurnKd", "pnSpeedKp", "N", "trueForm", "vmin", "alignFar", "rNear", "pnOff",
                   "pnFull", "pnMax", "cutoff", "speedExp", "tp", "velWin", "latComp")
PROFILE_DIR = __import__("pathlib").Path(__file__).resolve().parents[1] / "presets" / "pn"


def pn_profile_path(robot: str, arena: str):
    return PROFILE_DIR / f"{robot}_{arena}.json"


def pn_profile(robot: str, arena: str) -> dict:
    """PN gains for this robot + arena ({} if none has been trained)."""
    p = pn_profile_path(robot, arena)
    if not p.exists():
        return {}
    import json as _json
    d = _json.load(open(p))
    return {k: coerce(k, d[k]) for k in PN_PROFILE_KEYS if k in d}


SCORING_KEYS = ("sWB", "sWC", "sEE", "sEB", "sTB", "sTE", "sWW", "sBW", "sKO", "sKOd")


def robot_scoring(robot: str) -> dict:
    """Contact-scoring weights when this robot is ours: the defaults, overridden by robot.json "scoring"."""
    over = ROBOTS[robot].get("scoring", {})
    return {k: coerce(k, over.get(k, DEFAULTS[k])) for k in SCORING_KEYS}
