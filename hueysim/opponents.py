"""Opponent drivers: keyboard, the scripted behaviours from the HTML sandbox, and the NHRL drivers
(STYLES): state machines fitted to how real 3 lb bots drive, measured from BrettZone overhead video
(docs/reports/nhrl_driving_study.md).

Works in camera pixels (same frame as control.py). Each call returns (left, right)
wheel commands in [-1, 1] for the opponent's differential drive.
"""

from __future__ import annotations

import math
import random

from . import control as C
from .control import ARENA, clamp, mix_speed_turn, wrap_pi

BODY_R = 30.0  # rough opponent radius in px, for wall avoidance


# NHRL drivers. Ranges are (lo, hi), drawn per move, so no two charges are the same. Speeds are fractions of the
# robot's own top speed; distances in ft; times in s.
#   wait: opening pause while weapons spin up       pause: hold still and face the other bot between moves
#   v: throttle of a charge                         lunge: only charge from inside this range (else creep / wait)
#   next: weights of the next move from neutral     after: weights of what follows a contact
#   push: how long a contact is driven through      react: reaction delay to where the other bot is
STYLES = {
    # spinners that never stop attacking (Fragment X, Chainsaw Kitty, Happy BirthSLAY!)
    "rusher": {"wait": (0.8, 2.5), "pause": (0.1, 0.5), "v": (0.8, 1.0), "lunge": (9.0, 9.0), "react": (0.18, 0.28),
               "next": {"charge": 5, "flank": 4, "pause": 2}, "after": {"back": 3, "loop": 4, "charge": 2, "pause": 1},
               "push": (0.0, 0.15), "aim": 18.0},
    # control bots and pushers (The Wall PT2, usawgi, Clyde): stay on the other bot, hold it on the wall, let go, go again
    "pusher": {"wait": (0.8, 2.2), "pause": (0.1, 0.4), "v": (0.55, 0.9), "lunge": (9.0, 9.0), "react": (0.18, 0.3),
               "next": {"charge": 7, "flank": 3, "pause": 2}, "after": {"back": 4, "charge": 4, "loop": 1, "pause": 1},
               "push": (0.3, 1.5), "aim": 15.0},
    # patient spinners (UNGA BUNGA, Who's Earl?, Jackalope): keep the weapon pointed at you, then a short lunge
    "counter": {"wait": (1.5, 4.5), "pause": (0.2, 1.4), "v": (0.6, 1.0), "lunge": (3.5, 7.0), "react": (0.18, 0.3),
                "next": {"charge": 4, "flank": 3, "pause": 4}, "after": {"back": 4, "pause": 4, "charge": 2, "loop": 1},
                "push": (0.0, 0.3), "aim": 15.0},
}
STYLE_MIX = {"rusher": 1, "pusher": 1, "counter": 1}       # "nhrl": one of these, picked every round


def keyboard_command(keys: set, which: str = "both", shift: str = "shift") -> tuple[float, float]:
    """Arcade drive from held keys. which: 'wasd', 'arrows' or 'both'. shift: key name that halves power
    ('shift' = either shift key; 'shiftleft' / 'shiftright' for one side in PVP)."""
    return mix_speed_turn(*keyboard_axes(keys, which, shift))


def keyboard_axes(keys: set, which: str = "both", shift: str = "shift") -> tuple[float, float]:
    """(speed, turn) in [-1, 1] from held keys, before mixing (see keyboard_command)."""
    use_w = which in ("wasd", "both")
    use_a = which in ("arrows", "both")
    up = (use_a and "arrowup" in keys) or (use_w and "w" in keys)
    dn = (use_a and "arrowdown" in keys) or (use_w and "s" in keys)
    lf = (use_a and "arrowleft" in keys) or (use_w and "a" in keys)
    rt = (use_a and "arrowright" in keys) or (use_w and "d" in keys)
    speed = (1 if up else 0) - (1 if dn else 0)
    turn = (1 if lf else 0) - (1 if rt else 0)
    held = ("shiftleft" in keys or "shiftright" in keys or "shift" in keys) if shift == "shift" else shift in keys
    if held:
        speed *= 0.5
        turn *= 0.5
    return speed, turn


class OpponentBrain:
    def __init__(self, rng: random.Random, touch_ft: float = 0.85):
        self.rng = rng
        self.touch_ft = touch_ft             # centre distance (ft) at which the two robots touch
        self.jink = {"until": 0.0, "turn": 0.0, "speed": 1.0}
        self.evade_side = 1
        self.juke = {"until": 0.0, "cd": 0.0, "dir": 1}
        self.nd = None                       # NHRL driver state (made on first use, so the other scripts' random draws don't change)

    @staticmethod
    def wall_avoid(O):
        m = BODY_R + 0.8 * C.PXFT
        sg = -1 if O["v"] < 0 else 1
        hx, hy = sg * math.cos(O["th"]), sg * -math.sin(O["th"])
        if (O["x"] < m and hx < 0) or (O["x"] > ARENA - m and hx > 0) or (O["y"] < m and hy < 0) or (O["y"] > ARENA - m and hy > 0):
            des = math.atan2(-(ARENA / 2 - O["y"]), ARENA / 2 - O["x"])
            return clamp(3 * wrap_pi(des - O["th"]), -1, 1)
        return None

    # ------------------------------------------------------------------ NHRL drivers
    def wall_ft(self) -> float:
        """Distance (ft) from the driven robot to the nearest wall."""
        x, y = self.pos
        return min(x, y, ARENA - x, ARENA - y) / C.PXFT

    def _pick(self, weights: dict) -> str:
        return self.rng.choices(list(weights), list(weights.values()))[0]

    def _start(self, move: str, t: float, d: float):
        """Begin a move: draw its length, throttle and aim error."""
        n, S, u = self.nd, self.nd["S"], self.rng.uniform
        if move == "charge" and d > n["lunge"]:
            move = "creep"
        if move == "pause" and n.get("t0") is not None and self.wall_ft() < 1.3 and self.rng.random() < 0.7:
            move = "loop"                    # don't sit against a wall: come out toward the middle first
        n.update(move=move, t0=t, v=u(*S["v"]), aim=math.radians(self.rng.gauss(0, S["aim"])), slow=t,
                 react=u(*S["react"]))
        n["until"] = t + {"charge": 2.5, "creep": u(0.3, 0.9), "flank": u(0.35, 1.0), "back": u(0.2, 0.6), "loop": u(0.5, 1.1),
                          "pause": u(*S["pause"]), "push": u(*S["push"])}[move]
        n["side"] = self.rng.choice((-1, 1)) * math.radians(u(35, 80))
        if move == "charge":
            n["lunge"] = u(*S["lunge"])

    def _nhrl(self, kind: str, t: float, H: dict, O: dict, sample_at) -> tuple[float, float]:
        """One tick of a human-style driver: charge, push through, back off, loop round, flank, pause."""
        ft, u = C.PXFT, self.rng.uniform
        d = math.hypot(H["x"] - O["x"], H["y"] - O["y"]) / ft
        self.pos = (O["x"], O["y"])
        n = self.nd
        if n is None or n["kind"] != kind:
            S = STYLES[self._pick(STYLE_MIX) if kind == "nhrl" else kind]
            n = self.nd = {"kind": kind, "S": S, "lunge": u(*S["lunge"]), "sp": 0.0, "tu": 0.0, "t": t, "near": max(1.15, 1.3 * self.touch_ft)}
            self._start("pause", t, d)
            n["until"] = t + u(*S["wait"])
        S, dt = n["S"], max(0.0, min(t - n["t"], 0.05))
        n["t"] = t
        hs = sample_at(t - n["react"])
        los = math.atan2(-(hs["hy"] - O["y"]), hs["hx"] - O["x"])
        err = wrap_pi(los + n["aim"] * min(1.0, d / 3.0) - O["th"])          # sloppy line from far out, tidied up close in
        v = O["v"] / ft                                      # own forward speed, ft/s
        move, age = n["move"], t - n["t0"]
        touching = d < n["near"]

        # ---- is this move over?
        if move == "charge":
            if touching:
                self._start("push", t, d)
            elif t >= n["until"] or (age > 0.35 and abs(err) > 1.9 and d > 1.4 * n["near"]):     # missed: drive on, come round
                self._start("loop", t, d)
        elif move == "push":
            if t >= n["until"] or d > 1.5 * n["near"]:
                self._start(self._pick(S["after"]), t, d)
        elif t >= n["until"]:
            self._start(self._pick(S["next"]) if move != "back" or u(0, 1) < 0.6 else "charge", t, d)
        if abs(v) > 0.6 or n["move"] in ("pause", "back"):
            n["slow"] = t
        elif t - n["slow"] > 0.7 and not touching:           # driving but not moving: stuck on a wall or a seam
            self._start("back", t, d)
        move = n["move"]

        # ---- drive it
        speed = turn = 0.0
        if move == "pause":                                  # hold, only nudging the nose round to face the other bot
            turn = clamp(2.2 * err, -0.6, 0.6) if abs(err) > 0.15 else 0.0
        elif move in ("charge", "push", "creep"):
            turn = clamp(2.5 * err, -1, 1)
            speed = n["v"] * (0.45 if move == "creep" else 1.0) * max(0.0, math.cos(err)) ** 1.5
        elif move == "back":
            speed, turn = -0.8 * n["v"], clamp(1.0 * err, -0.3, 0.3)
        elif move == "flank":
            turn = clamp(2.5 * wrap_pi(los + n["side"] - O["th"]), -1, 1)
            speed = 0.8 * n["v"]
        elif move == "loop":                                 # carry on past, bending toward the open side of the cage
            cx, cy = ARENA / 2 - O["x"], O["y"] - ARENA / 2
            turn = clamp(1.5 * wrap_pi(math.atan2(cy, cx) - O["th"]), -0.8, 0.8)
            speed = 0.8 * n["v"]
        if move in ("flank", "loop", "creep"):
            wa = self.wall_avoid(O)
            if wa is not None:
                turn, speed = wa, 0.5
        # thumbs, not a step function: about 0.12 s from centre to full stick
        k = 8.0 * dt
        n["sp"] += clamp(speed - n["sp"], -k, k)
        n["tu"] += clamp(turn - n["tu"], -1.25 * k, 1.25 * k)
        return mix_speed_turn(n["sp"], n["tu"])

    def command(self, kind: str, t: float, H: dict, O: dict, sample_at, keys: set) -> tuple[float, float]:
        speed = turn = 0.0
        if kind == "keyboard":
            return keyboard_command(keys)
        if kind == "still":
            return 0.0, 0.0
        if kind == "nhrl" or kind in STYLES:
            return self._nhrl(kind, t, H, O, sample_at)
        if kind == "circle":  # orbit the arena center at ~2.2 ft radius, CCW
            dx, dy = O["x"] - ARENA / 2, -(O["y"] - ARENA / 2)
            rr = math.hypot(dx, dy) or 1.0
            tang = math.atan2(dy, dx) + math.pi / 2
            corr = clamp((rr - 2.2 * C.PXFT) / C.PXFT, -1, 1) * 0.8
            turn = clamp(2.5 * wrap_pi(tang + corr - O["th"]), -1, 1)
            speed = 1.0
        elif kind == "jink":
            j = self.jink
            if t > j["until"]:
                j["until"] = t + self.rng.uniform(0.2, 0.7)
                j["turn"] = self.rng.uniform(-1, 1)
                j["speed"] = -1.0 if self.rng.random() < 0.15 else 1.0
            speed, turn = j["speed"], j["turn"]
        elif kind in ("turret", "advance", "juke"):
            hs = sample_at(t - 0.2)  # reaction delay
            los = math.atan2(-(hs["hy"] - O["y"]), hs["hx"] - O["x"])
            err = wrap_pi(los - O["th"])
            dH = math.hypot(H["x"] - O["x"], H["y"] - O["y"])
            turn = clamp(3 * err, -1, 1)
            if kind == "advance":
                speed = 0.6 * max(0.0, math.cos(err)) ** 2
            elif kind == "juke":
                speed = 0.15 * max(0.0, math.cos(err))
                J = self.juke
                d = dH or 1.0
                nx, ny = (O["x"] - hs["hx"]) / d, (O["y"] - hs["hy"]) / d
                hv = H["vx"] * nx + H["vy"] * ny  # Huey approach speed
                if t > J["cd"] and dH < 2.2 * C.PXFT and hv > 3 * C.PXFT:
                    if self.rng.random() < 0.6:
                        J["until"] = t + self.rng.uniform(0.18, 0.32)
                        J["dir"] = -1 if self.rng.random() < 0.5 else 1
                    J["cd"] = t + 1.2
                if t < J["until"]:
                    turn, speed = float(J["dir"]), 1.0
        elif kind == "evade":
            hs = sample_at(t - 0.25)  # human-ish reaction delay
            los = math.atan2(-(O["y"] - hs["hy"]), O["x"] - hs["hx"])
            cx, cy = ARENA / 2 - O["x"], -(ARENA / 2 - O["y"])

            def score(s):
                return math.cos(los + s * math.pi / 2) * cx + math.sin(los + s * math.pi / 2) * cy

            if score(-self.evade_side) > score(self.evade_side) + 60:
                self.evade_side *= -1
            turn = clamp(2.5 * wrap_pi(los + self.evade_side * math.pi / 2 - O["th"]), -1, 1)
            speed = 1.0
        wa = self.wall_avoid(O)
        if wa is not None:
            turn, speed = wa, 0.7
        return mix_speed_turn(speed, turn)
