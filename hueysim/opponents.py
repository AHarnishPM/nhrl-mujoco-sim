"""Opponent drivers: keyboard and the scripted behaviours from the HTML sandbox.

Works in camera pixels (same frame as control.py). Each call returns (left, right)
wheel commands in [-1, 1] for the opponent's differential drive.
"""

from __future__ import annotations

import math
import random

from . import control as C
from .control import ARENA, clamp, mix_speed_turn, wrap_pi

BODY_R = 30.0  # rough opponent radius in px, for wall avoidance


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
    def __init__(self, rng: random.Random):
        self.rng = rng
        self.jink = {"until": 0.0, "turn": 0.0, "speed": 1.0}
        self.evade_side = 1
        self.juke = {"until": 0.0, "cd": 0.0, "dir": 1}

    @staticmethod
    def wall_avoid(O):
        m = BODY_R + 0.8 * C.PXFT
        sg = -1 if O["v"] < 0 else 1
        hx, hy = sg * math.cos(O["th"]), sg * -math.sin(O["th"])
        if (O["x"] < m and hx < 0) or (O["x"] > ARENA - m and hx > 0) or (O["y"] < m and hy < 0) or (O["y"] > ARENA - m and hy > 0):
            des = math.atan2(-(ARENA / 2 - O["y"]), ARENA / 2 - O["x"])
            return clamp(3 * wrap_pi(des - O["th"]), -1, 1)
        return None

    def command(self, kind: str, t: float, H: dict, O: dict, sample_at, keys: set) -> tuple[float, float]:
        speed = turn = 0.0
        if kind == "keyboard":
            return keyboard_command(keys)
        if kind == "still":
            return 0.0, 0.0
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
