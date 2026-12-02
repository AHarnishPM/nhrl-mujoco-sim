"""Huey's control logic: a Python port of ram.py / pid.py / ram_helper.py, plus the
PN and intercept modes from the HTML sandbox (same math, same parameter names).

All geometry here is in camera pixels exactly like the real pipeline: 700 px = arena
width (8 ft for the 3 lb cage, 16 ft for the 12 lb cage; see set_arena_ft), +x right, +y DOWN, orientation in degrees CCW from +x (y-up convention).
"""

from __future__ import annotations

import math
import random

ARENA = 700.0
PXFT = ARENA / 8.0          # px per foot; changed by set_arena_ft(). Read it as control.PXFT, not a from-import.


def set_arena_ft(width_ft: float):
    global PXFT
    PXFT = ARENA / float(width_ft)

DEG = math.pi / 180.0


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap_pi(a: float) -> float:
    a = (a + math.pi) % (2 * math.pi)
    if a < 0:
        a += 2 * math.pi
    return a - math.pi


def to_float(x, fallback=0.0) -> float:
    try:
        v = float(x)
        return v if math.isfinite(v) else float(fallback)
    except Exception:
        return float(fallback)


def mix_speed_turn(speed: float, turn: float) -> tuple[float, float]:
    """ram_helper.mix_speed_turn"""
    return clamp(speed - turn, -1, 1), clamp(speed + turn, -1, 1)


def mix_turn_priority(speed: float, turn: float) -> tuple[float, float]:
    """Keep the turn; forward speed gets whatever headroom is left."""
    turn = clamp(turn, -1, 1)
    m = 1 - abs(turn)
    f = clamp(speed, -m, m)
    return f - turn, f + turn


class PIDController:
    """pid.PIDController"""

    def __init__(self, kp, ki, kd, lo=-1.0, hi=1.0, max_windup=0.5):
        self.kp, self.ki, self.kd, self.lo, self.hi, self.max_windup = kp, ki, kd, lo, hi, max_windup
        self.prev_error = 0.0
        self.integral = 0.0

    def update(self, error: float, dt: float) -> float:
        if dt <= 0:
            return 0.0
        p = self.kp * error
        self.integral = clamp(self.integral + error * dt, -self.max_windup, self.max_windup)
        i = self.ki * self.integral
        d = self.kd * (error - self.prev_error) / dt
        self.prev_error = error
        return clamp(p + i + d, self.lo, self.hi)

    def reset(self):
        self.prev_error = 0.0
        self.integral = 0.0


class Estimator:
    """Least-squares velocity / yaw-rate fit over a sliding window of detections."""

    def __init__(self):
        self.h: list[dict] = []
        self.e: list[dict] = []
        self.ua = None
        self.last_raw = None

    def add(self, t: float, bots: dict):
        hb = bots.get("huey")
        if hb:
            raw = hb["orientation"] * DEG
            self.ua = raw if self.ua is None else self.ua + wrap_pi(raw - self.last_raw)
            self.last_raw = raw
            self.h.append({"t": t, "x": hb["center"][0], "y": hb["center"][1], "a": self.ua})
        eb = bots.get("enemy")
        if eb:
            self.e.append({"t": t, "x": eb["center"][0], "y": eb["center"][1]})
        cut = t - 1.0
        while self.h and self.h[0]["t"] < cut:
            self.h.pop(0)
        while self.e and self.e[0]["t"] < cut:
            self.e.pop(0)

    @staticmethod
    def slope(pts, key):
        n = len(pts)
        if n < 2:
            return 0.0
        mt = sum(p["t"] for p in pts) / n
        mv = sum(p[key] for p in pts) / n
        num = sum((p["t"] - mt) * (p[key] - mv) for p in pts)
        den = sum((p["t"] - mt) ** 2 for p in pts)
        return num / den if den > 1e-12 else 0.0

    @staticmethod
    def window(buf, now, w):
        pts = [p for p in buf if p["t"] >= now - w]
        return pts if len(pts) >= 2 else buf[-2:]

    def state(self, now: float, w: float):
        if len(self.h) < 3 or len(self.e) < 3:   # too few frames for a meaningful fit yet
            return None
        hp, ep = self.window(self.h, now, w), self.window(self.e, now, w)
        hl, el = self.h[-1], self.e[-1]
        S = Estimator.slope
        return {
            "h": {"x": hl["x"], "y": hl["y"], "a": hl["a"], "t": hl["t"], "vx": S(hp, "x"), "vy": S(hp, "y"), "w": S(hp, "a")},
            "e": {"x": el["x"], "y": el["y"], "t": el["t"], "vx": S(ep, "x"), "vy": S(ep, "y")},
        }


class Ram:
    """Port of ram.Ram (faithful, including its quirks), with PN / intercept modes added.

    `P` is the live parameter dict (shared with the UI), so slider changes apply immediately.
    `contact_px` is the center-to-center distance at front contact (used by intercept).
    """

    def __init__(self, bots: dict, now: float, P: dict, rng: random.Random, contact_px: float):
        self.P, self.rng, self.contact_px = P, rng, contact_px
        self.HISTORY_BUFFER = 20
        self.DANGER_ZONE = 55
        self.MAX_SPEED = 1
        self.MAX_TURN = 1
        self.ARENA_WIDTH = 700
        self.TOLERANCE = 10
        self.BACK_UP_SPEED, self.BACK_UP_TURN = -0.7, 0
        self.FORWARD_SPEED, self.FORWARD_TURN = 0.7, 0
        self.BACK_UP_THRESHOLD = 10
        self.EDGE_THRESHOLD = 5
        self.RECOVERY_SPEED_VALUES = (-0.7 * 0.8, 0.7 * 0.8, 0.7 * 0.8, 0.7 * 0.8)
        self.RECOVERY_TURN_VALUES = (0, -0.7, 0.7, 0)
        self.USE_PID = True
        self.is_recovering = False
        self.is_backing = False
        self.reverse = 0
        self.recovery_step = 0
        self.against_wall = ""
        self.moving_forward = -1

        hb, eb = bots.get("huey"), bots.get("enemy")
        self.huey_position = list(hb["center"]) if hb else [350.0, 350.0]
        self.huey_orientation = hb["orientation"] if hb and hb.get("orientation") is not None else 0.0
        self.enemy_position = list(eb["center"]) if eb else [0.0, 0.0]
        self.huey_girth = math.dist(hb["bbox"][1], hb["bbox"][0]) / 2 if hb else 67
        self.huey_old_speed = 0.0
        self.huey_old_turn = 0.0
        self.left = self.right = 0.0
        self.huey_pos_count = 1
        self.huey_previous_positions = [list(self.huey_position)]
        self.huey_previous_orientations = [self.huey_orientation]
        self.enemy_previous_positions = [list(self.enemy_position)]
        self.old_time = now
        self.delta_t = 0.001
        self.turn_pid = PIDController(0.008, 0.0, 0.0005)
        self.speed_pid = PIDController(0.003, 0.0, 0.0)
        self.recovering_until = 0.0  # python sets 2.0 but compares to epoch time, i.e. effectively 0
        self.recover_speed = 0.5
        self.recover_turn = 0.5

        self.est = Estimator()
        self.state = "ATTACK"
        self.dbg: dict = {}

    # ---------------- helpers (ram.py) ----------------
    def huey_move(self, speed, turn):
        speed = clamp(to_float(speed, 0.0), -1, 1)
        turn = clamp(to_float(turn, 0.0), -1, 1)
        tp = 0.0 if self.P["mode"] == "legacy" else self.P["tp"]
        a, b = mix_speed_turn(speed, turn), mix_turn_priority(speed, turn)
        self.left = (1 - tp) * a[0] + tp * b[0]
        self.right = (1 - tp) * a[1] + tp * b[1]
        return {"left": self.left, "right": self.right, "speed": speed, "turn": turn}

    def recovery_sequence(self, now):
        self.recovery_step += 1
        self.recovering_until = now + self.rng.uniform(0.35, 0.6)
        self.recover_speed = self.RECOVERY_SPEED_VALUES[self.recovery_step % 4]
        self.recover_turn = self.RECOVERY_TURN_VALUES[self.recovery_step % 4]

    def check_previous_position_and_orientation(self, can_recover):
        if not can_recover:
            self.is_recovering = self.is_backing = False
            self.moving_forward = 0
            return False
        xc, yc = self.huey_position
        counter_pos = sum(1 for p in self.huey_previous_positions if math.hypot(xc - p[0], yc - p[1]) < self.TOLERANCE)
        if counter_pos >= self.BACK_UP_THRESHOLD:
            self.is_recovering, self.is_backing = True, False
            return True
        self.is_recovering = self.is_backing = False
        return False

    def check_arena_edge(self, can_recover):
        if not can_recover:
            self.is_recovering = self.is_backing = False
            self.moving_forward = 0
            return 0
        xc, yc = self.huey_position
        cp = sum(1 for p in self.huey_previous_positions if xc == p[0] and yc == p[1])
        co = sum(1 for o in self.huey_previous_orientations if o == self.huey_orientation)
        self.reverse = 1
        BT, ET, o, g = self.BACK_UP_THRESHOLD, self.EDGE_THRESHOLD, self.huey_orientation, self.huey_girth
        if BT > cp >= ET * 2 and BT > co >= ET * 2:
            self.reverse = -1
        if BT > cp >= ET and BT > co >= ET:
            fwd = None
            if self.huey_position[0] < g:
                self.against_wall, fwd = "LEFT", (0 <= o < 45) or (315 < o <= 359)
            elif self.huey_position[0] > 700 - g:
                self.against_wall, fwd = "RIGHT", 135 < o <= 225
            elif self.huey_position[1] < g:
                self.against_wall, fwd = "TOP", 225 < o <= 315
            elif self.huey_position[1] > 700 - g:
                self.against_wall, fwd = "BOTTOM", 45 < o <= 135
            if fwd is None:
                self.moving_forward = 0
                return 0
            v = (1 if fwd else -1) * self.reverse
            self.moving_forward = v
            return v
        return 0

    def predict_desired_turn_and_speed(self):
        ep = self.enemy_position
        ep[0] = clamp(ep[0], 0, ARENA)  # check_wall (mutates)
        ep[1] = clamp(ep[1], 0, ARENA)
        hp = list(self.huey_position)
        if ep[0] == hp[0] and ep[1] == hp[1]:
            return 0.0, 0.0
        o = self.huey_orientation * DEG
        ori = (math.cos(o), math.sin(o))
        dx, dy = ep[0] - hp[0], -ep[1] + hp[1]  # invert_y
        nd = math.hypot(dx, dy)
        ratio = clamp((dx * ori[0] + dy * ori[1]) / nd, -1, 1)
        angle = math.acos(ratio) / DEG
        cross = ori[0] * dy - ori[1] * dx
        sign = (cross > 0) - (cross < 0)
        return angle * sign, nd

    # ---------------- command laws ----------------
    def legacy_command(self, error_angle, distance):
        if self.USE_PID and self.delta_t > 0:
            turn = self.turn_pid.update(error_angle, self.delta_t)
            base = self.speed_pid.update(distance + 100, self.delta_t)
            speed = base * math.cos(clamp(error_angle, -90, 90) * DEG) ** 2
        else:
            turn = clamp(error_angle * (self.MAX_TURN / 180.0), -1, 1)
            speed = clamp(1 - abs(error_angle) * (self.MAX_SPEED / 180.0), -1, 1)
        self.dbg = {"err": error_angle, "dist": distance}
        self.state = "ATTACK"
        return speed, turn

    def _predicted(self, S, now):
        P = self.P
        L = P["latComp"] / 1000.0
        Lh, Le = L + (now - S["h"]["t"]), L + (now - S["e"]["t"])
        h, e = S["h"], S["e"]
        return (h["x"] + h["vx"] * Lh, h["y"] + h["vy"] * Lh, h["a"] + h["w"] * Lh,
                e["x"] + e["vx"] * Le, e["y"] + e["vy"] * Le)

    def pn_command(self, error_angle, distance, now):
        P = self.P
        S = self.est.state(now, P["velWin"] / 1000.0)
        if not S:
            return self.legacy_command(error_angle, distance)
        hpx, hpy, psi, epx, epy = self._predicted(S, now)
        rx, ry = epx - hpx, -(epy - hpy)
        vrx, vry = S["e"]["vx"] - S["h"]["vx"], -(S["e"]["vy"] - S["h"]["vy"])
        r2 = max(rx * rx + ry * ry, 1.0)
        r = math.sqrt(r2)
        los_rate = (rx * vry - ry * vrx) / r2
        vc = -(rx * vrx + ry * vry) / r
        err = wrap_pi(math.atan2(ry, rx) - psi) / DEG
        vf = S["h"]["vx"] * math.cos(psi) + (-S["h"]["vy"]) * math.sin(psi)

        align = self.turn_pid.update(err, self.delta_t)
        base = self.speed_pid.update(r + 100, self.delta_t)
        wpn, wt, pnw, gated = 0.0, 1.0, 0.0, False
        if vc <= 0 or abs(err) > P["cutoff"]:
            gated = True
            turn = align
            speed = base * math.cos(clamp(err, -90, 90) * DEG) ** 2
        else:
            wpn = (P["N"] * vc * los_rate / max(vf, P["vmin"] * PXFT)) if P["trueForm"] else P["N"] * los_rate
            rft = r / PXFT
            pnw = clamp((rft - P["pnOff"]) / max(P["pnFull"] - P["pnOff"], 1e-3), 0, 1)
            ff = clamp(wpn / (P["calSpin"] * DEG), -P["pnMax"], P["pnMax"]) * pnw
            tt = clamp((P["rFar"] - rft) / max(P["rFar"] - P["rNear"], 1e-3), 0, 1)
            wt = P["alignFar"] + (1 - P["alignFar"]) * tt
            turn = clamp(ff + wt * align, -1, 1)
            speed = base * max(0.0, math.cos(err * DEG)) ** P["speedExp"]
        self.state = "ATTACK (PN gated → pointing)" if gated else "ATTACK (PN)"
        self.dbg = {"err": err, "dist": r, "losRate": los_rate, "vc": vc, "wPN": wpn, "wt": wt, "pnW": pnw,
                    "hPred": [hpx, hpy, psi], "ePred": [epx, epy]}
        return speed, turn

    def intercept_command(self, error_angle, distance, now):
        P = self.P
        S = self.est.state(now, P["velWin"] / 1000.0)
        if not S:
            return self.legacy_command(error_angle, distance)
        hpx, hpy, psi, epx, epy = self._predicted(S, now)
        Dx, Dy, Vx, Vy = epx - hpx, epy - hpy, S["e"]["vx"], S["e"]["vy"]
        s = P["icptK"] * P["calSpeed"] * PXFT
        c = self.contact_px if P["icptContact"] else 0.0
        a = Vx * Vx + Vy * Vy - s * s
        b = 2 * (Dx * Vx + Dy * Vy - s * c)
        cc = Dx * Dx + Dy * Dy - c * c
        t = 0.0
        if cc > 0:
            roots = []
            if abs(a) < 1e-6:
                if abs(b) > 1e-9:
                    roots.append(-cc / b)
            else:
                disc = b * b - 4 * a * cc
                if disc >= 0:
                    sq = math.sqrt(disc)
                    roots += [(-b - sq) / (2 * a), (-b + sq) / (2 * a)]
            pos = sorted(x for x in roots if x > 0)
            t = min(pos[0], P["icptMaxT"]) if pos else P["icptMaxT"]
        margin = 30.0
        ix, iy = clamp(epx + Vx * t, margin, ARENA - margin), clamp(epy + Vy * t, margin, ARENA - margin)
        err = wrap_pi(math.atan2(-(iy - hpy), ix - hpx) - psi) / DEG
        r = math.hypot(Dx, Dy)
        turn = self.turn_pid.update(err, self.delta_t)
        speed = self.speed_pid.update(r + 100, self.delta_t) * math.cos(clamp(err, -90, 90) * DEG) ** 2
        self.state = "ATTACK (intercept)"
        self.dbg = {"err": err, "dist": r, "tgo": t, "icpt": [ix, iy], "hPred": [hpx, hpy, psi], "ePred": [epx, epy]}
        return speed, turn

    def compute_command(self, error_angle, distance, now):
        mode = self.P["mode"]
        if mode == "pn":
            return self.pn_command(error_angle, distance, now)
        if mode == "intercept":
            return self.intercept_command(error_angle, distance, now)
        return self.legacy_command(error_angle, distance)

    # ---------------- main loop (ram.ram_ram) ----------------
    def ram_ram(self, bots: dict, can_recover: bool, fps: float, now: float) -> dict:
        P = self.P
        pn = P["mode"] == "pn"
        self.turn_pid.kp = P["pnTurnKp"] if pn else P["turnKp"]
        self.turn_pid.kd = P["pnTurnKd"] if pn else P["turnKd"]
        self.speed_pid.kp = P["pnSpeedKp"] if pn else P["speedKp"]
        self.est.add(now, bots)

        self.HISTORY_BUFFER = fps / 2 if (self.is_recovering or self.is_backing) else fps * 2
        self.BACK_UP_THRESHOLD = 0.75 * self.HISTORY_BUFFER
        self.EDGE_THRESHOLD = 0.25 * self.HISTORY_BUFFER

        self.huey_previous_positions.append(list(self.huey_position))
        self.huey_previous_orientations.append(self.huey_orientation)
        self.huey_pos_count += 1

        def trim(arr):
            if len(arr) > self.HISTORY_BUFFER:
                return arr[int(len(arr) - self.HISTORY_BUFFER):]
            return arr

        self.huey_previous_positions = trim(self.huey_previous_positions)
        self.huey_previous_orientations = trim(self.huey_previous_orientations)
        self.enemy_previous_positions.append(list(self.enemy_position))
        self.enemy_previous_positions = trim(self.enemy_previous_positions)

        hb, eb = bots.get("huey"), bots.get("enemy")
        if hb:
            self.huey_position = list(hb["center"])
            self.huey_previous_positions.append(list(self.huey_position))
            if hb.get("orientation") is not None:
                self.huey_orientation = hb["orientation"]
                self.huey_previous_orientations.append(self.huey_orientation)
            else:
                self.huey_previous_orientations.append(self.huey_previous_orientations[-1])
        else:
            self.huey_previous_positions.append(list(self.huey_previous_positions[-1]))

        if now < self.recovering_until:
            self.state = "RECOVERING (sequence)"
            return self.huey_move(self.recover_speed, self.recover_turn)
        self.recovering_until = 0.0

        backup = self.check_arena_edge(can_recover)
        if backup == 1:
            self.is_backing, self.is_recovering = True, False
            self.state = "WALL ESCAPE (fwd)"
            return self.huey_move(self.FORWARD_SPEED, self.FORWARD_TURN)
        if backup == -1:
            self.is_backing, self.is_recovering = True, False
            self.state = "WALL ESCAPE (back)"
            return self.huey_move(self.BACK_UP_SPEED, self.BACK_UP_TURN)
        self.is_backing = False
        if self.check_previous_position_and_orientation(can_recover):
            self.recovery_sequence(now)
            self.state = "RECOVERING (stuck)"
            return self.huey_move(self.recover_speed, self.recover_turn)
        self.recovery_step = 0

        if hb:
            self.huey_girth = math.dist(hb["bbox"][1], hb["bbox"][0]) / 2
            self.delta_t = now - self.old_time
            self.old_time = now
        else:
            self.state = "HUEY NOT DETECTED (reuse cmd)"
            return self.huey_move(self.huey_old_speed, self.huey_old_turn)

        if eb:
            self.enemy_position = list(eb["center"])
        else:
            last = self.enemy_previous_positions[-1]
            self.enemy_previous_positions.append(list(last))
            self.enemy_position = list(last)
        error_angle, distance = self.predict_desired_turn_and_speed()
        speed, turn = self.compute_command(error_angle, distance, now)
        self.huey_old_turn, self.huey_old_speed = turn, speed
        return self.huey_move(speed, turn)
