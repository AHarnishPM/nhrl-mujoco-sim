"""The simulation: MuJoCo physics + camera model + both robots' drivers + stats.

Slot h (body "huey") is "ours" / P1, whose points the stats and the tuner count; slot o (body "opp") is the
opponent / P2. Either slot can be driven by the team's AI (ram_ram port: current / PN / intercept), a human
(keyboard or RC controller) or a scripted behaviour: param `mode` picks slot h's driver, `opp` slot o's.
Training uses AI on h against scripted opponents on o; the other combinations add no work to that case."""

from __future__ import annotations

import math
import random
import time
from collections import ChainMap

import mujoco
import numpy as np

from . import model as M
from . import tires as T
from . import control as C
from . import damage as DMG
from .control import ARENA, DEG, Ram, wrap_pi
from .opponents import OpponentBrain, keyboard_axes
from .params import RESET_KEYS, merged, pn_profile

REC_DT = 0.001                  # history / opponent-update period (s)
AI_MODES = ("legacy", "pn", "intercept")                                     # the team's controller (control.Ram)
SCRIPTS = ("still", "turret", "advance", "juke", "jink", "evade", "circle",  # opponents.OpponentBrain behaviours
           "nhrl", "rusher", "pusher", "counter")                            # ... and the drivers fitted to real NHRL fights
MODES = AI_MODES + ("manual",) + SCRIPTS        # slot h drivers (param `mode`); slot o: `opp` = "keyboard" | SCRIPTS | AI_MODES
# Camera frame: 700 px = arena width, whatever the arena. These are set per build by set_arena().
PX_PER_M = ARENA / (2 * 4 * M.FT)
ARENA_HALF = 4 * M.FT
ENERGY_WINDOW = 0.04            # s after a hit over which weapon energy loss is measured


def set_arena(arena_id: str):
    global PX_PER_M, ARENA_HALF
    ARENA_HALF = M.ARENAS[arena_id]["half"]
    PX_PER_M = ARENA / (2 * ARENA_HALF)
    C.set_arena_ft(2 * ARENA_HALF / M.FT)


def px_from_world(x, y):
    return (x + ARENA_HALF) * PX_PER_M, (ARENA_HALF - y) * PX_PER_M


def world_from_px(px, py):
    return px / PX_PER_M - ARENA_HALF, ARENA_HALF - py / PX_PER_M


def new_stats():
    return {m: {"time": 0.0, "hits": 0, "taken": 0, "wow": 0, "bumps": 0, "ttfh": [], "impact": 0.0, "push": 0.0,
                "energy": 0.0, "flips": 0, "oflips": 0, "cm": {}, "first": {},
                "points": 0.0, "scored_rounds": 0, "tfs": [], "pev": {},
                "bites": 0, "bitesTaken": 0, "dmg": 0.0, "dmgTaken": 0.0, "kos": 0, "kod": 0} for m in MODES}


class Sim:
    def __init__(self, params: dict | None = None, seed: int | None = None):
        self.P = merged(params)
        self.rng = random.Random(seed)
        self.t = 0.0
        self.stats = new_stats()
        self.keys: set[str] = set()
        self.remote: dict = {}     # online guest page id -> (held keys, wall time): the guest drives P2 (run.py --online)
        self._remote_keys = None   # this step's union of the guests' keys (None: no guest, P2's keys are the host's)
        self.kb: dict = {"h": [0.0, 0.0], "o": [0.0, 0.0]}   # keyboard (speed, turn) after the ramp, per slot
        self.pad: dict = {"h": None, "o": None}    # analog drive from a USB RC transmitter: (left, right, wall time)
        self.events: list[dict] = []
        self._built_sig = None
        self._live_sig = None
        self.calibration = None
        self.build()
        self.reset_round()

    # ------------------------------------------------------------------ model
    def _reset_sig(self):
        return tuple(self.P[k] for k in sorted(RESET_KEYS))

    def build(self):
        set_arena(self.P["arena"])
        self.hspec, self.ospec = M.ROBOTS[self.P["hType"]], M.ROBOTS[self.P["oType"]]
        self.model_version = getattr(self, "model_version", 0) + 1
        self.model = mujoco.MjModel.from_xml_string(M.build_xml(self.P))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.tires = T.Tires(m, {"h": self.hspec, "o": self.ospec}, self.P)
        self.hid, self.oid = m.body("huey").id, m.body("opp").id
        self.act = {n: m.actuator(n).id for n in ("h_drive_l", "h_drive_r", "h_weapon", "h_flywheel",
                                                    "o_drive_l", "o_drive_r", "o_weapon", "o_flywheel")}
        self.h_qadr = m.jnt_qposadr[m.joint("huey_root").id]
        self.o_qadr = m.jnt_qposadr[m.joint("opp_root").id]
        self.h_vadr = m.jnt_dofadr[m.joint("huey_root").id]
        self.o_vadr = m.jnt_dofadr[m.joint("opp_root").id]
        self.h_wdof = m.jnt_dofadr[m.joint("h_wpn_j").id]
        self.o_wdof = m.jnt_dofadr[m.joint("o_wpn_j").id]
        self.fdof = {"h": m.jnt_dofadr[m.joint("h_fly_j").id], "o": m.jnt_dofadr[m.joint("o_fly_j").id]}
        self.wqadr = {sl: m.jnt_qposadr[m.joint(f"{sl}_wpn_j").id] for sl in ("h", "o")}
        self.is_arm = {"h": M.is_arm(self.hspec), "o": M.is_arm(self.ospec)}
        root = m.body_rootid
        self.h_geoms = {g for g in range(m.ngeom) if root[m.geom_bodyid[g]] == self.hid and m.geom_contype[g]}
        self.o_geoms = {g for g in range(m.ngeom) if root[m.geom_bodyid[g]] == self.oid and m.geom_contype[g]}
        names = [m.geom(g).name or "" for g in range(m.ngeom)]
        self.h_wgeoms = {g for g, n in enumerate(names) if n.startswith("h_c_weapon_")}
        self.o_wgeoms = {g for g, n in enumerate(names) if n.startswith("o_c_weapon_")}
        self.tire_geoms = {"h": [g for g, n in enumerate(names) if n.startswith("h_t_")],
                           "o": [g for g, n in enumerate(names) if n.startswith("o_t_")]}
        all_tires = set(self.tire_geoms["h"] + self.tire_geoms["o"])
        self.body_geoms = [g for g in range(m.ngeom) if m.geom_contype[g] and g not in all_tires
                           and g not in self.h_wgeoms and g not in self.o_wgeoms and names[g] != "floor"]
        self.floor_geom = m.geom("floor").id
        self._side = np.zeros(m.ngeom, dtype=np.int8)
        self._side[list(self.h_geoms)] = 1
        self._side[list(self.o_geoms)] = 2
        self._wpn = np.zeros(m.ngeom, dtype=bool)
        self._wpn[list(self.h_wgeoms | self.o_wgeoms)] = True
        self._part = np.zeros(m.ngeom, dtype=np.int8)          # 0 body, 1 wedge (plow + front armor), 2 weapon
        for g, nm in enumerate(names):
            if nm.startswith(("h_c_wedge_", "o_c_wedge_")):
                self._part[g] = 1
        self._part[self._wpn] = 2
        self._wall = np.zeros(m.ngeom, dtype=bool)             # cage walls + roof
        for g, nm in enumerate(names):
            if nm.startswith("wall_") or nm == "roof":
                self._wall[g] = True
        # Contact pairs the hit/wall bookkeeping cares about (ours-theirs, or ours-wall), as one lookup table, so
        # each physics step filters the contact list with a single index and loops over the few that matter.
        sd, wl = self._side, self._wall
        rr = (sd[:, None] * sd[None, :]) == 2
        ow = (wl[:, None] & (sd[None, :] == 1)) | ((sd[:, None] == 1) & wl[None, :])
        self._interest = rr | ow
        self._side_l, self._wpn_l, self._part_l, self._wall_l = sd.tolist(), self._wpn.tolist(), self._part.tolist(), wl.tolist()
        self.I_wpn = M.weapon_inertia_axial(self.hspec)
        self.I_spin = {sl: (M.weapon_inertia_axial(sp), M.flywheel_inertia_axial(sp))
                       for sl, sp in (("h", self.hspec), ("o", self.ospec))}
        self.h_cam, self.h_half_len, self.h_half_w = M.footprint(self.hspec)
        self.o_cam, self.o_half_len, self.o_half_w = M.footprint(self.ospec)
        self.contact_px = (self.h_half_len + self.o_half_len) * PX_PER_M   # camera-centre distance at front contact
        # spinning weapons (not arms / lifters): the fine timestep is only needed while one can reach the other robot
        self._spin = {sl: (m.joint(f"{sl}_wpn_j").id, float(sp["weapon"]["tip_r"]), wdof)
                      for sl, sp, wdof in (("h", self.hspec, self.h_wdof), ("o", self.ospec, self.o_wdof))
                      if M.has_weapon(sp) and not M.is_arm(sp)}
        self._cgeoms = {"h": np.array(sorted(self.h_geoms), dtype=int), "o": np.array(sorted(self.o_geoms), dtype=int)}
        self.bite = DMG.Bite(self)
        self.damage = DMG.Damage(self)
        self._built_sig = self._reset_sig()
        self._live_sig = None
        self.calibration = None
        self.ocal, self._ocal_sig = None, None          # opponent's calibration, only measured while an AI drives it
        self.apply_live()
        if self.P["autoCal"]:
            self.calibrate()

    def apply_live(self):
        """Push live-tunable physics (motors, drag, friction) into the compiled model."""
        P = self.P
        keys = [f"{sl}{k}" for sl in ("h", "o") for k in M.SLOT_KEYS] + ["bodyMu", "autoCal", "hWpn", "hFly", "tireSlip", "tireCreep", "cleatMuLong", "cleatMuLat",
                                                                                     "cleatSlideLong", "cleatSlideLat", "cleatBreakV", "cleatBreakSlip", "sliderMu"]
        sig = tuple(P[k] for k in keys)
        if sig == self._live_sig:
            return
        m = self.model
        for sl, spec in (("h", self.hspec), ("o", self.ospec)):
            ph = M.slot_phys(P, sl)
            dg, ds, dl = M.drive_prms(ph)
            wg, ws, wl, wd = M.weapon_prms(ph, spec)
            fg, fs, fl, fd = M.flywheel_prms(ph, spec)
            for n, (g, s, lim) in {f"{sl}_drive_l": (dg, ds, dl), f"{sl}_drive_r": (dg, ds, dl), f"{sl}_weapon": (wg, ws, wl),
                                   f"{sl}_flywheel": (fg, fs, fl)}.items():
                a = self.act[n]
                m.actuator_gainprm[a, 0] = g
                m.actuator_biasprm[a, :3] = (0.0, 0.0, -s)
                m.actuator_forcerange[a] = (-lim, lim)
            m.dof_damping[self.h_wdof if sl == "h" else self.o_wdof] = wd
            m.dof_damping[self.fdof[sl]] = fd
            for g in self.tire_geoms[sl]:
                m.geom_friction[g, 0] = ph["TireMu"]
        for g in self.body_geoms:
            m.geom_friction[g, 0] = P["bodyMu"]
        self.tires.set_params(P)
        if self._live_sig is not None:
            self.cal_dirty = True            # recalibrated at the next round reset
        self._live_sig = sig

    def calibrate(self, sl: str = "h"):
        """Measure a robot's top speed and spin rate (turn = 1) with its weapon at the set power.
        Slot h (ours / P1) sets calSpeed / calSpin; slot o (when an AI drives the opponent) sets self.ocal."""
        m = self.model
        d = mujoco.MjData(m)
        m.opt.timestep = self.P["dtFar"] / 1000.0
        spec = self.hspec if sl == "h" else self.ospec
        bid, qadr, vadr, wdof = ((self.hid, self.h_qadr, self.h_vadr, self.h_wdof) if sl == "h"
                                 else (self.oid, self.o_qadr, self.o_vadr, self.o_wdof))
        park = self.o_qadr if sl == "h" else self.h_qadr          # the other robot waits in a corner
        act = {k: self.act[f"{sl}_{k}"] for k in ("drive_l", "drive_r", "weapon", "flywheel")}
        arm = self.is_arm[sl]
        w_ss = M.weapon_steady_omega(M.slot_phys(self.P, sl), spec, self.P[f"{sl}Wpn"])

        def place(x, y):
            mujoco.mj_resetData(m, d)
            d.qpos[qadr:qadr + 7] = [x, y, 0.001, 1, 0, 0, 0]
            d.qpos[park:park + 7] = [ARENA_HALF - 0.4, ARENA_HALF - 0.4, 0.001, 1, 0, 0, 0]
            mujoco.mj_forward(m, d)
            d.qvel[wdof] = w_ss
            d.qvel[self.fdof[sl]] = M.flywheel_steady_omega(M.slot_phys(self.P, sl), spec, self.P[f"{sl}Fly"])
            d.ctrl[act["weapon"]] = self.arm_u(sl, d) if arm else M.weapon_u(spec, self.P[f"{sl}Wpn"])
            d.ctrl[act["flywheel"]] = M.weapon_u(spec, self.P[f"{sl}Fly"], "flywheel") if M.has_flywheel(spec) else 0.0

        def run(l, r, secs, skip):
            d.ctrl[act["drive_l"]], d.ctrl[act["drive_r"]] = l, r
            out = []
            n = max(1, int(round(0.004 / m.opt.timestep)))
            for _ in range(int(secs / 0.004)):
                if arm:
                    d.ctrl[act["weapon"]] = self.arm_u(sl, d)
                T.step(m, d, self.tires, n)
                if d.time >= skip:
                    R = d.xmat[bid].reshape(3, 3)
                    v = d.qvel[vadr:vadr + 3]
                    out.append((float(v[0] * R[0, 0] + v[1] * R[1, 0]), float((R @ d.qvel[vadr + 3:vadr + 6])[2])))
            return out

        # straight run down the middle until near the far wall; top speed from a first-order fit
        place(-ARENA_HALF + 0.45, 0.0)
        d.ctrl[act["drive_l"]] = d.ctrl[act["drive_r"]] = 1
        n = max(1, int(round(0.004 / m.opt.timestep)))
        ts, vs = [], []
        while d.qpos[qadr] < ARENA_HALF - 0.7 and d.time < 3.0:
            if arm:
                d.ctrl[act["weapon"]] = self.arm_u(sl, d)
            T.step(m, d, self.tires, n)
            R = d.xmat[bid].reshape(3, 3)
            v = d.qvel[vadr:vadr + 3]
            ts.append(d.time); vs.append(float(v[0] * R[0, 0] + v[1] * R[1, 0]))
        ts, vs = np.array(ts), np.array(vs)
        best = (np.inf, vs.max())
        for tau in np.linspace(0.05, 1.5, 60):          # v = vmax (1 - exp(-t / tau)), vmax by least squares
            g = 1 - np.exp(-ts / tau)
            vmax = float(g @ vs / (g @ g))
            err = float(((vmax * g - vs) ** 2).sum())
            if err < best[0]:
                best = (err, vmax)
        ph = M.slot_phys(self.P, sl)
        driven_r = (spec["walker"]["ecc"] if M.is_walker(spec)      # walker: peak foot speed = eccentricity x shaft speed
                    else next(w["radius"] for w in spec["wheels"] if w.get("driven")))
        v_noload = ph["BattV"] * ph["DriveKv"] / ph["DriveGear"] * 2 * math.pi / 60 * driven_r
        top = max(vs.max(), min(best[1], v_noload)) / M.FT
        place(0.0, -0.5)
        spin = run(-1, 1, 2.0, 0.8)
        rate = abs(sum(w for _, w in spin) / len(spin)) / DEG
        if sl == "h":
            self.calibration = {"speed_ft_s": top, "spin_deg_s": rate}
            self.P["calSpeed"] = round(top, 2)
            self.P["calSpin"] = round(max(rate, 60.0), 1)
        else:
            self.ocal = {"calSpeed": round(top, 2), "calSpin": round(max(rate, 60.0), 1)}

    def _ensure_ocal(self):
        """Calibrate the opponent (for its AI's intercept / PN scaling) when its inputs changed since the last time."""
        P = self.P
        sig = (self.model_version, P["oWpn"], P["oFly"]) + tuple(P[f"o{k}"] for k in M.SLOT_KEYS) + tuple(P[k] for k in self.CAL_KEYS)
        if sig != self._ocal_sig or self.ocal is None:
            self.calibrate("o")
            self._ocal_sig = sig

    CAL_KEYS = ("bodyMu", "tireSlip", "tireCreep", "cleatMuLong", "cleatMuLat", "cleatSlideLong", "cleatSlideLat",
                "cleatBreakV", "cleatBreakSlip", "sliderMu", "dtFar")

    # ------------------------------------------------------------------ drivers
    def driver(self, sl: str) -> str:
        """Who drives a slot: 'ai' (the team's controller), 'human' (keyboard / RC controller) or 'script'."""
        v = self.P["mode"] if sl == "h" else self.P["opp"]
        return "ai" if v in AI_MODES else "human" if v in ("manual", "keyboard") else "script"

    def _make_ai_o(self):
        """The team's controller driving the opponent: its own Ram, seeing the camera from its side. It reads the
        live sliders, with its own driver mode, its own calibration and (if pnProfiles) its robot + arena PN profile."""
        self._ensure_ocal()
        own = {"mode": self.P["opp"], **self.ocal}
        if self.P["pnProfiles"]:
            own.update(pn_profile(self.P["oType"], self.P["arena"]))
        self.view_o = ChainMap(own, self.P)
        self.ram_o = Ram(self.camera_bots(exact=True, sl="o"), self.t, self.view_o, self.rng, self.contact_px)
        self.ocmd = {"left": 0.0, "right": 0.0, "speed": 0.0, "turn": 0.0}

    def _sample_other(self, t):
        """History record seen from the opponent's side (OpponentBrain reads its target as hx / hy)."""
        s = self.sample_at(t)
        return {"hx": s["ox"], "hy": s["oy"]}

    # ------------------------------------------------------------------ state
    def _body_state(self, bid, vadr, wdof, cam_off):
        d = self.data
        R = d.xmat[bid].reshape(3, 3)
        th = math.atan2(R[1, 0], R[0, 0])
        cx = d.xpos[bid][0] + cam_off * R[0, 0]      # footprint/bbox centre, as the camera sees it
        cy = d.xpos[bid][1] + cam_off * R[1, 0]
        v = d.qvel[vadr:vadr + 3]
        w = float((R @ d.qvel[vadr + 3:vadr + 6])[2])
        px, py = px_from_world(cx, cy)
        return {"x": px, "y": py, "th": th, "vx": float(v[0]) * PX_PER_M, "vy": -float(v[1]) * PX_PER_M,
                "v": float(v[0] * R[0, 0] + v[1] * R[1, 0]) * PX_PER_M, "w": w, "up": float(R[2, 2]),
                "roll": math.degrees(math.atan2(R[2, 1], R[2, 2])), "z": float(d.xpos[bid][2]),
                "wpn": abs(float(d.qvel[wdof])), "fly": abs(float(d.qvel[self.fdof["h" if bid == self.hid else "o"]]))}

    def true_states(self):
        return (self._body_state(self.hid, self.h_vadr, self.h_wdof, self.h_cam),
                self._body_state(self.oid, self.o_vadr, self.o_wdof, self.o_cam))

    def _record(self):
        H, O = self.true_states()
        self.H, self.O = H, O
        self.hist.append({"t": self.t, "hx": H["x"], "hy": H["y"], "hth": H["th"], "ox": O["x"], "oy": O["y"], "oth": O["th"],
                          "hvx": H["vx"], "hvy": H["vy"], "ovx": O["vx"], "ovy": O["vy"], "hw": H["wpn"], "ow": O["wpn"]})
        if len(self.hist) > 1500:
            del self.hist[:300]

    def sample_at(self, t):
        for h in reversed(self.hist):
            if h["t"] <= t:
                return h
        return self.hist[0]

    # ------------------------------------------------------------------ rounds
    def reset_round(self):
        self.bite.reset()
        if not self.P["dmgCarry"] or self.damage.ko["h"] or self.damage.ko["o"]:
            self.damage.repair()
        if self._reset_sig() != self._built_sig:
            self.build()
        elif self.P["autoCal"] and getattr(self, "cal_dirty", False):
            self.calibrate()
        self.cal_dirty = False
        P, rng = self.P, self.rng
        # start corners: ours = pink (top-left), theirs = teal (bottom-right), as in the NHRL cages
        if P["randomSpawn"]:
            h = [rng.uniform(90, 260), rng.uniform(90, 260), rng.uniform(-math.pi, math.pi)]
            o = [rng.uniform(440, 610), rng.uniform(440, 610), rng.uniform(-math.pi, math.pi)]
            if rng.random() < 0.5:                  # sometimes the other diagonal
                h[1], o[1] = o[1], h[1]
        else:                                       # in the painted start corners, facing the centre
            h, o = [*[self._corner_offset("h")] * 2, -45 * DEG], [*[ARENA - self._corner_offset("o")] * 2, 135 * DEG]
        d = self.data
        mujoco.mj_resetData(self.model, d)
        for adr, (px, py, th), off in ((self.h_qadr, h, self.h_cam), (self.o_qadr, o, self.o_cam)):
            x, y = world_from_px(px, py)
            x -= off * math.cos(th)
            y -= off * math.sin(th)
            d.qpos[adr:adr + 7] = [x, y, 0.001, math.cos(th / 2), 0, 0, math.sin(th / 2)]
        if P["spunUp"]:
            d.qvel[self.h_wdof] = M.weapon_steady_omega(M.slot_phys(P, "h"), self.hspec, P["hWpn"])
            d.qvel[self.o_wdof] = M.weapon_steady_omega(M.slot_phys(P, "o"), self.ospec, P["oWpn"])
            d.qvel[self.fdof["h"]] = M.flywheel_steady_omega(M.slot_phys(P, "h"), self.hspec, P["hFly"])
            d.qvel[self.fdof["o"]] = M.flywheel_steady_omega(M.slot_phys(P, "o"), self.ospec, P["oFly"])
        mujoco.mj_forward(self.model, d)
        self.hist = []
        self._record()
        self.ram = Ram(self.camera_bots(exact=True), self.t, self.P, self.rng, self.contact_px)
        self.brain = OpponentBrain(self.rng, self.contact_px / C.PXFT)
        self.brain_h = OpponentBrain(self.rng, self.contact_px / C.PXFT)          # a scripted behaviour driving our robot (slot h)
        self.ram_o = None                               # the team's AI driving the opponent (made on first use)
        self.bots_o = None
        if P["opp"] in AI_MODES:
            self._make_ai_o()
        self.cmd = {"left": 0.0, "right": 0.0, "speed": 0.0, "turn": 0.0}
        self.opp_cmd = (0.0, 0.0)
        self.kb = {"h": [0.0, 0.0], "o": [0.0, 0.0]}
        self.bots = None
        self.next_ctrl = self.t
        self.round_start = self.t
        self.round_hit = False
        self.pending_reset = -1.0
        self.last_contact = {"dealt": -1.0, "taken": -1.0, "bump": -1.0}
        self.hit_cd = 0.0
        self.pending_energy: list[dict] = []
        self.flipped = self.oflipped = False
        self.inverted = {"h": False, "o": False}
        self.last_pair = {}
        self.last_wall = {"weapon": -1.0, "body": -1.0}
        self._wcontact = False
        self.first_contact = None
        self.round_events = 0
        self.round_over = False
        self.events = []
        self.near = False

    def _corner_offset(self, sl) -> float:
        """Fixed spawn: distance (camera px) from both walls of a robot's start corner. The footprint centre goes
        on the painted triangle's incentre, or just far enough out along the diagonal to clear the walls when
        the robot (at 45 degrees) is too big for that."""
        leg = M.ARENAS[self.P["arena"]]["corner_legs"][sl]
        hl, hw = (self.h_half_len, self.h_half_w) if sl == "h" else (self.o_half_len, self.o_half_w)
        return max(leg / (2 + math.sqrt(2)), (hl + hw) / math.sqrt(2) + 0.02) * PX_PER_M

    # ------------------------------------------------------------------ camera
    def camera_bots(self, exact=False, sl="h"):
        """What the overhead camera reports, as ram_ram sees it: "huey" = the robot this controller drives (slot sl,
        with orientation and bbox), "enemy" = the other one."""
        P, rng = self.P, self.rng
        s = self.hist[-1] if exact else self.sample_at(self.t - P["latency"] / 1000.0)
        noise = (lambda sd: 0.0) if exact else (lambda sd: rng.gauss(0, sd) if sd > 0 else 0.0)
        drop = (lambda: False) if exact else (lambda: rng.random() < P["dropout"] / 100.0)
        me, other = ("h", "o") if sl == "h" else ("o", "h")
        half_len, half_w = (self.h_half_len, self.h_half_w) if sl == "h" else (self.o_half_len, self.o_half_w)
        huey = enemy = None
        if not drop():
            th = s[me + "th"]
            cx, cy = round(s[me + "x"] + noise(P["posNoise"])), round(s[me + "y"] + noise(P["posNoise"]))
            ori = round(((th / DEG + noise(P["oriNoise"])) % 360 + 360) % 360, 1)
            c, sn = abs(math.cos(th)), abs(math.sin(th))
            bx = (c * half_len + sn * half_w) * PX_PER_M
            by = (sn * half_len + c * half_w) * PX_PER_M
            huey = {"center": [cx, cy], "orientation": ori, "bbox": [[cx - bx, cy - by], [cx + bx, cy + by]]}
        if not drop():
            enemy = {"center": [round(s[other + "x"] + noise(P["posNoise"])), round(s[other + "y"] + noise(P["posNoise"]))]}
        return {"huey": huey, "enemy": enemy}

    # ------------------------------------------------------------------ contacts & hits
    def _scan_contacts(self):
        """One pass over this step's contacts: robot-robot contacts (classified) and our robot on the cage.
        Returns (dealt, taken, wow, bump, pairs, wall_weapon, wall_body); sets self._wcontact."""
        d = self.data
        self._wcontact = False
        n = d.ncon
        if n == 0:
            return False, False, False, False, (), False, False
        g = d.contact.geom[:n]
        idx = np.flatnonzero(self._interest[g[:, 0], g[:, 1]])
        if idx.size == 0:
            return False, False, False, False, (), False, False
        side, wpn, part, wall = self._side_l, self._wpn_l, self._part_l, self._wall_l
        dealt = taken = wow = bump = tw_any = ww = wb = False
        pairs = set()
        for a, b in g[idx].tolist():
            if wall[a] or wall[b]:
                if wpn[b if wall[a] else a]:
                    ww = True
                else:
                    wb = True
                continue
            ours, theirs = (a, b) if side[a] == 1 else (b, a)
            ow, tw = wpn[ours], wpn[theirs]
            pairs.add((part[ours], part[theirs]))
            if ow:
                dealt = True
                wow = wow or tw
            elif tw:
                taken = True
            else:
                bump = True
            tw_any = tw_any or tw
        self._wcontact = dealt or tw_any                 # either weapon on the other robot: bites possible
        return dealt, taken, wow, bump, pairs, ww, wb

    PART_NAMES = ("body", "wedge", "weapon")

    def _log_contact_types(self, pairs):
        """Count new contact events by (our part, their part); remember the first contact of each round."""
        st = self.stats[self.P["mode"]]
        for a, b in pairs:
            key = f"{self.PART_NAMES[a]}>{self.PART_NAMES[b]}"
            if self.t - self.last_pair.get(key, -1.0) > 0.05:
                st["cm"][key] = st["cm"].get(key, 0) + 1
                if self.first_contact is None:
                    self.first_contact = key
                    st["first"][key] = st["first"].get(key, 0) + 1
                self._score(key, st)
            self.last_pair[key] = self.t

    SCORE_KEYS = {"weapon>body": "sWB", "weapon>wedge": "sWC", "weapon>weapon": "sWC", "wedge>wedge": "sEE",
                  "wedge>body": "sEB", "body>weapon": "sTB", "wedge>weapon": "sTE"}
    SCORE_LABELS = {"weapon>body": "WEAPON HIT", "weapon>wedge": "CLASH (their wedge)", "weapon>weapon": "WEAPON CLASH",
                    "wedge>wedge": "WEDGE ON WEDGE", "wedge>body": "WEDGED THEM", "body>weapon": "HIT TAKEN",
                    "wedge>weapon": "THEIR WEAPON ON OUR WEDGE"}

    def _score(self, key, st):
        """Award points for a new contact event; end the round at a decisive event or after N events."""
        k = self.SCORE_KEYS.get(key)
        if k is None or self.round_over:
            return
        w = self.P[k]
        if w == 0:
            return
        st["points"] += w
        st["pev"][key] = st["pev"].get(key, 0) + 1
        if self.round_events == 0:
            st["tfs"].append(self.t - self.round_start)
        self.round_events += 1
        H, O = self.H, self.O
        self.events.append({"t": self.t, "x": (H["x"] + O["x"]) / 2, "y": (H["y"] + O["y"]) / 2, "label": self.SCORE_LABELS[key],
                            "pts": w, "who": "us" if w > 0 else "them", "v": 0.0, "push": 0.0, "wow": False, "J": 0.0})
        self.events = self.events[-8:]
        if abs(w) >= 1 or self.round_events >= int(self.P["roundEvents"]):
            self.round_over = True
            st["scored_rounds"] += 1
            if self.P["autoReset"] and self.pending_reset < 0:
                self.pending_reset = self.t + 0.35

    WALL_GAP = {"weapon": 0.25, "body": 0.5}      # s without contact before the next touch counts as a new one
    WALL_KEYS = {"weapon": "sWW", "body": "sBW"}

    def _check_walls(self, ww, wb):
        """Penalise our robot touching the cage: weapon on the wall (sWW) more than body/wedge/tires (sBW).
        These are plain point deductions (rising edge per kind): they never end a round or count as round events."""
        if not (ww or wb):
            return
        st = self.stats[self.P["mode"]]
        for kind, present in (("weapon", ww), ("body", wb)):
            if not present:
                continue
            new = self.t - self.last_wall[kind] > self.WALL_GAP[kind]
            self.last_wall[kind] = self.t
            pts = self.P[self.WALL_KEYS[kind]]
            if new and pts != 0:
                st["points"] += pts
                key = f"{kind}>wall"
                st["pev"][key] = st["pev"].get(key, 0) + 1
                self.events.append({"t": self.t, "x": self.H["x"], "y": self.H["y"], "label": "WEAPON ON WALL" if kind == "weapon" else "WALL",
                                    "pts": pts, "who": "them", "v": 0.0, "push": 0.0, "wow": False, "J": 0.0})
                self.events = self.events[-8:]

    def _check_hits(self):
        dealt, taken, wow, bump, pairs, ww, wb = self._scan_contacts()
        self._check_walls(ww, wb)
        if pairs:
            self._log_contact_types(pairs)
        st = self.stats[self.P["mode"]]
        pre = self.hist[-1]                      # last record: before this physics step's impulse
        H, O = self.H, self.O
        if dealt:
            new = self.t - self.last_contact["dealt"] > 0.02
            self.last_contact["dealt"] = self.t
            if new and self.t > self.hit_cd:
                dx, dy = O["x"] - H["x"], O["y"] - H["y"]
                dd = math.hypot(dx, dy) or 1e-6
                nx, ny = dx / dd, dy / dd
                hvx, hvy, ovx, ovy = pre["hvx"], pre["hvy"], pre["ovx"], pre["ovy"]
                closing = (hvx - ovx) * nx + (hvy - ovy) * ny
                aH, aO = hvx * nx + hvy * ny, -(ovx * nx + ovy * ny)
                if closing < 1.5 * C.PXFT:                  # grinding / resting contact, not a hit
                    self._check_taken(taken, bump, dealt, st, H, O)
                    return
                self.hit_cd = self.t + 0.1
                st["hits"] += 1
                st["wow"] += int(wow)
                st["impact"] += max(0.0, closing) / C.PXFT
                st["push"] += max(0.0, aH - aO) / C.PXFT
                ev = {"t": self.t, "x": (H["x"] + O["x"]) / 2, "y": (H["y"] + O["y"]) / 2, "v": max(0.0, closing) / C.PXFT,
                      "push": max(0.0, aH - aO) / C.PXFT, "wow": wow, "J": 0.0, "w0": pre["hw"], "wmin": pre["hw"], "who": "us"}
                self.events.append(ev)
                self.pending_energy.append(ev)
                self.events = self.events[-8:]
                if not self.round_hit:
                    self.round_hit = True
                    st["ttfh"].append(self.t - self.round_start)
        self._check_taken(taken, bump, dealt, st, H, O)

    def _check_bites(self):
        """Weapon bite (damage.Bite) and the damage it does (damage.Damage)."""
        if not self.P["bite"] or not self.bite.slots:
            return
        if not self._wcontact:                           # fast path (set by _contacts this step)
            self.bite.restore(self.t)
            return
        for ev in self.bite.check(self.t, self.P, self._qv_pre):
            self._on_bite(ev)

    def _on_bite(self, ev):
        st = self.stats[self.P["mode"]]
        ours = ev["att"] == "h"
        dmg, effects = self.damage.hit(ev["tgt"], ev["geom"], ev["E"]) if self.P["dmg"] else (0.0, [])
        if ours:
            st["bites"] += 1
            st["dmg"] += dmg
        else:
            st["bitesTaken"] += 1
            st["dmgTaken"] += dmg
        x, y = px_from_world(ev["pos"][0], ev["pos"][1])
        label = f"BITE {ev['bite']:.0f} mm, {ev['E']:.0f} J" + "".join(
            f", {e.upper()} DESTROYED" if e.startswith("wheel") else "" for e in effects)
        if ev["f"] >= 0.25 or effects:                  # label real catches, not every nibble of a grind
            self.events.append({"t": self.t, "x": x, "y": y, "label": label, "pts": None, "who": "us" if ours else "them",
                                "v": 0.0, "push": 0.0, "wow": False, "J": 0.0, "bite": ev["bite"], "E": ev["E"], "dmg": dmg})
        if "KO" in effects:
            pts = self.P["sKO"] if ours else self.P["sKOd"]
            st["kos" if ours else "kod"] += 1
            st["points"] += pts
            key = "KO" if ours else "KO'd"
            st["pev"][key] = st["pev"].get(key, 0) + 1
            self.events.append({"t": self.t, "x": x, "y": y, "label": "KNOCKOUT" if ours else "WE'RE KNOCKED OUT", "pts": pts,
                                "who": "us" if ours else "them", "v": 0.0, "push": 0.0, "wow": False, "J": 0.0})
            if not self.round_over:
                self.round_over = True
                st["scored_rounds"] += 1
            if self.P["autoReset"] and self.pending_reset < 0:
                self.pending_reset = self.t + 1.0
        self.events = self.events[-8:]

    def _check_taken(self, taken, bump, dealt, st, H, O):
        if taken:
            if self.t - self.last_contact["taken"] > 0.02:
                st["taken"] += 1
                self.events.append({"t": self.t, "x": (H["x"] + O["x"]) / 2, "y": (H["y"] + O["y"]) / 2, "v": 0.0,
                                    "push": 0.0, "wow": False, "J": 0.0, "who": "them"})
                self.events = self.events[-8:]
            self.last_contact["taken"] = self.t
        if bump and not dealt and not taken:
            if self.t - self.last_contact["bump"] > 0.3:
                st["bumps"] += 1
            self.last_contact["bump"] = self.t

    def _track_energy(self):
        if not self.pending_energy:
            return
        w = self.H["wpn"]
        keep = []
        for ev in self.pending_energy:
            ev["wmin"] = min(ev["wmin"], w)
            if self.t - ev["t"] < ENERGY_WINDOW:
                keep.append(ev)
            else:
                ev["J"] = max(0.0, 0.5 * self.I_wpn * (ev["w0"] ** 2 - ev["wmin"] ** 2))
                self.stats[self.P["mode"]]["energy"] += ev["J"]
        self.pending_energy = keep

    # ------------------------------------------------------------------ stepping
    INV_ON, INV_OFF = -0.3, 0.3      # body-z·world-z thresholds: hysteresis so a robot on its side doesn't chatter

    def _update_inverted(self):
        """Upside-down flags, as the team's IMU + image check reports them (treated as lossless, no delay)."""
        for sl, bid in (("h", self.hid), ("o", self.oid)):
            up = float(self.data.xmat[bid][8])
            if up < self.INV_ON:
                self.inverted[sl] = True
            elif up > self.INV_OFF:
                self.inverted[sl] = False

    def _drives_inverted(self, sl) -> bool:
        """Whether this slot's driver flips its L/R when upside down: AI (if invertDrive) and scripts; humans don't."""
        k = self.driver(sl)
        return k == "script" or (k == "ai" and bool(self.P["invertDrive"]))

    @staticmethod
    def invert_lr(left, right):
        """Inverted drive: upside down, a robot's throttle runs backwards while its turn sense is
        unchanged (seen from above), so swap the sides and negate them."""
        return -right, -left

    def _control_tick(self):
        self.bots = self.camera_bots()
        self._update_inverted()
        if self.P["mode"] in AI_MODES:
            self.cmd = self.ram.ram_ram(self.bots, self.P["recovery"], self.P["fps"], self.t)
            if self.P["invertDrive"] and self.inverted["h"]:
                l, r = self.invert_lr(self.cmd["left"], self.cmd["right"])
                self.cmd = dict(self.cmd, left=l, right=r)
        if self.P["opp"] in AI_MODES:                   # the same controller on the opponent, from its side of the camera
            if self.ram_o is None:
                self._make_ai_o()
            self.view_o.maps[0]["mode"] = self.P["opp"]
            self.bots_o = self.camera_bots(sl="o")
            c = self.ram_o.ram_ram(self.bots_o, self.P["recovery"], self.P["fps"], self.t)
            if self.P["invertDrive"] and self.inverted["o"]:
                l, r = self.invert_lr(c["left"], c["right"])
                c = dict(c, left=l, right=r)
            self.ocmd = c

    PAD_TIMEOUT = 0.3    # s of wall time without a controller update -> that robot stops

    def set_pad(self, slot: str, left: float, right: float):
        self.pad[slot] = (max(-1.0, min(1.0, float(left))), max(-1.0, min(1.0, float(right))), time.monotonic())

    # ------------------------------------------------------------------ arm weapons
    def arm_u(self, sl: str, d=None, w=None) -> float:
        """Arm servo's position loop (Mommy Issues): full power toward the target set by the weapon slider
        (0 = forward stop round under the robot, 1 = back stop) until within band_deg, then proportional."""
        d = d if d is not None else self.data
        spec = self.hspec if sl == "h" else self.ospec
        w = self.P[f"{sl}Wpn"] if w is None else w
        err = M.arm_target(spec, w) - float(d.qpos[self.wqadr[sl]])
        return max(-1.0, min(1.0, err / math.radians(spec["weapon"]["servo"]["band_deg"])))

    def key_drive(self, slot: str, keys: set, which: str, shift: str) -> tuple[float, float]:
        """Keyboard arcade drive with a stick-like ramp: keys jump 0 <-> 100% at once, which a driver's thumb
        doesn't (slamming to zero locks the wheels and the weapon gyro turns the skid, e.g. Apollo at 60%).
        keyRamp / keyTurnRamp = seconds for 0 -> full; 0 = instant. Called once per record period (REC_DT)."""
        st = self.kb[slot]
        for i, (target, ramp) in enumerate(zip(keyboard_axes(keys, which, shift),
                                                (self.P["keyRamp"], self.P["keyTurnRamp"]))):
            if ramp <= 0:
                st[i] = target
            else:
                lim = REC_DT / ramp
                st[i] += max(-lim, min(lim, target - st[i]))
        return C.mix_speed_turn(st[0], st[1])

    def pad_or_keys(self, slot: str, keys: set, which: str, shift: str) -> tuple[float, float]:
        """A controller on this slot wins; else the (ramped) keyboard. The ramp picks up from the pad's command."""
        p = self.pad_command(slot)
        if p is not None:
            self.kb[slot] = [(p[0] + p[1]) / 2, (p[1] - p[0]) / 2]
            return p
        return self.key_drive(slot, keys, which, shift)

    def pad_command(self, slot: str):
        """(left, right) from a controller on this slot, (0, 0) if it went quiet, None if there is none."""
        p = self.pad.get(slot)
        if p is None:
            return None
        if time.monotonic() - p[2] > self.PAD_TIMEOUT:
            if time.monotonic() - p[2] > 5.0:
                self.pad[slot] = None            # unplugged / panel closed: hand back to the keyboard
                return None
            return 0.0, 0.0                      # failsafe: stop, like a receiver losing signal
        return p[0], p[1]

    REMOTE_STALE = 0.6   # s without a guest key update -> that guest's keys count as released (failsafe, like the pad)
    REMOTE_GONE = 5.0    # s -> the guest has left: P2's keyboard goes back to the host

    def set_remote_keys(self, pid: str, keys):
        self.remote[pid] = ({str(k).lower() for k in keys}, time.monotonic())

    def remote_keys(self) -> set | None:
        """Keys held by online guests (union over their pages), or None when no guest is connected."""
        now, out = time.monotonic(), None
        for pid, (k, t) in list(self.remote.items()):
            if now - t > self.REMOTE_GONE:
                del self.remote[pid]
                continue
            out = out if out is not None else set()
            if now - t <= self.REMOTE_STALE:
                out |= k
        return out

    def pvp(self) -> bool:
        """Both robots on this keyboard (WASD vs arrows). Not with an online guest: they drive P2 from their own keys."""
        return self.P["mode"] == "manual" and self.P["opp"] == "keyboard" and self._remote_keys is None

    def _apply_ctrl(self):
        d, a = self.data, self.act
        d.ctrl[a["h_drive_l"]], d.ctrl[a["h_drive_r"]] = self.cmd["left"], self.cmd["right"]
        d.ctrl[a["o_drive_l"]], d.ctrl[a["o_drive_r"]] = self.opp_cmd
        d.ctrl[a["h_weapon"]] = M.weapon_u(self.hspec, self.P["hWpn"])
        d.ctrl[a["o_weapon"]] = M.weapon_u(self.ospec, self.P["oWpn"]) if M.has_weapon(self.ospec) else 0.0
        for sl in ("h", "o"):
            if self.is_arm[sl]:
                d.ctrl[a[f"{sl}_weapon"]] = self.arm_u(sl)
        for sl, spec in (("h", self.hspec), ("o", self.ospec)):
            d.ctrl[a[f"{sl}_flywheel"]] = M.weapon_u(spec, self.P[f"{sl}Fly"], "flywheel") if M.has_flywheel(spec) else 0.0
            if self.P["dmg"] and self.damage.ko[sl]:     # knocked out: dead in the water
                for k in ("drive_l", "drive_r", "weapon", "flywheel"):
                    d.ctrl[a[f"{sl}_{k}"]] = 0.0

    def gyro_cancel(self, sl, S) -> float | None:
        """Share of the weapon's angular momentum the counter-rotating flywheel cancels (None: no flywheel)."""
        Iw, If = self.I_spin[sl]
        spec = self.hspec if sl == "h" else self.ospec
        if not M.has_flywheel(spec) or S["wpn"] * Iw < 1e-6:
            return None
        return If * S["fly"] / (Iw * S["wpn"])

    SPIN_FINE = 50.0       # rad/s (~500 rpm): a weapon slower than this doesn't need the fine step
    FINE_MARGIN = 0.05     # m of slack beyond the tooth circle (the decision holds for a 1 ms record period)

    def _spinner_in_reach(self) -> bool:
        """True if a spinning weapon's tooth circle comes within FINE_MARGIN of the other robot's collision
        geoms (their bounding spheres: conservative). Fast teeth need the 0.1 ms step to catch edges
        instead of passing through them; pushing, lifting and arm contact don't."""
        d = self.data
        for sl, (j, tip, wdof) in self._spin.items():
            if abs(float(d.qvel[wdof])) < self.SPIN_FINE:
                continue
            g = self._cgeoms["o" if sl == "h" else "h"]
            gap = np.linalg.norm(d.geom_xpos[g] - d.xanchor[j], axis=1) - self.model.geom_rbound[g]
            if float(gap.min()) < tip + self.FINE_MARGIN:
                return True
        return False

    def step(self, secs: float):
        """Advance the simulation by `secs` of sim time (in 1 ms record periods)."""
        m, d, P = self.model, self.data, self.P
        self.apply_live()
        self._remote_keys = self.remote_keys() if self.remote else None
        for _ in range(max(1, int(round(secs / REC_DT)))):
            if self.next_ctrl < self.t - 0.5:
                self.next_ctrl = self.t
            if self.t >= self.next_ctrl:
                self.next_ctrl += 1.0 / P["fps"]
                self._control_tick()
            if P["mode"] == "manual":       # you drive our robot: controller, else WASD (+ arrows unless the opponent is also on keys)
                l, r = self.pad_or_keys("h", self.keys, "wasd" if self.pvp() else "both",
                                        "shiftleft" if self.pvp() else "shift")
                self.cmd = {"left": l, "right": r, "speed": (l + r) / 2, "turn": (r - l) / 2}
            elif P["mode"] in SCRIPTS:      # a scripted behaviour drives our robot, aiming at the opponent
                l, r = self.brain_h.command(P["mode"], self.t, self.O, self.H, self._sample_other, self.keys)
                if self.inverted["h"]:
                    l, r = self.invert_lr(l, r)
                self.cmd = {"left": l, "right": r, "speed": (l + r) / 2, "turn": (r - l) / 2}
            if P["opp"] == "keyboard":       # an online guest's keys, else this keyboard's arrows (PVP) or all of it
                rk = self._remote_keys
                self.opp_cmd = self.pad_or_keys("o", self.keys if rk is None else rk,
                                                "arrows" if self.pvp() else "both",
                                                "shiftright" if self.pvp() else "shift")
            elif P["opp"] in AI_MODES:
                if self.ram_o is None:
                    self._make_ai_o()
                self.opp_cmd = (self.ocmd["left"], self.ocmd["right"])
            else:
                self.opp_cmd = self.brain.command(P["opp"], self.t, self.H, self.O, self.sample_at, self.keys)
                if self.inverted["o"]:       # scripted opponents stand in for competent drivers: they drive inverted too
                    self.opp_cmd = self.invert_lr(*self.opp_cmd)
            self._apply_ctrl()
            dist = math.hypot(d.xpos[self.hid][0] - d.xpos[self.oid][0], d.xpos[self.hid][1] - d.xpos[self.oid][1])
            self.near = dist < P["nearDist"] * M.FT and (not P["fineSpin"] or self._spinner_in_reach())
            dt = (P["dtNear"] if self.near else P["dtFar"]) / 1000.0
            m.opt.timestep = dt
            n = max(1, int(round(REC_DT / dt)))
            if self.near:
                for _k in range(n):
                    self._qv_pre = d.qvel.copy()
                    T.step(m, d, self.tires)
                    self.t += dt
                    self._check_hits()
                    self._check_bites()
            else:
                self._qv_pre = None
                T.step(m, d, self.tires, n)
                self.t += n * dt
                self._check_hits()
                self._check_bites()
            self._record()
            self._track_energy()
            st = self.stats[P["mode"]]
            st["time"] += n * dt
            up, oup = self.H["up"] < 0, self.O["up"] < 0
            if up and not self.flipped:
                st["flips"] += 1
            if oup and not self.oflipped:
                st["oflips"] += 1
            self.flipped, self.oflipped = up, oup
            if 0 < self.pending_reset <= self.t:
                self.reset_round()

    # ------------------------------------------------------------------ UI snapshot
    def snapshot(self) -> dict:
        H, O = self.H, self.O
        r = self.ram
        rpm = 60 / (2 * math.pi)
        return {
            "t": self.t, "roundT": self.t - self.round_start, "near": self.near,
            "H": {k: H[k] for k in ("x", "y", "th", "up", "roll")} | {"v": H["v"] / C.PXFT, "w": H["w"] / DEG, "rpm": H["wpn"] * rpm, "lift": H["z"] * 1000,
                                                                     "flyRpm": H["fly"] * rpm if M.has_flywheel(self.hspec) else None, "cancel": self.gyro_cancel("h", H),
                                                                     "arm": math.degrees(float(self.data.qpos[self.wqadr["h"]])) if self.is_arm["h"] else None},
            "O": {k: O[k] for k in ("x", "y", "th", "up", "roll")} | {"v": O["v"] / C.PXFT, "w": O["w"] / DEG, "rpm": O["wpn"] * rpm, "lift": O["z"] * 1000,
                                                                     "flyRpm": O["fly"] * rpm if M.has_flywheel(self.ospec) else None, "cancel": self.gyro_cancel("o", O),
                                                                     "arm": math.degrees(float(self.data.qpos[self.wqadr["o"]])) if self.is_arm["o"] else None},
            "bots": self.bots, "dbg": dict(r.dbg), "state": r.state, "cmd": self.cmd, "mode": self.P["mode"],
            "opp": self.P["opp"], "oppCmd": {"left": self.opp_cmd[0], "right": self.opp_cmd[1]},
            "ai": {"h": self.P["mode"] in AI_MODES, "o": self.ram_o is not None and self.P["opp"] in AI_MODES},
            "dbgO": dict(self.ram_o.dbg) if self.ram_o is not None else {}, "stateO": self.ram_o.state if self.ram_o is not None else "",
            "inv": {sl: self.inverted[sl] and self._drives_inverted(sl) for sl in ("h", "o")},
            "events": self.events, "stats": self.stats,
            "cal": {"speed": self.P["calSpeed"], "spin": self.P["calSpin"], "o": self.ocal},
            "dmg": self.damage.snapshot() if self.P["dmg"] else None,
            "roundEvents": self.round_events, "roundOver": self.round_over, "pvp": self.pvp(),
            "guest": self.remote_keys() is not None,
            "pad": {k: v is not None and time.monotonic() - v[2] <= self.PAD_TIMEOUT for k, v in self.pad.items()},
            "modelVersion": self.model_version, "arenaFt": 2 * ARENA_HALF / M.FT,
            "floor": "/floor/" + M.ARENAS[self.P["arena"]]["texture"],
            "geom": {"px": PX_PER_M, "H": self._draw_geom(self.hspec), "O": self._draw_geom(self.ospec)},
        }

    @staticmethod
    def _draw_geom(spec):
        """Top-down outline for the 2D canvas, in metres in the body frame (+x forward, +y left)."""
        cam, hl, hw = M.footprint(spec)
        w = spec.get("weapon", {})
        return {"camOff": cam, "foot": [spec["footprint"]["x"][0], spec["footprint"]["x"][1], hw],
                "wedge": bool(spec["collision"]["wedge_hulls"]), "name": spec["name"], "outline": M.outline(spec),
                "weapon": None if not M.has_weapon(spec) else {"x": w["axle"][0], "r": w["tip_r"], "hw": w["half_width"],
                                                               "type": w["type"], "sign": w.get("sign_y"), "travel": (w.get("slider_deg") or [0, 0])[1]},
                "wheels": [[wh["pos"][0], wh["pos"][1], wh["radius"], wh["half_width"]] for wh in spec["wheels"]]}
