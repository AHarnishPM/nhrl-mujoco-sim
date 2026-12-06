"""Weapon bite and hit damage, layered on MuJoCo's contacts.

Why: a spinner's tooth moves 6-15 mm per 0.1 ms physics step (Benny ~61 m/s, Apollo ~150 m/s at the tip),
so it can't catch an armour edge the way a real tooth does. MuJoCo's soft contact resolves the overlap
gently, and measured on the stock scenarios only ~3-8% of the energy a weapon loses in a hit reached the
target as motion; the rest disappeared in the contact. Real spinners hand a big share of it over and
launch the target.

Bite: each time a tooth comes round (time per tooth T = 2*pi / (omega * teeth)) while the weapon touches
the other robot, the tooth's bite depth is
    bite = radial closing speed * T
the speed at which the target's contact point moves into the weapon's circle (toward the axle, in the
weapon's plane), relative to the attacker's chassis, taken before the physics step that found the contact
(that step's soft contact has already shoved the target).
A bite under `biteMin` skims: MuJoCo's contact handles it as before (grinding, glancing blows). Otherwise
the tooth catches with engagement f = (bite - biteMin) / (biteFull - biteMin), capped at 1, and gets
one impulse at the contact point, along the tooth's velocity relative to the target:
    lambda = biteK * f * lambda_plastic,   lambda_plastic = |v_rel| / (t' G M^-1 G' t)
where G = J_weapon(p) - J_target(p), so lambda_plastic is the impulse that would stop the tooth relative to
the target. It's applied to both bodies through the full generalised inertia (qvel += M^-1 G' t lambda),
so the weapon slows, the target is thrown along the tooth's path (up and back for a vertical spinner),
and the attacker recoils through its weapon axle; momentum is conserved exactly. A catch replaces the soft
contact for that strike: velocities go back to the start of the step before the impulse, and the weapon's
contacts are switched off for 0.6 T so the soft contact doesn't also chew on it.
The energy the impulse removes from the system,
    E = lambda * |v_rel| - lambda^2 / 2 * (t' G M^-1 G' t),
is what went into the hit (deformation, damage); it drives the damage model.

Damage: every catch's E is charged to what the tooth hit:
    body           E                 -> robot hit points
    wedge / fork   E * dmgWedge      -> robot hit points (armour deflects)
    wheel (tire)   E                 -> that wheel's hit points; at zero the wheel is gone (no grip)
    weapon         nothing           (weapons work until they break; breaking isn't modelled)
At zero hit points the robot is knocked out: no drive or weapon power. Hit points: robot.json "hp_j" if
given, else 600 J for a 3 lb and 6000 J for a 12 lb robot, times `hpMul`. These are estimates, not
measurements; the bite share `biteK` and the bite depths are estimates too.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from . import model as M

CLASS_HP = {"3lb": 600.0, "12lb": 6000.0}     # J of absorbed hit energy to a KO (estimate; scaled by hpMul)


class Bite:
    SIDE = {"h": 1, "o": 2}

    def __init__(self, sim):
        m = sim.model
        self.sim, self.m = sim, m
        self.jp = np.zeros((3, m.nv))
        self.jr = np.zeros((3, m.nv))
        self.jq = np.zeros((3, m.nv))
        self.slots = {}
        for sl, spec, wg, wdof, root in (("h", sim.hspec, sim.h_wgeoms, sim.h_wdof, sim.hid),
                                         ("o", sim.ospec, sim.o_wgeoms, sim.o_wdof, sim.oid)):
            if not M.has_weapon(spec) or M.is_arm(spec) or not wg:
                continue
            g = np.array(sorted(wg), dtype=int)
            self.slots[sl] = {"jnt": m.joint(f"{sl}_wpn_j").id, "geoms": g, "ct": m.geom_contype[g].copy(), "ca": m.geom_conaffinity[g].copy(),
                              "wdof": wdof, "root": root, "teeth": max(1, int(spec["weapon"].get("teeth", 2))),
                              "until": -1.0, "next": -1.0, "off": False}

    def reset(self):
        for s in self.slots.values():
            self._enable(s)
            s["until"] = s["next"] = -1.0

    def _enable(self, s):
        if s["off"]:
            self.m.geom_contype[s["geoms"]] = s["ct"]
            self.m.geom_conaffinity[s["geoms"]] = s["ca"]
            s["off"] = False

    def _disable(self, s, until):
        self.m.geom_contype[s["geoms"]] = 0
        self.m.geom_conaffinity[s["geoms"]] = 0
        s["off"], s["until"] = True, until

    def restore(self, t: float):
        """Switch a weapon's contacts back on once its post-catch window is over."""
        for s in self.slots.values():
            if s["off"] and t >= s["until"]:
                self._enable(s)

    def check(self, t: float, P: dict, qv_pre) -> list[dict]:
        """Look for a tooth strike on the other robot; apply the bite impulses. Returns the catches."""
        self.restore(t)
        d = self.sim.data
        n = d.ncon
        if n == 0 or not self.slots:
            return []
        g = d.contact.geom[:n]
        side, wpn = self.sim._side[g], self.sim._wpn[g]
        out = []
        for sl, s in self.slots.items():
            if s["off"] or t < s["next"]:
                continue
            me = self.SIDE[sl]
            a0 = wpn[:, 0] & (side[:, 0] == me) & (side[:, 1] == 3 - me)
            a1 = wpn[:, 1] & (side[:, 1] == me) & (side[:, 0] == 3 - me)
            idx = np.flatnonzero(a0 | a1)
            if idx.size == 0:
                continue
            i = int(idx[np.argmin(d.contact.dist[idx])])        # deepest contact
            ev = self._strike(sl, s, i, bool(a0[i]), t, P, qv_pre)
            if ev:
                out.append(ev)
                qv_pre = None              # a second catch this step builds on the first one's velocities
        return out

    def _strike(self, sl, s, i, first, t, P, qv_pre):
        m, d = self.m, self.sim.data
        qv = d.qvel
        q0 = qv_pre if qv_pre is not None else qv.copy()
        omega = abs(float(q0[s["wdof"]]))
        if omega < 50.0:                                         # ~500 rpm: a stopped or crawling weapon doesn't bite
            s["next"] = t + 0.01
            return None
        T = 2 * math.pi / (omega * s["teeth"])
        s["next"] = t + T
        c = d.contact
        gw, gt = (int(c.geom[i, 0]), int(c.geom[i, 1])) if first else (int(c.geom[i, 1]), int(c.geom[i, 0]))
        p = c.pos[i].copy()
        nrm = c.frame[i, :3].copy() * (1.0 if first else -1.0)   # weapon -> target
        bw, bt = int(m.geom_bodyid[gw]), int(m.geom_bodyid[gt])
        mujoco.mj_jac(m, d, self.jq, self.jr, p, bt)
        mujoco.mj_jac(m, d, self.jp, self.jr, p, s["root"])
        ax = d.xaxis[s["jnt"]]
        r = p - d.xanchor[s["jnt"]]
        r -= (r @ ax) * ax                                       # axle -> contact, in the weapon's plane
        rn = float(np.linalg.norm(r))
        if rn < 1e-4:
            return None
        closing = float((r / rn) @ ((self.jp - self.jq) @ q0))    # target moving into the tooth circle
        bite = max(0.0, closing) * T
        lo, hi = P["biteMin"] / 1000.0, max(P["biteFull"], P["biteMin"] + 0.1) / 1000.0
        f = min(1.0, (bite - lo) / (hi - lo))
        if f <= 0.0:
            return None
        mujoco.mj_jac(m, d, self.jp, self.jr, p, bw)
        G = self.jp - self.jq
        vrel = G @ q0
        vt = float(np.linalg.norm(vrel))
        if vt < 1e-3:
            return None
        tdir = vrel / vt
        if float(tdir @ nrm) <= 0.0:                             # tooth moving away from the surface: no catch
            return None
        Jt = (tdir @ G).reshape(1, -1)
        x = np.zeros_like(Jt)
        mujoco.mj_solveM(m, d, x, Jt)
        w = (Jt @ x.T).item()
        if w <= 0.0:
            return None
        lam = P["biteK"] * f * vt / w
        w0 = omega
        qv[:] = q0 - lam * x[0]
        E = lam * vt - 0.5 * lam * lam * w
        self._disable(s, t + 0.6 * T)
        return {"att": sl, "tgt": "o" if sl == "h" else "h", "geom": gt, "bite": bite * 1000.0, "f": f, "E": E,
                "imp": lam, "pos": p, "rpm_drop": 1.0 - abs(float(qv[s["wdof"]])) / w0, "closing": closing}


class Damage:
    def __init__(self, sim):
        self.sim = sim
        m = sim.model
        names = [m.geom(g).name or "" for g in range(m.ngeom)]
        tires = sim.tires
        self.wheel_of = {}                                       # tire geom -> (slot, wheel name, tires index)
        for g, k in tires.slot.items():
            self.wheel_of[g] = (names[g][0], names[g][4:], k)
        self.wheels = {sl: sorted({w for (s, w, _) in self.wheel_of.values() if s == sl}) for sl in ("h", "o")}
        self.repair()

    def hp_max(self, sl):
        spec = self.sim.hspec if sl == "h" else self.sim.ospec
        return float(spec.get("hp_j", CLASS_HP.get(spec["class"], 6000.0))) * self.sim.P["hpMul"]

    def repair(self):
        self.hp = {sl: self.hp_max(sl) for sl in ("h", "o")}
        self.whp = {sl: {w: self.hp_max(sl) * self.sim.P["wheelHP"] for w in self.wheels[sl]} for sl in ("h", "o")}
        self.ko = {"h": False, "o": False}
        self.sim.tires.mu_scale[:] = 1.0

    def hit(self, tgt: str, geom: int, E: float) -> tuple[float, list[str]]:
        """Charge a catch's energy to what it hit. Returns (damage charged, effects: 'wheel <name>', 'KO')."""
        if self.ko[tgt]:
            return 0.0, []
        part = int(self.sim._part[geom])
        effects = []
        if geom in self.wheel_of:
            _, wname, k = self.wheel_of[geom]
            if self.whp[tgt][wname] <= 0.0:
                return 0.0, []
            self.whp[tgt][wname] -= E
            if self.whp[tgt][wname] <= 0.0:
                self.whp[tgt][wname] = 0.0
                self.sim.tires.mu_scale[[kk for (s, w, kk) in self.wheel_of.values() if s == tgt and w == wname]] = 0.0
                effects.append(f"wheel {wname}")
            return E, effects
        if part == 2:                                            # weapon: no weapon damage modelled
            return 0.0, []
        dmg = E * (self.sim.P["dmgWedge"] if part == 1 else 1.0)
        self.hp[tgt] -= dmg
        if self.hp[tgt] <= 0.0:
            self.hp[tgt] = 0.0
            self.ko[tgt] = True
            effects.append("KO")
        return dmg, effects

    def snapshot(self):
        return {sl: {"hp": self.hp[sl], "max": self.hp_max(sl), "ko": self.ko[sl],
                     "wheels": {w: round(v / max(self.hp_max(sl) * self.sim.P["wheelHP"], 1e-9), 3) for w, v in self.whp[sl].items()}}
                for sl in ("h", "o")}
