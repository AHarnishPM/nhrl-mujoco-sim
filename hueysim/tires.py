"""Tire-floor friction computed outside MuJoCo's contact solver.

Why: MuJoCo's convex contact model pushes sliding contacts apart (normal force spikes ~50x weight
for one step, then ~10 ms airborne), so any skidding wheel chattered and driven wheels spun up in
the air. That cost sideways grip whenever a robot drove and slid at once ("icy" floor).

How: tire-floor contacts are normal-only (condim 1, explicit pairs in model.build_xml). After each
mj_step this applies, per tire, a regularised Coulomb force opposing the contact-point slip:
    F = -N * (mu * v_long, mu_lat * v_lat) / sqrt(v_long^2 + v_lat^2 + eps^2)
  - eps = max(creep, slip * wheel ground speed):
      creep  static-creep scale when parked (m/s)
      slip   tire compliance: grip saturates near slip angle atan(slip) / slip ratio `slip`
  - Applied backward-Euler (F / (1 + c dt / m_eff), c = dF/dv secant, m_eff at the patch), so a stiff
    stick phase stays stable for light wheels and load spikes.
  - Rubber wheels use the robot's TireMu both ways (flat: no peak / sliding drop).
  - Cleated wheels (robot.json wheel "tread": "cleat": titanium tooth plates proud of the tread) grip by
    teeth set into the wood while slip is small, then skate once they tear out:
        mu = slide + (peak - slide) * exp(-(v_slip / v_break)^2),  v_break = max(cleatBreakV, cleatBreakSlip * vroll)
    Peak: cleatMuLong (rolling) / cleatMuLat (sideways), teeth set in the wood: above rubber. Sliding:
    cleatSlideLong (wheelspin: tooth faces keep striking fresh wood) / cleatSlideLat (teeth plough and
    scratch through the paint and wood, tearing out chunks: the team sees this wherever they drive), so
    sliding keeps most of the grip. All estimates, not measurements.
The force is applied with a one-step lag (0.1-0.2 ms) through xfrc_applied on the wheel body.

Walker feet (robot.json "walker": Nardo's track-spike plates on the treads, geoms "{p}_f_<tread><i>") get the same
treatment as a cleated tire without a wheel: cleat-model friction (teeth set in the wood while the foot is planted, then
mostly-sliding grip) against the foot's own ground-frame velocity, applied to the tread body.

Floor sliders (robot.json "sliders": Mommy Issues' front domes) are the same idea without a wheel: a sphere on
the chassis meets the floor through a normal-only pair, and this applies F = -N * sliderMu * v / sqrt(v^2 + creep^2)
against the contact point's sliding velocity, on the chassis body.
"""
import math

import mujoco
import numpy as np

from . import tires_jit


class Tires:
    def __init__(self, m, spec_by_prefix: dict, P: dict):
        self.m = m
        names = [m.geom(g).name or "" for g in range(m.ngeom)]
        self.floor = m.geom("floor").id
        tg = [g for g, n in enumerate(names) if n[1:4] == "_t_"]
        self.is_tire = np.zeros(m.ngeom, bool)
        self.is_tire[tg] = True
        self.slot = {}                      # tire geom -> index into the per-tire arrays
        self.wbody, self.root, self.vadr, self.wdof, self.cleat = [], [], [], [], []
        free = {m.jnt_bodyid[j]: m.jnt_dofadr[j] for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE}
        hinge = {m.jnt_bodyid[j]: m.jnt_dofadr[j] for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE}
        for g in tg:
            b = int(m.geom_bodyid[g]); r = int(m.body_rootid[b])
            spec = spec_by_prefix[names[g][0]]
            wname = names[g][4:]
            w = next(x for x in spec["wheels"] if x["name"] == wname)
            self.slot[g] = len(self.wbody)
            self.wbody.append(b); self.root.append(r); self.vadr.append(int(free[r])); self.wdof.append(int(hinge[b]))
            self.cleat.append(w.get("tread", "rubber") == "cleat")
        self.tg = tg
        self.wb_arr = np.array(self.wbody, dtype=int)
        # per-tire floats for the compiled kernel: minv long, minv lat, rubber mu, grip multiplier
        self._kflt = np.ones((len(tg), 4))
        self.mu_scale = self._kflt[:, 3]   # per-tire grip multiplier: 0 = wheel destroyed (damage.py writes it in place)
        # walker feet: box geoms "{p}_f_<tread><i>" on translating tread bodies
        self.fg = [g for g, n in enumerate(names) if n[1:4] == "_f_"]
        self.is_foot = np.zeros(m.ngeom, bool)
        self.is_foot[self.fg] = True
        self.fbody = {g: int(m.geom_bodyid[g]) for g in self.fg}
        self.froot = {g: int(m.body_rootid[self.fbody[g]]) for g in self.fg}
        self.fvadr = {g: int(free[self.froot[g]]) for g in self.fg}
        self.fb_list = sorted(set(self.fbody.values()))
        # floor sliders: sphere geoms on the chassis ("{p}_s_<name>")
        self.sg = [g for g, n in enumerate(names) if n[1:4] == "_s_"]
        self.is_slider = np.zeros(m.ngeom, bool)
        self.is_slider[self.sg] = True
        self.sroot = {g: int(m.body_rootid[m.geom_bodyid[g]]) for g in self.sg}
        self.svadr = {g: int(free[self.sroot[g]]) for g in self.sg}
        self.sb_arr = np.array(sorted(set(self.sroot.values())), dtype=int)
        # inverse effective mass at each contact patch, along the rolling and axle directions (spawn pose)
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        self.minv = []
        for g, b, r in zip(tg, self.wbody, self.root):
            R = d.xmat[r].reshape(3, 3)
            p = d.xpos[b] - np.array([0.0, 0.0, m.geom_size[g][0]])
            mujoco.mj_jac(m, d, jp, jr, p, b)
            mi = []
            for e in (R[:, 0], R[:, 1]):
                Je = (e @ jp).reshape(1, -1)
                x = np.zeros_like(Je)
                mujoco.mj_solveM(m, d, x, Je)
                mi.append((Je @ x.T).item())
            self.minv.append(mi)
        self.fminv = {}                     # feet: inverse effective mass at the foot face (mean of x / y)
        for g in self.fg:
            b, r = self.fbody[g], self.froot[g]
            p0 = d.geom_xpos[g] - np.array([0.0, 0.0, m.geom_size[g][2]])
            mujoco.mj_jac(m, d, jp, jr, p0, b)
            R = d.xmat[r].reshape(3, 3)
            mi = []
            for e in (R[:, 0], R[:, 1]):
                Je = (e @ jp).reshape(1, -1)
                x = np.zeros_like(Je)
                mujoco.mj_solveM(m, d, x, Je)
                mi.append((Je @ x.T).item())
            self.fminv[g] = sum(mi) / 2
        self.sminv = {}                     # sliders: inverse effective mass at the dome bottom (mean of x / y)
        for g in self.sg:
            r = self.sroot[g]
            p = d.geom_xpos[g] - np.array([0.0, 0.0, m.geom_size[g][0]])
            mujoco.mj_jac(m, d, jp, jr, p, r)
            mi = []
            for e in (np.array([1.0, 0, 0]), np.array([0, 1.0, 0])):
                Je = (e @ jp).reshape(1, -1)
                x = np.zeros_like(Je)
                mujoco.mj_solveM(m, d, x, Je)
                mi.append((Je @ x.T).item())
            self.sminv[g] = sum(mi) / 2
        # Per-step lookups as plain Python values (update() runs after every mj_step: numpy indexing and numpy-scalar
        # arithmetic cost ~10x a Python float op there, and used to make the tire model cost more than mj_step itself)
        self.slot_of = [-1] * m.ngeom                  # geom -> tire index, -1 if not a tire
        for g, k in self.slot.items():
            self.slot_of[g] = k
        self._k = [(b, r, wd, cl, mi[0], mi[1]) for b, r, wd, cl, mi in zip(self.wbody, self.root, self.wdof, self.cleat, self.minv)]
        self._rvadr = {r: va for r, va in zip(self.root, self.vadr)}     # chassis -> its free joint's first dof
        # contiguous runs of wheel bodies: xfrc_applied rows are written with slice assignment
        runs, k0 = [], 0
        for k in range(1, len(self.wbody) + 1):
            if k == len(self.wbody) or self.wbody[k] != self.wbody[k - 1] + 1:
                runs.append((self.wbody[k0], self.wbody[k - 1] + 1, k0, k))
                k0 = k
        self._runs = runs
        self._zero = [[0.0] * 6 for _ in self.wbody]
        # the same tables as arrays, for the compiled kernel (tires_jit)
        self.jit = tires_jit.AVAILABLE and bool(tg)
        self._slot_arr = np.array(self.slot_of, dtype=np.int32)
        self._kint = np.array([[b, r, wd, int(cl), va] for b, r, wd, cl, va
                               in zip(self.wbody, self.root, self.wdof, self.cleat, self.vadr)], dtype=np.int64).reshape(-1, 5)
        if tg:
            self._kflt[:, :2] = self.minv
        self._acc = np.zeros((len(tg), 4))
        self._prm = np.zeros(8)
        self.set_params(P)

    def set_params(self, P: dict):
        self.creep = float(P.get("tireCreep", 0.002))
        self.kslip = float(P.get("tireSlip", 0.08))
        self.cleat_long = float(P.get("cleatMuLong", 1.3))
        self.cleat_lat = float(P.get("cleatMuLat", 1.2))
        self.cleat_slide_long = float(P.get("cleatSlideLong", 1.1))
        self.cleat_slide_lat = float(P.get("cleatSlideLat", 0.85))
        self.cleat_break_v = float(P.get("cleatBreakV", 0.03))
        self.cleat_break_slip = float(P.get("cleatBreakSlip", 0.15))
        self.slider_mu = float(P.get("sliderMu", 0.25))
        # rubber tire mu (Sim.apply_live writes the TireMu sliders into geom_friction, then calls this)
        self.mu_rubber = self.m.geom_friction[self.tg, 0].tolist() if self.tg else []
        if self.tg:
            self._kflt[:, 2] = self.mu_rubber
        self._prm[:] = (self.creep, self.kslip, self.cleat_long, self.cleat_lat, self.cleat_slide_long, self.cleat_slide_lat,
                        self.cleat_break_v, self.cleat_break_slip)

    def _write(self, xf, out):
        for b0, b1, k0, k1 in self._runs:
            xf[b0:b1] = out[k0:k1]

    def update(self, d, dt: float):
        """Set the tire friction forces for the next step from this step's contacts."""
        xf = d.xfrc_applied
        n = d.ncon
        if self.sg:
            self._sliders(d, dt, n)
        if self.fg:
            self._feet(d, dt, n)
        if not self.tg:
            return
        if self.jit:
            C = d.contact
            try:
                tires_jit.tire_forces(C.geom, C.efc_address, d.efc_force, C.pos, d.qvel, d.xpos, d.xmat, d.xipos, xf,
                                      self.floor, self._slot_arr, self._kint, self._kflt, self._prm, dt, self._acc)
                return
            except Exception as e:             # compile / typing failure: use the Python version from now on
                print(f"tires: compiled tire model unavailable ({type(e).__name__}: {e}); using Python", flush=True)
                tires_jit.AVAILABLE = self.jit = False
        if n == 0:
            self._write(xf, self._zero)
            return
        C = d.contact
        floor, slot_of = self.floor, self.slot_of
        hit = [(i, slot_of[g1]) for i, (g0, g1) in enumerate(C.geom.tolist()) if g0 == floor and slot_of[g1] >= 0]
        if not hit:
            self._write(xf, self._zero)
            return
        ea = C.efc_address.tolist()
        ef = d.efc_force.tolist()
        pos = C.pos.tolist()
        # merge the rim contacts of each tire into one patch (load-weighted position)
        acc = {}
        for i, k in hit:
            N = ef[ea[i]]
            if N <= 0.0:
                continue
            p = pos[i]
            a = acc.get(k)
            if a is None:
                acc[k] = [N, N * p[0], N * p[1], N * p[2]]
            else:
                a[0] += N; a[1] += N * p[0]; a[2] += N * p[1]; a[3] += N * p[2]
        if not acc:
            self._write(xf, self._zero)
            return
        out = [[0.0] * 6 for _ in self.wbody]
        KK = self._k
        nper = {}
        for k in acc:
            r = KK[k][1]
            nper[r] = nper.get(r, 0) + 1
        qv = d.qvel.tolist(); xpos = d.xpos.tolist(); xipos = d.xipos.tolist()
        xmat = d.xmat
        cache = {}
        for r in nper:                                    # chassis velocity + angular velocity in the world frame
            va = self._rvadr[r]
            v6 = qv[va:va + 6]
            R = xmat[r].tolist()
            w = (R[0] * v6[3] + R[1] * v6[4] + R[2] * v6[5],
                 R[3] * v6[3] + R[4] * v6[4] + R[5] * v6[5],
                 R[6] * v6[3] + R[7] * v6[4] + R[8] * v6[5])
            cache[r] = (v6, R, xpos[r], w)
        mur, msc = self.mu_rubber, self.mu_scale.tolist()
        creep, kslip, clong, clat = self.creep, self.kslip, self.cleat_long, self.cleat_lat
        slong, slat, bv, bs = self.cleat_slide_long, self.cleat_slide_lat, self.cleat_break_v, self.cleat_break_slip
        for k, (N, px, py, pz) in acc.items():
            b, r, wd, cleat, mil, mit = KK[k]
            px /= N; py /= N; pz /= N
            v6, R, o, w = cache[r]
            c = xpos[b]
            ax, ay, az = R[1], R[4], R[7]                 # axle = chassis y axis (wheel hinge axis)
            fn = math.sqrt(ay * ay + ax * ax)               # rolling direction on the floor = axle x z
            if fn < 1e-6:
                continue                                  # wheel lying flat
            fx, fy = ay / fn, -ax / fn
            lx, ly = -fy, fx
            ww = qv[wd]
            rx, ry, rz = px - o[0], py - o[1], pz - o[2]
            sx, sy, sz = px - c[0], py - c[1], pz - c[2]
            vx = v6[0] + w[1] * rz - w[2] * ry + ww * (ay * sz - az * sy)
            vy = v6[1] + w[2] * rx - w[0] * rz + ww * (az * sx - ax * sz)
            vl = vx * fx + vy * fy
            vt = vx * lx + vy * ly
            cx, cy, cz = c[0] - o[0], c[1] - o[1], c[2] - o[2]
            vroll = abs((v6[0] + w[1] * cz - w[2] * cy) * fx + (v6[1] + w[2] * cx - w[0] * cz) * fy)
            if cleat:
                vb = bv if bv > bs * vroll else bs * vroll      # teeth tear out past this slip speed
                f = math.exp(-(vl * vl + vt * vt) / (vb * vb))
                mu, mut = slong + (clong - slong) * f, slat + (clat - slat) * f
            else:
                mu = mut = mur[k]
            ms = msc[k]
            if ms != 1.0:
                mu, mut = mu * ms, mut * ms
            eps = creep if creep > kslip * vroll else kslip * vroll
            s = N / math.sqrt(vl * vl + vt * vt + eps * eps)
            cl, ct = s * mu, s * mut                      # secant friction "damping" (N per m/s)
            # backward-Euler: stable at any stiffness; x2 margin for wheels sharing one chassis
            Fl = -cl * vl / (1.0 + 2.0 * cl * dt * mil)
            Ft = -ct * vt / (1.0 + 2.0 * ct * dt * mit * nper[r])
            Fx, Fy = Fl * fx + Ft * lx, Fl * fy + Ft * ly
            ci = xipos[b]
            dx, dy, dz = px - ci[0], py - ci[1], pz - ci[2]
            out[k] = [Fx, Fy, 0.0, -dz * Fy, dz * Fx, dx * Fy - dy * Fx]
        self._write(xf, out)


    def _feet(self, d, dt: float, n: int):
        """Cleat-model friction for the walker feet, on their tread bodies (one patch per foot, one-step lag)."""
        out = {b: [0.0] * 6 for b in self.fb_list}
        if n:
            C = d.contact
            geom = C.geom[:n]
            sel = np.flatnonzero((geom[:, 0] == self.floor) & self.is_foot[geom[:, 1]])
            acc = {}
            for i in sel.tolist():
                N = float(d.efc_force[C.efc_address[i]])
                if N <= 0.0:
                    continue
                g, p = int(geom[i, 1]), C.pos[i]
                a = acc.get(g)
                if a is None:
                    acc[g] = [N, N * p[0], N * p[1], N * p[2]]
                else:
                    a[0] += N; a[1] += N * p[0]; a[2] += N * p[1]; a[3] += N * p[2]
            if acc:
                nper = {}
                for g in acc:
                    nper[self.froot[g]] = nper.get(self.froot[g], 0) + 1
                res = np.zeros(6)
                mu_pk, mu_sl = 0.5 * (self.cleat_long + self.cleat_lat), 0.5 * (self.cleat_slide_long + self.cleat_slide_lat)
                for g, (N, px, py, pz) in acc.items():
                    px /= N; py /= N; pz /= N
                    b, r = self.fbody[g], self.froot[g]
                    mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, b, res, 0)
                    ci = d.xipos[b]
                    dx, dy, dz = px - ci[0], py - ci[1], pz - ci[2]
                    vx = float(res[3] + res[1] * dz - res[2] * dy)          # v + w x r, only the x/y parts are needed
                    vy = float(res[4] + res[2] * dx - res[0] * dz)
                    va = self.fvadr[g]
                    vref = math.hypot(float(d.qvel[va]), float(d.qvel[va + 1]))
                    vs2 = vx * vx + vy * vy
                    vb = max(self.cleat_break_v, self.cleat_break_slip * vref)
                    f = math.exp(-vs2 / (vb * vb))
                    mu = mu_sl + (mu_pk - mu_sl) * f
                    eps = max(self.creep, self.kslip * vref)
                    c = N * mu / math.sqrt(vs2 + eps * eps)
                    k = 1.0 / (1.0 + 2.0 * c * dt * self.fminv[g] * nper[r])
                    Fx, Fy = -c * vx * k, -c * vy * k
                    o = out[b]
                    o[0] += Fx; o[1] += Fy
                    o[3] += -dz * Fy; o[4] += dz * Fx; o[5] += dx * Fy - dy * Fx
        xf = d.xfrc_applied
        for b, o in out.items():
            xf[b] = o

    def _sliders(self, d, dt: float, n: int):
        """Coulomb friction for the floor sliders, on their chassis (same lag and backward-Euler as the tires)."""
        out = {r: [0.0] * 6 for r in self.sb_arr.tolist()}
        if n:
            C = d.contact
            geom = C.geom[:n]
            sel = np.flatnonzero((geom[:, 0] == self.floor) & self.is_slider[geom[:, 1]])
            for i in sel.tolist():
                g = int(geom[i, 1])
                N = float(d.efc_force[C.efc_address[i]])
                if N <= 0.0:
                    continue
                r, va = self.sroot[g], self.svadr[g]
                R = d.xmat[r].tolist()                          # plain floats: np.cross on 3-vectors costs ~20 us
                v0, v1, v2, a0, a1, a2 = d.qvel[va:va + 6].tolist()
                wx = R[0] * a0 + R[1] * a1 + R[2] * a2          # angular velocity, body -> world
                wy = R[3] * a0 + R[4] * a1 + R[5] * a2
                wz = R[6] * a0 + R[7] * a1 + R[8] * a2
                px, py, pz = C.pos[i].tolist()
                ox, oy, oz = d.xpos[r].tolist()
                rx, ry, rz = px - ox, py - oy, pz - oz
                vx = v0 + wy * rz - wz * ry                     # v + w x r (x, y)
                vy = v1 + wz * rx - wx * rz
                c = N * self.slider_mu / math.sqrt(vx * vx + vy * vy + self.creep * self.creep)
                k = 1.0 / (1.0 + 2.0 * c * dt * self.sminv[g] * len(self.sg))
                Fx, Fy = -c * vx * k, -c * vy * k
                cx, cy, cz = d.xipos[r].tolist()
                dx, dy, dz = px - cx, py - cy, pz - cz
                o = out[r]
                o[0] += Fx; o[1] += Fy
                o[3] += -dz * Fy; o[4] += dz * Fx; o[5] += dx * Fy - dy * Fx     # (p - com) x F, Fz = 0
        for r, o in out.items():
            d.xfrc_applied[r] = o


def step(m, d, tires, nstep: int = 1):
    """mj_step with the tire model; use this everywhere the sim advances."""
    if tires is None:
        mujoco.mj_step(m, d, nstep=nstep)
        return
    dt = m.opt.timestep
    for _ in range(nstep):
        mujoco.mj_step(m, d)
        tires.update(d, dt)
