"""Optional compiled (Numba) version of the per-step tire friction in tires.Tires.update.

Same equations, same order of operations as the Python version, so results are identical (checked bit for bit);
it only removes the Python overhead, which made the tire model cost about as much as mj_step itself.
Used when numba is installed (requirements-fast.txt); otherwise tires.py falls back to plain Python.
Set NHRL_NO_JIT=1 to force the Python path.
"""
import math
import os

import numpy as np

AVAILABLE = False
if not os.environ.get("NHRL_NO_JIT"):
    try:
        from numba import njit
        AVAILABLE = True
    except Exception:              # not installed, or a numba / numpy version mismatch
        AVAILABLE = False

# kint columns: wheel body, chassis (root) body, wheel hinge dof, cleat (0/1), chassis free-joint first dof
# kflt columns: inverse effective mass rolling, axle direction, rubber mu, grip multiplier (damage)
# prm: creep, kslip, cleat peak long, peak lat, slide long, slide lat, break v, break slip


def _tire_forces(geom, efc_address, efc_force, pos, qvel, xpos, xmat, xipos, xf,
                 floor, slot_of, kint, kflt, prm, dt, acc):
    nt = kint.shape[0]
    for k in range(nt):
        acc[k, 0] = 0.0; acc[k, 1] = 0.0; acc[k, 2] = 0.0; acc[k, 3] = 0.0
        b = kint[k, 0]
        for j in range(6):
            xf[b, j] = 0.0
    # merge the rim contacts of each tire into one patch (load-weighted position), in contact order
    for i in range(geom.shape[0]):
        if geom[i, 0] != floor:
            continue
        k = slot_of[geom[i, 1]]
        if k < 0:
            continue
        N = efc_force[efc_address[i]]
        if N <= 0.0:
            continue
        acc[k, 0] += N; acc[k, 1] += N * pos[i, 0]; acc[k, 2] += N * pos[i, 1]; acc[k, 3] += N * pos[i, 2]
    creep, kslip, clong, clat = prm[0], prm[1], prm[2], prm[3]
    slong, slat, bv, bs = prm[4], prm[5], prm[6], prm[7]
    for k in range(nt):
        N = acc[k, 0]
        if N <= 0.0:
            continue
        b, r, wd, va = kint[k, 0], kint[k, 1], kint[k, 2], kint[k, 4]
        nper = 0
        for q in range(nt):
            if kint[q, 1] == r and acc[q, 0] > 0.0:
                nper += 1
        px = acc[k, 1] / N; py = acc[k, 2] / N; pz = acc[k, 3] / N
        a0 = qvel[va + 3]; a1 = qvel[va + 4]; a2 = qvel[va + 5]
        w0 = xmat[r, 0] * a0 + xmat[r, 1] * a1 + xmat[r, 2] * a2
        w1 = xmat[r, 3] * a0 + xmat[r, 4] * a1 + xmat[r, 5] * a2
        w2 = xmat[r, 6] * a0 + xmat[r, 7] * a1 + xmat[r, 8] * a2
        v0 = qvel[va]; v1 = qvel[va + 1]
        ax = xmat[r, 1]; ay = xmat[r, 4]; az = xmat[r, 7]       # axle = chassis y axis (wheel hinge axis)
        fn = math.sqrt(ay * ay + ax * ax)                          # rolling direction on the floor = axle x z
        if fn < 1e-6:
            continue                                             # wheel lying flat
        fx = ay / fn; fy = -ax / fn
        lx = -fy; ly = fx
        ww = qvel[wd]
        rx = px - xpos[r, 0]; ry = py - xpos[r, 1]; rz = pz - xpos[r, 2]
        sx = px - xpos[b, 0]; sy = py - xpos[b, 1]; sz = pz - xpos[b, 2]
        vx = v0 + w1 * rz - w2 * ry + ww * (ay * sz - az * sy)
        vy = v1 + w2 * rx - w0 * rz + ww * (az * sx - ax * sz)
        vl = vx * fx + vy * fy
        vt = vx * lx + vy * ly
        cx = xpos[b, 0] - xpos[r, 0]; cy = xpos[b, 1] - xpos[r, 1]; cz = xpos[b, 2] - xpos[r, 2]
        vroll = abs((v0 + w1 * cz - w2 * cy) * fx + (v1 + w2 * cx - w0 * cz) * fy)
        if kint[k, 3]:
            vb = bv if bv > bs * vroll else bs * vroll           # teeth tear out past this slip speed
            f = math.exp(-(vl * vl + vt * vt) / (vb * vb))
            mu = slong + (clong - slong) * f
            mut = slat + (clat - slat) * f
        else:
            mu = kflt[k, 2]
            mut = mu
        ms = kflt[k, 3]
        if ms != 1.0:
            mu = mu * ms
            mut = mut * ms
        eps = creep if creep > kslip * vroll else kslip * vroll
        s = N / math.sqrt(vl * vl + vt * vt + eps * eps)
        cl = s * mu; ct = s * mut                                # secant friction "damping" (N per m/s)
        # backward-Euler: stable at any stiffness; x2 margin for wheels sharing one chassis
        Fl = -cl * vl / (1.0 + 2.0 * cl * dt * kflt[k, 0])
        Ft = -ct * vt / (1.0 + 2.0 * ct * dt * kflt[k, 1] * nper)
        Fx = Fl * fx + Ft * lx; Fy = Fl * fy + Ft * ly
        dx = px - xipos[b, 0]; dy = py - xipos[b, 1]; dz = pz - xipos[b, 2]
        xf[b, 0] = Fx; xf[b, 1] = Fy; xf[b, 2] = 0.0
        xf[b, 3] = -dz * Fy; xf[b, 4] = dz * Fx; xf[b, 5] = dx * Fy - dy * Fx


def version() -> str:
    try:
        import numba
        return numba.__version__
    except Exception:
        return "-"


tire_forces = None
if AVAILABLE:
    # no fastmath: keep IEEE results identical to the Python version. cache=True keeps the compiled code in
    # __pycache__ (first run ~1 s to compile); without a writable source tree (frozen app) compile in memory instead.
    for _cache in (True, False):
        try:
            tire_forces = njit(cache=_cache, nogil=True, fastmath=False)(_tire_forces)
            break
        except Exception:
            tire_forces = None
    AVAILABLE = tire_forces is not None
