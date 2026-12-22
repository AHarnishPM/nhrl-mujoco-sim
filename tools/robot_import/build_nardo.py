#!/usr/bin/env python3
"""Build Nardo (CRC Sportsman subteam: 18 lb-class cleated "shuffler" walker with a 4-bar lifter) from the
team's Fusion STEP of the 2025 revamp, fork config.

    python tools/robot_import/build_nardo.py "/path/to/Final Assembly.step"

Needs `pip install -r requirements-tools.txt` plus `cascadio`. Shares helpers with build_benny.py.
Output: models/meshes/nardo_fork/*.stl + models/robots/nardo_fork/robot.json.

CAD frame (mm): x = lateral (+x = port = robot left), y = rearward (forward is -y), z = up. Treads: 4 per side, each
on an eccentric cam on a rear (driven) and a front (unpowered) shaft. Body frame: +x forward, +y left, +z up,
origin on the floor under the mid-point between the two shafts, centred left/right:
    X = -(y - Y0), Y = x - XC, Z = z - ZG      (ZG: the lowest tread foot in the CAD pose, shaft angle 0)

What the model needs from the CAD (all measured here, printed when run):
  * shaft axes, cam eccentricity (from the nylon bearings pressed into the treads), per-tread phase;
  * the tread solids (UHMW), the track-spike feet (CAD "Rubber feet", 66 x 10 x 2 mm plates, 4 per tread on the
    w/o-protrusion treads; the protrusion treads' feet are missing in the export, so the same four are added);
  * the lifter: crank B (rear), coupler C (hooked arm), rocker D (front), their pivots, and the pose.

Fixes to the export:
  * the two 3/8 in aluminum medial "side walls" (BOM) are empty nodes in the STEP: rebuilt as slabs;
  * the driven axle pulley + face-mount collar are drawn on the port rear shaft only: mirrored to starboard;
  * the battery is drawn outside the robot (red box): moved into the rear bay under the top plate (Aaron);
  * the fork config only (wedges are a separate set in the real robot); old/duplicate parts are dropped.

The lifter is built in its STOWED pose (crank 70 deg, where the coupler is parallel to the top plate); the CAD is
at 95 deg. A 20 deg crank sweep (to 90 deg) lifts the hook ~1 in (the report's lift height).
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import numpy as np
import trimesh
import fast_simplification as fs
from scipy.spatial import ConvexHull, cKDTree

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from build_benny import has, closed_volume, volume_cc, mesh_inertia, shift, load_parts, colour_name, PALETTE   # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
ID = "nardo_fork"
OUT_MESH = ROOT / "models" / "meshes" / ID
OUT_SPEC = ROOT / "models" / "robots" / ID
LB = 453.59237

# ------------------------------------------------------------------ facts
XC, Y0 = 31.5, 77.9                       # lateral centre line, mid-point between the shafts (CAD mm)
SHAFT_Z = 16.0
SHAFT_Y = {"rear": 128.7, "front": 27.1}  # fitted to the shaft solids
TARGET_LB = 17.591 - 1.94                 # Spring 2024 BOM total minus the wedges (1.94 lb): fork config
FOOT_DENS = 2.70                          # track spikes: aluminum assumed (Aaron: unsure; steel 7.85 adds ~0.46 lb and overshoots the BOM total)
FOOT_SIZE = (66.0, 10.0, 2.0)             # CAD "Rubber feet": y, x, z (mm)
DENS = {"hdpe": 0.95, "uhmw": 0.94, "al": 2.70, "steel": 7.85, "nylon": 1.14}
# BOM weights (g) where the BOM lists them (per part)
BOM_G = {"Top Plate:1": 7.433 * 28.3495, "Back Plate:1": 5.7 * 28.3495, "Front Plate Final": 2.867 * 28.3495,
         "Outer Wall:1": 5.533 * 28.3495, "Inner wall": 5.4 * 28.3495, "base:1 / base:1": 11.333 * 28.3495,
         "Cam:": 0.119 * 28.3495, "Driven Axle Pulley:1": 0.374 * 28.3495, "Drive Motor Pulley:1": 0.179 * 28.3495,
         "Back Drive Shaft": 1.073 * 28.3495, "Front Drive Shaft": 0.713 * 28.3495,
         "Chassis Corner Nut Strips": 2.18, "94868A192": 8.4, "93070A105": 1.8, "Face-Mount Shaft Collar:1": 34.33,
         "Light Duty Dry-Running Nylon Sleeve Bearing": 0.74, "Nylon Tread": 1.4, "PTFE": 0.25,
         "Walker Outer Wall Spacer": 0.5}
GEARMOTOR_G, DRIVE_MOTOR_G, GEARBOX_G = 378.0, 146.0, 6.5 * 28.3495
BATTERY_G = 236.0
ELECTRONICS_G = 2 * 40.0 + 20.0 + 8.0 + 25.0 + 60.0          # 2 drive ESCs, lifter ESC, receiver, switch, wiring
BATTERY_POS = (XC, 178.0, 25.5)                            # CAD mm: rear bay, top flush under the top plate (z 48)
HARDWARE = ("Screw", "Nut", "Washer", "Standoff", "Threaded Rod", "Shim", "Spacer", "SSCSW", "Collar")

# lifter pivots (CAD mm, (y, z)): fixed crank pivot A, fixed rocker pivot PD, crank pin CB, rocker/coupler pin CD
A_PT, PD_PT, CB0, CD0 = np.array([138.0, 31.0]), np.array([0.0, 12.0]), np.array([133.0, 84.0]), np.array([32.0, 95.0])
ALPHA0 = math.degrees(math.atan2(CB0[1] - A_PT[1], CB0[0] - A_PT[0]))
ALPHA_STOW = 70.0
ALPHA_UP = 150.0     # top of the lift: the front bar (rocker) stands vertical (Aaron). It peaks at 90.1 deg near 153 deg and swings back past that
GEAR_T = (30, 40)                         # weapon motor gear -> shaft gear (FFT of the tooth profile)

PAL = {k: v for k, v in PALETTE.items()}


def Rmat():
    return np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])


class Frame:
    def __init__(self, zg):
        self.zg, self.R = zg, Rmat()

    def __call__(self, v):                                    # CAD mm -> body m
        v = np.asarray(v, float)
        out = np.stack([-(v[..., 1] - Y0), v[..., 0] - XC, v[..., 2] - self.zg], -1)
        return out * 1e-3

    def vec(self, v):                                         # direction / offset, no translation (m)
        v = np.asarray(v, float)
        return np.stack([-v[..., 1], v[..., 0], v[..., 2]], -1) * 1e-3

    def inertia(self, I):                                     # g mm^2 -> kg m^2 in the body axes
        return self.R @ I @ self.R.T * 1e-9


# ------------------------------------------------------------------ lifter kinematics
def solve_linkage(alpha_deg, tip=None):
    """Crank pin CB, coupler/rocker pin CD for a crank angle (deg from rearward, toward up), CAD branch."""
    b = np.linalg.norm(CB0 - A_PT)
    c = np.linalg.norm(CB0 - CD0)
    d = np.linalg.norm(CD0 - PD_PT)
    a = math.radians(alpha_deg)
    cb = A_PT + b * np.array([math.cos(a), math.sin(a)])
    dd = np.linalg.norm(cb - PD_PT)
    k = (d * d - c * c + dd * dd) / (2 * dd)
    h = math.sqrt(max(d * d - k * k, 0.0))
    u = (cb - PD_PT) / dd
    n = np.array([-u[1], u[0]])
    cds = [PD_PT + k * u + h * n, PD_PT + k * u - h * n]
    cd = min(cds, key=lambda q: np.linalg.norm(q - CD0))
    return cb, cd


def rot2(p, c, ang):
    """Rotate 2D point(s) p about c by ang (rad)."""
    ca, sa = math.cos(ang), math.sin(ang)
    q = np.asarray(p, float) - c
    return np.stack([ca * q[..., 0] - sa * q[..., 1], sa * q[..., 0] + ca * q[..., 1]], -1) + c


def transform_yz(mesh, fn):
    v = mesh.vertices.copy()
    v[:, 1:3] = fn(v[:, 1:3])
    return trimesh.Trimesh(v, mesh.faces.copy(), process=False)


# ------------------------------------------------------------------ main
def main(step):
    np.random.seed(0)
    parts = load_parts(step)
    print(f"{len(parts)} CAD bodies")
    path = lambda p: p["path"]
    drop = ("[OLD]", "Jig", "Undriven Shaft Collar", "Weapon Top Shaft:1_1")
    parts = [p for p in parts if not any(k in path(p) for k in drop)]
    feet_cad = [p for p in parts if "Rubber feet" in path(p)]
    parts = [p for p in parts if "Rubber feet" not in path(p)]

    # the driven axle pulley + collar are drawn on the port side only (the starboard motor pulley is there): mirror them
    combo = [p for p in parts if "Driven Axle Pulley Collar Combo" in path(p)]
    assert combo and all(p["mesh"].bounds[0][0] > XC for p in combo), "pulley combo no longer port-only: drop the mirroring"
    for p in combo:
        v = p["mesh"].vertices.copy(); v[:, 0] = 2 * XC - v[:, 0]
        parts.append({**p, "path": path(p) + " (mirrored)", "mesh": trimesh.Trimesh(v, p["mesh"].faces[:, ::-1].copy(), process=False)})

    # ---------------------------------------------------------------- walker: treads, shafts, cams
    def side_of(p):
        s = path(p)
        if "Starboard Walker Assembly" in s:
            return "r"
        if "Port Walker Assembly" in s:
            return "l"
        return None

    treads = [p for p in parts if side_of(p) and "Tread (" in path(p)]
    assert len(treads) == 8, len(treads)
    for p in treads:
        b = p["mesh"].bounds
        p["side"], p["xc"], p["protr"] = side_of(p), 0.5 * (b[0][0] + b[1][0]), "(with protrusion)" in path(p)
    per_side = {}
    for p in treads:
        per_side.setdefault(p["side"], []).append(p)
    for s, ps in per_side.items():
        ps.sort(key=lambda p: -p["xc"] if s == "l" else p["xc"])        # inboard (near the chassis) -> outboard? keep x order
        ps.sort(key=lambda p: p["xc"])
        for k, p in enumerate(ps):
            p["idx"] = f"{s}{k}"
    shafts = {}
    for p in parts:
        s = side_of(p)
        if not s:
            continue
        if "Back Drive Shaft" in path(p) or "Front Drive Shaft" in path(p):
            shafts[(s, "rear" if "Back" in path(p) else "front")] = p
    for key, p in shafts.items():
        v = p["mesh"].vertices[:, 1:3]
        A = np.c_[2 * v[:, 0], 2 * v[:, 1], np.ones(len(v))]
        sol = np.linalg.lstsq(A, (v ** 2).sum(1), rcond=None)[0]
        p["axis_yz"] = sol[:2]
    for k in SHAFT_Y:
        got = [shafts[(s, k)]["axis_yz"] for s in "lr"]
        assert all(abs(g[0] - SHAFT_Y[k]) < 0.6 and abs(g[1] - SHAFT_Z) < 0.6 for g in got), (k, got)

    def tread_of_x(x, s):
        return min(per_side[s], key=lambda t: abs(t["xc"] - x))

    # nylon bearings press into the treads: their eccentric centre gives each tread's pin offset
    for p in parts:
        if side_of(p) and "Nylon Tread" in path(p):
            b = p["mesh"].bounds
            t = tread_of_x(0.5 * (b[0][0] + b[1][0]), side_of(p))
            v = p["mesh"].vertices[:, 1:3]
            A = np.c_[2 * v[:, 0], 2 * v[:, 1], np.ones(len(v))]
            c = np.linalg.lstsq(A, (v ** 2).sum(1), rcond=None)[0][:2]
            kind = "rear" if c[0] > 78 else "front"
            t.setdefault("bearing", {})[kind] = (p, c)
            p["owner"] = t["idx"]
    ecc = []
    for t in treads:
        for kind in ("rear", "front"):
            p, c = t["bearing"][kind]
            sh = np.array([SHAFT_Y[kind], SHAFT_Z])
            t.setdefault("off", {})[kind] = c - sh
        off = t["off"]["rear"]
        assert np.allclose(off, t["off"]["front"], atol=0.5), (t["idx"], t["off"])   # parallelogram: same phase both ends
        ecc.append(float(np.hypot(*off)))
    E = float(np.mean(ecc))
    print("cam eccentricity (mm):", np.round(ecc, 2), "-> mean", round(E, 2))
    for s in "lr":
        print("  side", s, [(t["idx"], "P" if t["protr"] else "-", np.round(t["off"]["rear"], 1).tolist()) for t in per_side[s]])
    for p in parts:
        if "Cam:" in path(p) and side_of(p):
            b = p["mesh"].bounds
            kind = "rear" if 0.5 * (b[0][1] + b[1][1]) > 78 else "front"
            p["group"] = ("shaft", side_of(p), kind)
    for key, p in shafts.items():
        p["group"] = ("shaft", key[0], key[1])
    for p in parts:                                           # driven pulley assembly sits on the rear shaft of its side
        if "Driven Axle Pulley Collar Combo" in path(p) or "Driven Axle Pulley" in path(p) or "Rear Drive Axle Collar" in path(p):
            b = p["mesh"].bounds
            p["group"] = ("shaft", "l" if 0.5 * (b[0][0] + b[1][0]) > XC else "r", "rear")
    for t in treads:
        t["group"] = ("tread", t["idx"])
        t["mass_g"] = volume_cc(t["mesh"]) * DENS["uhmw"]
    for p in parts:
        if "owner" in p:
            p["group"] = ("tread", p["owner"])

    # ---------------------------------------------------------------- lifter groups
    bars = {"B": [p for p in parts if "Lifter Bar Rear (B)" in path(p)], "C": [p for p in parts if "Bar C" in path(p)],
            "D": [p for p in parts if "Lifter Bar Front (D)" in path(p)]}
    assert [len(v) for v in bars.values()] == [2, 2, 2], bars.keys()
    for k, ps in bars.items():
        for p in ps:
            p["group"] = ("lift", k)
    trees = {k: cKDTree(np.vstack([p["mesh"].vertices for p in ps])) for k, ps in bars.items()}
    for p in parts:
        if "group" in p:
            continue
        s = path(p)
        if "[NEW] Weapon Assembly" in s and "Front Bottom Shaft" not in s:
            c = p["mesh"].bounds.mean(0)
            p["group"] = ("lift", min(trees, key=lambda k: trees[k].query(c)[0]))
        elif any(k in s for k in ("Weapon Driven Shaft", "Weapon Shaft Gear", "Weapon Face-Mount Shaft Collar:1_1")):
            p["group"] = ("lift", "B")
        elif "Weapon Support Shaft Collar:3_1" in s:
            p["group"] = ("lift", "B")
        else:
            p["group"] = ("chassis",)

    # ---------------------------------------------------------------- rebuilt / moved parts
    def box(x0, x1, y0, y1, z0, z1):
        return trimesh.creation.box(extents=[x1 - x0, y1 - y0, z1 - z0],
                                    transform=trimesh.transformations.translation_matrix([(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]))
    top = next(p for p in parts if "Top Plate:1" in path(p) and "Top Plate (1)" in path(p))
    base = next(p for p in parts if "base:1 / base:1" in path(p))
    tb, bb = top["mesh"].bounds, base["mesh"].bounds
    for nm, (x0, x1) in (("port", (XC + 111.0, XC + 120.5)), ("starboard", (XC - 120.5, XC - 111.0))):
        assert abs((XC + 120.5) - tb[1][0]) < 1.5, (tb, XC)
        m = box(x0, x1, bb[0][1], bb[1][1], bb[1][2], tb[0][2])
        parts.append({"path": f"Side Wall (rebuilt, {nm})", "mesh": m, "rgb": PAL["metal"][:3], "group": ("chassis",),
                      "mass_g": 12.467 * 28.3495})
    batt = next(p for p in parts if "Battery:1" in path(p))
    c0 = batt["mesh"].bounds.mean(0)
    batt["mesh"] = trimesh.Trimesh(batt["mesh"].vertices + (np.array(BATTERY_POS) - c0), batt["mesh"].faces, process=False)
    batt["mass_g"] = BATTERY_G
    print("battery moved to CAD", np.round(batt["mesh"].bounds, 0).tolist())

    # feet: 4 per tread (2 bottom, 2 top), same positions relative to the rear pin on every tread
    pin = {t["idx"]: np.array([t["xc"], SHAFT_Y["rear"] + t["off"]["rear"][0], SHAFT_Z + t["off"]["rear"][1]]) for t in treads}
    ref = next(t for t in per_side["l"] if not t["protr"])
    mine = [p for p in feet_cad if side_of(p) == "l" and tread_of_x(p["mesh"].bounds.mean(0)[0], "l") is ref]
    assert len(mine) == 4, len(mine)
    feet_local = []
    for p in mine:
        b = p["mesh"].bounds
        feet_local.append(0.5 * (b[0] + b[1]) - pin[ref["idx"]])
        sz = b[1] - b[0]
        assert abs(sz[1] - FOOT_SIZE[0]) < 1.0 and abs(sz[0] - FOOT_SIZE[1]) < 1.0 and abs(sz[2] - FOOT_SIZE[2]) < 0.5, sz
    feet_local = [np.array([0.0, f[1], f[2]]) for f in feet_local]
    print("feet (pin-relative y, z):", [tuple(np.round(f[1:], 1)) for f in feet_local])

    # ---------------------------------------------------------------- frame (ground = lowest foot at shaft angle 0)

    # ---------------------------------------------------------------- ground and frame
    fz_bot = min(f[2] for f in feet_local) - FOOT_SIZE[2] / 2
    zg = min(v[2] for v in pin.values()) + fz_bot            # lowest foot face at shaft angle 0
    F = Frame(zg)
    print(f"ground line z = {zg:.2f} mm (CAD); pins span z {min(v[2] for v in pin.values()):.1f}..{max(v[2] for v in pin.values()):.1f}")

    # ---------------------------------------------------------------- lifter to the stowed pose
    cb1, cd1 = solve_linkage(ALPHA_STOW)
    cb0c, cd0c = solve_linkage(ALPHA0)
    assert np.allclose(cb0c, CB0, atol=1e-6) and np.allclose(cd0c, CD0, atol=0.05), (cb0c, cd0c)
    dB = math.radians(ALPHA_STOW - ALPHA0)
    ang = lambda v: math.atan2(v[1], v[0])
    dD = ang(cd1 - PD_PT) - ang(CD0 - PD_PT)
    dC = ang(cd1 - cb1) - ang(CD0 - CB0)
    pose = {"B": lambda q: rot2(q, A_PT, dB),
            "D": lambda q: rot2(q, PD_PT, dD),
            "C": lambda q: rot2(q, CB0, dC) + (cb1 - CB0)}
    for p in parts:
        if p["group"][0] == "lift":
            p["mesh"] = transform_yz(p["mesh"], pose[p["group"][1]])
    # check the closure: rocker pin and coupler pin coincide in the stowed pose
    assert np.allclose(pose["D"](CD0), cd1, atol=0.05) and np.allclose(pose["C"](CD0), cd1, atol=0.05)
    assert np.allclose(pose["C"](CB0), cb1, atol=0.05) and np.allclose(pose["B"](CB0), cb1, atol=0.05)
    tip0 = np.array([-179.1, 31.5])
    tip = lambda a: (lambda cb, cd: cd + rot2(tip0, CD0, 0) * 0)(*solve_linkage(a))   # placeholder (replaced below)
    def tip_at(alpha):
        cb, cd = solve_linkage(alpha)
        r0 = np.array(tip0) - CD0
        a0 = ang(CD0 - CB0)
        a1 = ang(cd - cb)
        return cd + rot2(r0 + CD0, CD0, a1 - a0) - CD0
    print(f"hook tip height: stowed {tip_at(ALPHA_STOW)[1] - zg:.1f} mm, raised {tip_at(ALPHA_UP)[1] - zg:.1f} mm above the floor "
          f"(rise {tip_at(ALPHA_UP)[1] - tip_at(ALPHA_STOW)[1]:.1f} mm)")

    # ---------------------------------------------------------------- masses (g)
    fixed_inst = {}
    for p in parts:
        s = path(p)
        if "mass_g" in p:
            continue
        if "Weapon Motor:1" in s and "UPDATED" in s:
            p["mass_g"] = GEARMOTOR_G
            continue
        if "Drivetrain Motor:1" in s or "DRIVETRAIN GEARBOX" in s:
            key = ("motor" if "Drivetrain Motor:1" in s else "gbox", s.split("Motor-Gearbox Assembly")[0])
            fixed_inst.setdefault(key, []).append(p)
            continue
        hit = next((v for k, v in BOM_G.items() if k in s), None)
        if hit is not None:
            p["mass_g"] = hit
            continue
        if any(k in s for k in ("Weapon Shaft Gear", "Weapon Motor Gear", "Weapon Driven Shaft", "Top Shaft", "Bottom Shaft")):
            d = DENS["steel"]
        elif any(k in s for k in HARDWARE):
            d = DENS["steel"]
        else:
            d = DENS["al"]
        p["mass_g"] = volume_cc(p["mesh"]) * d
    for (kind, _), members in fixed_inst.items():
        vs = [volume_cc(q["mesh"]) for q in members]
        for q, v in zip(members, vs):
            q["mass_g"] = (DRIVE_MOTOR_G if kind == "motor" else GEARBOX_G) * v / sum(vs)
    # per-part BOM weights apply to each instance already; a couple of lumps for the electronics the CAD lacks
    lump = {"mass_g": ELECTRONICS_G, "pos": np.array([XC, 150.0, 4.0])}

    def props(ps, extra=()):
        items = [(p["mass_g"], *mesh_inertia(p["mesh"], p["mass_g"])) for p in ps] + list(extra)
        M = sum(m for m, _, _ in items)
        com = sum(m * c for m, c, _ in items) / M
        I = sum(shift(Ii, m, c - com) for m, c, Ii in items)
        return M, com, I

    # feet (steel spikes): 4 per tread, boxes of FOOT_SIZE at the pin-relative positions
    foot_g = FOOT_SIZE[0] * FOOT_SIZE[1] * FOOT_SIZE[2] / 1000 * FOOT_DENS
    foot_inertia = foot_g * np.diag([FOOT_SIZE[1] ** 2 + FOOT_SIZE[2] ** 2, FOOT_SIZE[0] ** 2 + FOOT_SIZE[2] ** 2,
                                     FOOT_SIZE[0] ** 2 + FOOT_SIZE[1] ** 2]) / 12            # CAD axes: x lateral, y long, z
    foot_items = lambda t: [(foot_g, pin[t["idx"]] + f, foot_inertia) for f in feet_local]

    groups = {}
    for p in parts:
        groups.setdefault(p["group"], []).append(p)
    chassis_parts = groups[("chassis",)]
    mc, comc, Ic = props(chassis_parts, [(lump["mass_g"], lump["pos"], np.zeros((3, 3)))])
    tread_props = {t["idx"]: props(groups[("tread", t["idx"])], foot_items(t)) for t in treads}
    shaft_props = {k: props(groups[("shaft",) + k]) for k in (("l", "rear"), ("l", "front"), ("r", "rear"), ("r", "front"))}
    lift_props = {k: props(groups[("lift", k)]) for k in "BCD"}
    mt = sum(v[0] for v in tread_props.values())
    msh = sum(v[0] for v in shaft_props.values())
    ml = sum(v[0] for v in lift_props.values())
    total = mc + mt + msh + ml
    print(f"chassis {mc:.0f} g (incl. {ELECTRONICS_G:.0f} g electronics lump), treads {mt:.0f} g ({mt / 8:.0f} each, feet {foot_g:.1f} g each),"
          f" shafts {msh:.0f} g, lifter {ml:.0f} g (B {lift_props['B'][0]:.0f}, C {lift_props['C'][0]:.0f}, D {lift_props['D'][0]:.0f})")
    print(f"TOTAL {total:.0f} g = {total / LB:.2f} lb   (target {TARGET_LB:.2f} lb = {TARGET_LB * LB:.0f} g)")
    gap = TARGET_LB * LB - total
    if gap > 0:       # BOM weight the CAD does not account for (wiring, ESC mounts, adhesives, fasteners): chassis lump
        mc, comc, Ic = props(chassis_parts, [(lump["mass_g"] + gap, lump["pos"], np.zeros((3, 3)))])
        total = mc + mt + msh + ml
        print(f"  + {gap:.0f} g unaccounted BOM weight as a lump in the electronics bay -> chassis {mc:.0f} g, total {total / LB:.2f} lb")
    else:
        print(f"  CAD is {-gap:.0f} g OVER the target: not scaled (reported only)")
    com_all = (mc * comc + sum(v[0] * v[1] for v in tread_props.values()) + sum(v[0] * v[1] for v in shaft_props.values())
               + sum(v[0] * v[1] for v in lift_props.values())) / total
    print("overall COM (body, mm): ", (F(com_all) * 1000).round(1), " (x fwd, y left, z up)")

    # ---------------------------------------------------------------- meshes
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()
    PAL2 = dict(PAL)
    PAL2["red"] = [0.62, 0.07, 0.05, 1]
    PAL2["orange"] = [0.9, 0.6, 0.2, 1]
    keys = {"black": (0.09, 0.09, 0.10), "dark": (0.25, 0.25, 0.25), "metal": (0.63, 0.63, 0.63), "white": (0.92, 0.92, 0.91),
            "motor": (0.80, 0.82, 0.85), "red": (0.55, 0.04, 0.02), "orange": (0.9, 0.6, 0.2), "gold": (0.78, 0.56, 0.09),
            "dark2": (0.35, 0.35, 0.35)}

    # Paint (Aaron, from the wedge-config photo): blue plates, the top and the side walls fade from black at the rear to blue at the front,
    # white UHMW (treads, walls), bare aluminum lifter arms and forks.
    GRAD_N, GRAD_Y = 16, (-32.0, 214.0)               # bands along the robot (CAD y: front -32 ... rear 214)
    BLACK, BLUE = np.array([0.035, 0.035, 0.06]), np.array([0.05, 0.20, 0.78])
    for k in range(GRAD_N):
        f = ((k + 0.5) / GRAD_N)                      # 0 front ... 1 rear
        PAL2[f"g{k}"] = [*(BLUE + (BLACK - BLUE) * f ** 0.9).round(3).tolist(), 1]
    PAL2["blue"] = [0.05, 0.20, 0.78, 1]
    PAL2["navy"] = [0.03, 0.07, 0.30, 1]

    def colour(p):
        pa = path(p)
        if "Top Plate" in pa or "Side Wall (rebuilt" in pa or "Outer Wall" in pa:
            return "grad"
        if "Front Plate" in pa or "Back Plate" in pa:
            return "blue"
        if "Base plate" in pa:
            return "navy"
        if "Lifter Top Arm" in pa or "Fork:" in pa:
            return "metal"
        c = np.asarray(p["rgb"])[:3]
        best = min(keys, key=lambda k: np.linalg.norm(np.array(keys[k]) - c))
        return "dark" if best == "dark2" else best

    exterior = ("Plate", "Wall", "Fork", "Bar", "Tread", "Battery", "Cam", "Pulley", "Side Wall", "Gear")
    internal = ("Stator", "Magnet", "BRG", "Mount", "Fluxring", "Endbell", "GEARBOX", "Weapon Motor", "Rotor", "Shaft")

    def simplified(p):
        m = p["mesh"]; f = len(m.faces); diag = float(np.linalg.norm(m.extents))
        if diag < 4.0:
            return None
        n = (min(f, 6000) if has(p, exterior) else min(f, 800) if has(p, internal) else min(f, max(60, int(3 * diag))))
        if n >= f:
            return m
        try:
            v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_reduction=1 - n / f)
            return trimesh.Trimesh(v, ff, process=False)
        except Exception:
            return m

    def export(ps, prefix, origin_cad, extra_meshes=()):
        """Visual STLs per colour, in the body frame of `origin_cad` (the body's origin, CAD mm)."""
        by_col = {}
        for p in ps:
            m = simplified(p)
            if m is not None and len(m.faces):
                if colour(p) == "grad":
                    edges = np.linspace(GRAD_Y[0], GRAD_Y[1], GRAD_N + 1)
                    for k in range(GRAD_N):
                        band = m
                        if k > 0:
                            band = trimesh.intersections.slice_mesh_plane(band, [0, 1, 0], [0, edges[k], 0], cap=False)
                        if k < GRAD_N - 1 and band is not None and len(band.faces):
                            band = trimesh.intersections.slice_mesh_plane(band, [0, -1, 0], [0, edges[k + 1], 0], cap=False)
                        if band is not None and len(band.faces):
                            by_col.setdefault(f"g{k}", []).append(band)
                else:
                    by_col.setdefault(colour(p), []).append(m)
        for col, m in extra_meshes:
            by_col.setdefault(col, []).append(m)
        out, nf = [], 0
        o = F(np.asarray(origin_cad, float))
        for col, ms in sorted(by_col.items()):
            m = trimesh.util.concatenate(ms)
            if len(m.faces) > 120000:                              # MuJoCo's STL limit is 200k faces per mesh
                v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_reduction=1 - 120000 / len(m.faces))
                m = trimesh.Trimesh(v, ff, process=False)
            m = trimesh.Trimesh(F(m.vertices) - o, m.faces, process=False)
            fname = f"{prefix}_{col}.stl"
            m.export(OUT_MESH / fname)
            out.append({"mesh": fname, "rgba": PAL2[col]})
            nf += len(m.faces)
            print(f"    {fname}: {len(m.faces)} faces")
        return out, nf

    body_vis, nb = export(chassis_parts, "nardo_body", [XC, Y0, zg + 0.0])
    # the body origin is (0, 0, 0) in the body frame: F(XC, Y0, zg) = 0
    walker_shafts, walker_treads = [], []
    lat_mid = {s: float(np.mean([t["xc"] for t in per_side[s]])) for s in "lr"}
    for (s, kind), (M_, com_, I_) in shaft_props.items():
        origin = np.array([lat_mid[s], SHAFT_Y[kind], SHAFT_Z])
        vis, _ = export(groups[("shaft", s, kind)], f"nardo_shaft_{s}{kind[0]}", origin)
        walker_shafts.append({"name": ("w" if kind == "rear" else "wf") + s, "side": s, "driven": kind == "rear",
                              "pos": F(origin).round(5).tolist(), "mass": round(M_ * 1e-3, 4),
                              "com": F(com_ - origin + [XC, Y0, zg]).round(5).tolist(),
                              "inertia": (lambda Ib: [float(Ib[0, 0]), float(Ib[1, 1]), float(Ib[2, 2]), float(Ib[0, 1]), float(Ib[0, 2]), float(Ib[1, 2])])(F.inertia(I_)),
                              "visual_parts": vis})
    feet_box = lambda c: trimesh.creation.box(extents=[FOOT_SIZE[1], FOOT_SIZE[0], FOOT_SIZE[2]],
                                              transform=trimesh.transformations.translation_matrix(c))
    for t in treads:
        idx = t["idx"]
        M_, com_, I_ = tread_props[idx]
        pn = pin[idx]
        fm = [("metal", feet_box(pn + f)) for f in feet_local]
        vis, _ = export(groups[("tread", idx)], f"nardo_tread_{idx}", pn, fm)
        sh = "w" + t["side"]
        ax = np.array([lat_mid[t["side"]], SHAFT_Y["rear"], SHAFT_Z])
        Ib = F.inertia(I_)
        walker_treads.append({
            "name": idx, "side": t["side"], "shaft": sh, "protrusion": bool(t["protr"]),
            "pin": F(pn).round(5).tolist(), "pin_off": F.vec(pn - ax).round(5).tolist(),
            "mass": round(M_ * 1e-3, 4), "com": F.vec(com_ - pn).round(5).tolist(),
            "inertia": [float(Ib[0, 0]), float(Ib[1, 1]), float(Ib[2, 2]), float(Ib[0, 1]), float(Ib[0, 2]), float(Ib[1, 2])],
            "feet": [{"pos": F.vec(f).round(5).tolist(), "size": [FOOT_SIZE[0] / 2e3, FOOT_SIZE[1] / 2e3, FOOT_SIZE[2] / 2e3]} for f in feet_local],
            "visual_parts": vis})
    print("tread masses (g):", {w["name"]: round(w["mass"] * 1e3) for w in walker_treads})

    # ---------------------------------------------------------------- collision hulls
    hulls = {"body": [], "wedge": [], "weapon": []}

    def save_hull(pts_cad, name, kind, origin_cad):
        P = np.asarray(pts_cad, float)
        if len(P) < 8:
            return
        try:
            ConvexHull(P)
        except Exception:
            return
        o = F(np.asarray(origin_cad, float))
        trimesh.Trimesh(F(P) - o, process=False).convex_hull.export(OUT_MESH / f"{name}.stl")
        hulls[kind].append(name)

    pts_of = lambda p, n=8000: np.vstack([p["mesh"].vertices, p["mesh"].sample(n)])
    org0 = [XC, Y0, zg]
    find = lambda key: [p for p in chassis_parts if key in path(p)]
    named = [("col_base", "base:1 / base:1"), ("col_top", "Top Plate:1"), ("col_back", "Back Plate")]
    for nm, key in named:
        for p in find(key):
            save_hull(pts_of(p), nm, "body", org0)
    for j, p in enumerate(sorted(find("Front Plate Final"), key=lambda p: p["mesh"].bounds.mean(0)[0])):
        save_hull(pts_of(p), f"col_front{j}", "body", org0)
    for j, p in enumerate(sorted([q for q in find("Outer Wall") if "Outer Wall:1" in path(q) and q["mesh"].volume > 1000],
                                 key=lambda p: p["mesh"].bounds.mean(0)[0])):
        save_hull(pts_of(p), f"col_outer{j}", "body", org0)
    for j, p in enumerate(sorted(find("Side Wall (rebuilt"), key=lambda p: p["mesh"].bounds.mean(0)[0])):
        save_hull(pts_of(p), f"col_side{j}", "body", org0)
    for j, p in enumerate(sorted(find("Inner wall"), key=lambda p: p["mesh"].bounds.mean(0)[0])):
        save_hull(pts_of(p), f"col_upright{j}", "body", org0)
    forks = sorted(find("Fork:"), key=lambda p: (p["mesh"].bounds.mean(0)[0]))
    assert len(forks) == 6, len(forks)
    for j, p in enumerate(forks):
        save_hull(pts_of(p), f"col_fork{j}", "wedge", org0)
    # lifter hooked arm C: slabs along its length (both arms)
    cbody = np.array([cb1[0], cb1[1]])
    corigin = [XC, cb1[0], cb1[1]]          # CAD (x, y, z): lateral centre line, crank pin (y, z)
    for arm, sel in (("a", lambda x: x < XC), ("b", lambda x: x >= XC)):
        parts_arm = [p for p in bars["C"] if sel(p["mesh"].bounds.mean(0)[0])]
        P = pts_of(parts_arm[0], 12000)
        lo, hi = P[:, 1].min(), P[:, 1].max()
        e = np.linspace(lo, hi, 9)
        for j in range(8):
            S = P[(P[:, 1] >= e[j] - 1.0) & (P[:, 1] <= e[j + 1] + 1.0)]
            save_hull(S, f"col_lifter_{arm}{j}", "weapon", corigin)

    # ---------------------------------------------------------------- lifter bodies
    def lift_body(k, origin_yz):
        M_, com_, I_ = lift_props[k]
        o3 = np.array([XC, origin_yz[0], origin_yz[1]])
        vis, nf = export(groups[("lift", k)], f"nardo_lift_{k.lower()}", o3)
        Ib = F.inertia(I_)
        return {"name": k.lower(), "origin": F(o3).round(5).tolist(), "mass": round(M_ * 1e-3, 4),
                "com": F.vec(com_ - o3).round(5).tolist(),
                "inertia": [float(Ib[0, 0]), float(Ib[1, 1]), float(Ib[2, 2]), float(Ib[0, 1]), float(Ib[0, 2]), float(Ib[1, 2])],
                "visual_parts": vis}
    crank, coupler, rocker = lift_body("B", A_PT), lift_body("C", cb1), lift_body("D", PD_PT)
    coupler["hulls"] = hulls["weapon"]
    coupler["parent"], rocker["parent"] = "wpn", "chassis"
    coupler["pos"] = F.vec(np.array([0.0, *(cb1 - A_PT)])).round(5).tolist()          # rel. to the crank body
    rocker["pos"] = rocker["origin"]
    anchor = F.vec(np.array([0.0, *(cd1 - cb1)])).round(5).tolist()                  # rocker pin in the coupler frame
    print("lifter: crank", crank["mass"], "kg, coupler", coupler["mass"], "kg, rocker", rocker["mass"], "kg; "
          f"crank {np.linalg.norm(CB0 - A_PT):.1f} mm, coupler {np.linalg.norm(CB0 - CD0):.1f} mm, rocker {np.linalg.norm(CD0 - PD_PT):.1f} mm, "
          f"base {np.linalg.norm(A_PT - PD_PT):.1f} mm")

    # ---------------------------------------------------------------- spec
    allpts = F(np.vstack([p["mesh"].vertices for p in chassis_parts] + [p["mesh"].vertices for p in forks]))
    lobe_x = min(F(t["mesh"].vertices)[:, 0].min() for t in treads)
    tipb = F(np.array([XC, tip_at(ALPHA_STOW)[0], tip_at(ALPHA_STOW)[1]]))     # stowed: how it drives (raised, the hook reaches 65 mm past the forks)
    foot_x = [round(float(min(allpts[:, 0].min(), lobe_x)), 4), round(float(max(allpts[:, 0].max(), tipb[0])), 4)]
    half_w = round(float(np.abs(allpts[:, 1]).max()), 4)
    print("footprint x", foot_x, "half width", half_w)
    gear_ratio = GEAR_T[1] / GEAR_T[0]
    spec = {
        "name": "Nardo (CRC Sportsman, 2025 revamp, fork config)",
        "class": "12lb",
        "mesh_dir": f"../../meshes/{ID}",
        "visual_parts": body_vis,
        "team_markers": [F(np.array([x, 20.0, 54.6])).round(4).tolist() for x in (XC - 70.0, XC + 70.0)],
        "team_marker_r": 0.014,
        "collision": {"body_hulls": hulls["body"], "wedge_hulls": hulls["wedge"], "body_boxes": []},
        "footprint": {"x": foot_x, "half_width": half_w},
        "mass_lb": round(total / LB, 3),
        "chassis_com_cad": F(comc).round(5).tolist(),
        "chassis_inertia_full": (lambda Ib: [float(Ib[0, 0]), float(Ib[1, 1]), float(Ib[2, 2]), float(Ib[0, 1]), float(Ib[0, 2]), float(Ib[1, 2])])(F.inertia(Ic)),
        "chassis_mass_nominal": round(mc * 1e-3, 4),
        "chassis_inertia_box": [0.3, 0.35, 0.1],
        "extra_masses": [],
        "wheels": [],
        "walker": {
            "ecc": round(E * 1e-3, 5), "shaft_armature": 2.6e-3,
            "armature_notes": "BadAss 2820 rotor (~80 g, r 13 mm: 7e-6 kg m^2) x 19.2^2 + belt pulleys",
            "foot_density": FOOT_DENS, "shafts": walker_shafts, "treads": walker_treads},
        "scoring": {"sWB": 0.0, "sWC": 0.0,
                    "notes": "The lifter is not a damaging weapon: it scores nothing. The forks count as wedges."},
        "drive": {"kv": 1820, "gear": 19.2, "R": 0.04, "eff": 0.85, "ilim": 80, "battV": 22.2, "tireMu": 1.0,
                  "notes": "BadAss 2820-1820kv (Rm 0.016 ohm) + 16:1 planetary + 18T/15T XL belt (inferred) = 19.2:1 on the "
                           "rear cam shaft, one motor per side; AM32 80 A ESC (revamp; 35 A in Spring 2024). R adds the "
                           "TATTU 6S 1550 mAh pack and wiring. Peak foot speed is ecc * shaft speed: the walker is "
                           "slow by design. tireMu is unused (the spikes use the cleat model)."},
        "weapon": {
            "type": "fourbar", "control": "servo",
            "axle": F(np.array([XC, A_PT[0], A_PT[1]])).round(5).tolist(), "axis": [0, 1, 0],
            "mass": crank["mass"], "com": crank["com"],
            "inertia": [[crank["inertia"][0], crank["inertia"][3], crank["inertia"][4]],
                        [crank["inertia"][3], crank["inertia"][1], crank["inertia"][5]],
                        [crank["inertia"][4], crank["inertia"][5], crank["inertia"][2]]],
            "tip_r": 0.26, "half_width": 0.031, "hulls": [], "visual_parts": crank["visual_parts"],
            "range": [0.0, ALPHA_UP - ALPHA_STOW], "slider_deg": [0.0, ALPHA_UP - ALPHA_STOW], "competition": 0.0,
            "servo": {"stall_torque": 42.0, "speed_s_per_60": 0.225, "band_deg": 3.0, "armature": 0.4, "damping": 0.05},
            "linkage": [dict(coupler, joint="coupler"), dict(rocker, joint="rocker")],
            "closure": {"body1": "c", "body2": "d", "anchor": anchor},
            "notes": "Crank B (about 2 in) on the weapon driven shaft, coupler C (4 in, with the hooked lifting arm) and rocker D (3.5 in) "
                     "pinned to the chassis: both bar sets are lumped into one centre-line mechanism. Stowed at a crank angle of 70 deg "
                     "(coupler parallel to the top plate), hard stops at 70 and 90 deg: the hook rises ~1 in. Motor: ServoCity HD "
                     "Premium Planetary 32 RPM (264:1, 12 V rated, 20 A stall, 21.1 N m) at 22.2 V through a 30T->40T spur gear, "
                     "ESC-limited to ~30 A. The slider is the lift POSITION (a position loop around the motor), not a throttle."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1))
    json.dump({"total_g": total, "chassis_g": mc, "treads_g": mt, "shafts_g": msh, "lifter_g": ml, "ecc_mm": E,
               "gear": gear_ratio, "zg": zg},
              open(OUT_MESH / "nardo_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
