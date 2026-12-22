#!/usr/bin/env python3
"""Build the Apollo (CRC Kinetic, 12 lb vertical spinner) sim model from its Fusion STL export.

    python tools/robot_import/build_apollo.py /path/to/apollo.stl

Input: one ASCII STL (inches; CAD frame x = lateral, y = up, z = forward) holding the whole
fork-configuration assembly. Output: models/meshes/apollo/*.stl + models/robots/apollo/robot.json.

Masses come from the BOM (Apollo_BOM_V2.xlsx) where a part is listed, otherwise from volume x an
estimated density; the remainder up to the 12.0 lb weigh-in is spread over the unlisted parts
(fasteners, wires, glue). Motor / ESC / battery numbers come from the manufacturers' pages.
"""

from __future__ import annotations

import json
import pathlib
import sys

import numpy as np
import trimesh
import fast_simplification as fs
from scipy.spatial import ConvexHull

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT_MESH = ROOT / "models" / "meshes" / "apollo"
OUT_SPEC = ROOT / "models" / "robots" / "apollo"
IN = 0.0254
OZ = 28.349523125
LB = 453.59237
GROUND_Y = -0.44          # lowest wheel point in CAD (front tread bottom = rear cleat tips)
ORIGIN_Z = -3.5           # body origin: mid-way between the axles, on the floor

# ------------------------------------------------------------------ CAD component ids (after welding)
WEAPON_AXLE = np.array([4.275, 0.205])          # (y, z) in CAD
BLADE = 2610
WPN_PULLEYS = (2611, 2612)                       # PA-CF / nylon, 2 x 37.37 g
WPN_INTERFACES = (2378, 2536)                    # 6061 "octopi", 2 x 0.867 oz
WPN_BOLTS = (2661, 2662, 2663, 2664, 2665, 2666)  # pulley bolts, 6 x 0.501 oz
WPN_SHAFT = 2293                                 # titanium dead shaft (static), 3.031 oz
UPRIGHTS = (1963, 1964)                          # 0.5" UHMW
BILLET = (50, 113)                               # TPU halves, 399.67 g total
TOP_PLATE, BOTTOM_PLATE = 13, 14                 # 4 mm CF
WHEEL_GUARDS = (1041, 1925)                      # TPU fork wheel guards, 3.7 oz each
FRONT_PLATES = (103, 49)                         # 6061, 6.835 oz each
SIDE_PLATES = (104, 108)                         # 6061, 2.649 oz each
LONG_FORK = 1943                                 # UHMW stabilising fork, 1.59 oz (other side mirrored)
SHORT_FORKS = (595, 596, 1901, 1902)             # Ti "inner forks", 1.98 oz each
OUTER_GUARDS = (1058, 1946)                      # TPU side guards outside the wheel guards
FORK_ADAPTERS = (597, 1903)                      # TPU
GUARD_TOP = 1040                                 # TPU part on one wheel guard only (kept as in CAD)
BATTERY = 2292                                   # GNB 6S LiHV 4500, 473 g
WPN_MOTOR = 1969                                 # BadAss 3520-880 + nylon two-groove sleeve
WPN_ESC = 2283                                   # V-Good 120A, 80.2 g
DRIVE_MOTORS = (2108, 2190)                      # BadAss 2320-1090, 92.4 g each
GEARBOXES = (2123, 2205)                         # Repeat Ultra Mk2 14:1, 105 g each
DROP = {2277, 1057}                              # stray screw; spacer where the 2nd long fork goes

# wheel centres (CAD x, y, z) and tread / contact radii from the tread meshes
WHEELS = {   # name: (cad_x_centre, y, z, contact_radius, half_width, driven)
    "fl": (8.975, 1.010, -1.515, 1.45, 0.235, True),     # CAD +x = robot left
    "fr": (-9.075, 1.010, -1.175, 1.45, 0.235, True),
    "rl": (9.105, 1.105, -5.740, 1.545, 0.25, False),    # cleat tips
    "rr": (-9.105, 1.105, -5.740, 1.545, 0.25, False),
}
STATIC_NEAR_WHEEL = {2, 2286, 0, 1, 3, 2124, 2206}       # shoulder bolts / bushings / gearbox shafts

# Paint, from the team's photo of the real robot: blue top plates, gold blade, gold front/back walls
# under white armour, white UHMW/TPU parts, blue front wheels, white rear wheels with gold cleats.
PALETTE = {"blue": [0.16, 0.30, 0.78, 1], "gold": [0.80, 0.64, 0.32, 1], "white": [0.93, 0.93, 0.91, 1],
           "black": [0.08, 0.08, 0.09, 1], "metal": [0.62, 0.63, 0.66, 1], "dark": [0.22, 0.22, 0.24, 1]}
REAR_CLEAT_RINGS = (12, 2289)
REAR_CLEATS_LEFT = (7, 8, 9, 10, 11)
BELTS = (2290, 2291)
TEAM_MARKERS_CAD = [(4.5, 2.40, -3.0), (-4.5, 2.40, -3.0)]     # on the two top-plate halves

DENS = {"steel": 7.9, "al": 2.7, "ti": 4.43, "uhmw": 0.94, "tpu_print": 0.45, "nylon": 1.14,
        "urethane": 1.1, "pla_print": 0.6, "cf": 1.55}


def to_body(v):
    """CAD inches -> body metres (+x forward, +y left, +z up, origin on the floor)."""
    v = np.asarray(v, dtype=np.float64)
    return np.stack([(v[..., 2] - ORIGIN_Z), v[..., 0], (v[..., 1] - GROUND_Y)], -1) * IN


def load(stl):
    lines = [l for l in open(stl, "rb").read().split(b"\n") if l.lstrip().startswith(b"vertex")]
    tri = np.array([l.split()[1:4] for l in lines], dtype=np.float64).reshape(-1, 3, 3)
    tri = tri.astype(np.float32).astype(np.float64)     # same welding as the survey run, so the ids below hold
    m = trimesh.Trimesh(vertices=tri.reshape(-1, 3), faces=np.arange(len(tri) * 3).reshape(-1, 3), process=False)
    m.merge_vertices(digits_vertex=4)
    return [trimesh.Trimesh(c.vertices.copy(), c.faces.copy(), process=False) for c in m.split(only_watertight=False)]


def volume(m):
    if m.is_watertight and m.volume > 0:
        return float(m.volume)
    try:
        return 0.5 * float(m.convex_hull.volume)
    except Exception:
        return 0.3 * float(np.prod(m.extents))


def mesh_inertia(m, mass):
    """Inertia tensor about the part's own COM, scaled to `mass` (CAD inches -> kg m^2 later)."""
    try:
        if m.is_watertight and m.volume > 1e-6:
            I = m.moment_inertia / m.volume * mass       # density-normalised
            return m.center_mass, I
    except Exception:
        pass
    e = m.extents
    I = np.diag([e[1] ** 2 + e[2] ** 2, e[0] ** 2 + e[2] ** 2, e[0] ** 2 + e[1] ** 2]) * mass / 12
    return m.bounds.mean(0), I


def mirror_x(m):
    v = m.vertices.copy(); v[:, 0] *= -1
    return trimesh.Trimesh(v, m.faces[:, ::-1].copy(), process=False)


def main(stl):
    np.random.seed(0)                            # surface sampling for the hulls: keep rebuilds identical
    comps = load(stl)
    print(f"{len(comps)} components")
    checks = {BLADE: ([-0.08, 1.5, -2.81], [0.29, 6.99, 4.32]), BATTERY: ([2.2, 0.09, -5.46], [7.75, 1.83, -4.0]),
              LONG_FORK: ([-9.43, -0.29, 0.91], [-8.93, 1.68, 9.87]), TOP_PLATE: ([-8.25, 2.2, -6.0], [8.25, 2.36, 0.0])}
    for i, (lo, hi) in checks.items():
        assert np.allclose(comps[i].bounds, [lo, hi], atol=0.02), f"component {i} moved: {comps[i].bounds}"
    comps = {i: c for i, c in enumerate(comps) if i not in DROP}
    comps["fork_mirror"] = mirror_x(comps[LONG_FORK])
    for i in REAR_CLEATS_LEFT:                   # the right rear wheel's cleat screws are missing in the export too
        comps[f"cleat_m{i}"] = mirror_x(comps[i])

    # ---------------------------------------------------------------- group parts
    def yz_dist(c, centre):
        b = c.bounds; return float(np.linalg.norm((b[0, 1:] + b[1, 1:]) / 2 - centre))

    weapon = {BLADE, *WPN_PULLEYS, *WPN_INTERFACES, *WPN_BOLTS}
    for i, c in comps.items():                   # nuts / spacers / washers / bearing shells on the blade stack
        if i in weapon or i == WPN_SHAFT or i in UPRIGHTS or not isinstance(i, int): continue
        b = c.bounds
        if abs(b).max(0)[0] < 1.30 and yz_dist(c, WEAPON_AXLE) < 0.45 and c.extents[1] < 1.3:
            weapon.add(i)
    wheel_parts = {k: set() for k in WHEELS}
    for i, c in comps.items():
        if isinstance(i, str) and i.startswith("cleat_m"):
            wheel_parts["rr"].add(i)
            continue
        if not isinstance(i, int) or i in STATIC_NEAR_WHEEL: continue
        b = c.bounds
        for k, (wx, wy, wz, r, hw, _) in WHEELS.items():
            xc = (b[0, 0] + b[1, 0]) / 2
            if abs(xc - wx) < 0.7 and yz_dist(c, np.array([wy, wz])) < 0.35 and max(c.extents[1], c.extents[2]) > 0.95:
                wheel_parts[k].add(i)
            elif (k[0] == "r" and np.sign(xc) == np.sign(wx) and 9.0 <= abs(b[0, 0]) and abs(b[1, 0]) <= 9.6
                  and yz_dist(c, np.array([wy, wz])) < 1.3 and max(c.extents) < 0.5):
                wheel_parts[k].add(i)            # cleats screwed into the rear wheels: they turn with the wheel
    rot = weapon | set().union(*wheel_parts.values())
    static = [i for i in comps if i not in rot]

    # ---------------------------------------------------------------- masses (grams)
    known = {BLADE: 30.999 * OZ, WPN_SHAFT: 3.031 * OZ, TOP_PLATE: 6.815 * OZ, BOTTOM_PLATE: 8.25 * OZ,
             BATTERY: 473.0, WPN_MOTOR: 232.0 + 3.978 * OZ, WPN_ESC: 80.2,
             LONG_FORK: 1.59 * OZ, "fork_mirror": 1.59 * OZ}
    for i in WPN_PULLEYS: known[i] = 37.37
    for i in WPN_INTERFACES: known[i] = 0.867 * OZ
    for i in WPN_BOLTS: known[i] = 0.501 * OZ
    for i in UPRIGHTS: known[i] = 5.33 * OZ
    vb = [volume(comps[i]) for i in BILLET]
    for i, v in zip(BILLET, vb): known[i] = 399.67 * v / sum(vb)
    for i in WHEEL_GUARDS: known[i] = 3.7 * OZ
    for i in FRONT_PLATES: known[i] = 6.835 * OZ
    for i in SIDE_PLATES: known[i] = 2.649 * OZ
    for i in SHORT_FORKS: known[i] = 1.98 * OZ
    for i in DRIVE_MOTORS: known[i] = 92.4
    for i in GEARBOXES: known[i] = 105.0
    dens_override = {**{i: DENS["tpu_print"] for i in (*OUTER_GUARDS, *FORK_ADAPTERS, GUARD_TOP)}}
    for k, parts in wheel_parts.items():      # treads urethane, cores printed
        for i in parts:
            dens_override[i] = DENS["urethane"] if comps[i].extents[1] > 2.8 else DENS["pla_print"]

    est = {}
    for i, c in comps.items():
        if i in known: continue
        v = volume(c) * 16.387                 # cm^3
        d = dens_override.get(i)
        if d is None:
            d = DENS["steel"] if v < 3.0 else DENS["pla_print"]     # small = fasteners / bearings, big = printed
        est[i] = v * d
    target = 12.0 * LB
    electronics_extra = 2 * 5.0 + 2.0 + 25.0 + 45.0     # drive ESCs, receiver, Kake switch, wiring
    fixed = sum(known.values()) + electronics_extra
    est_static = sum(m for i, m in est.items() if i in static)
    est_rot = sum(m for i, m in est.items() if i not in static)
    scale = (target - fixed - est_rot) / est_static
    print(f"BOM-listed parts {sum(known.values()):.0f} g, electronics extra {electronics_extra:.0f} g, "
          f"estimated other static {est_static:.0f} g, rotating extras {est_rot:.0f} g -> scale {scale:.2f}")
    mass = dict(known)
    for i, m in est.items():
        mass[i] = m * (scale if i in static else 1.0)

    # ---------------------------------------------------------------- inertia groups (CAD inches, grams)
    def group_props(ids):
        M = sum(mass[i] for i in ids)
        coms = {i: mesh_inertia(comps[i], mass[i]) for i in ids}
        com = sum(mass[i] * coms[i][0] for i in ids) / M
        I = np.zeros((3, 3))
        for i in ids:
            c, Ii = coms[i]; d = c - com
            I += Ii + mass[i] * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        return M, com, I

    # electronics extra as a point mass in the left billet near the battery
    Ms, coms_cad, Is = group_props(static)
    e_pos = np.array([4.5, 1.0, -3.0])
    Mt = Ms + electronics_extra
    com_t = (Ms * coms_cad + electronics_extra * e_pos) / Mt
    d1, d2 = coms_cad - com_t, e_pos - com_t
    Is = Is + Ms * (d1 @ d1 * np.eye(3) - np.outer(d1, d1)) + electronics_extra * (d2 @ d2 * np.eye(3) - np.outer(d2, d2))
    Mw, comw, Iw = group_props(weapon)
    wheel_props = {k: group_props(sorted(p, key=str)) for k, p in wheel_parts.items()}
    total = Mt + Mw + sum(p[0] for p in wheel_props.values())
    print(f"total {total:.0f} g = {total / LB:.2f} lb; chassis {Mt:.0f} g, weapon {Mw:.0f} g, wheels "
          + ", ".join(f"{k} {p[0]:.0f} g" for k, p in wheel_props.items()))

    # CAD -> body: permutation P (body = P @ cad), inches -> metres, grams -> kg
    P = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    def I_body(I): return P @ I @ P.T * 1e-3 * IN * IN
    com_b = to_body(com_t)
    print("chassis COM (body, m):", com_b.round(4))

    # weapon about its axle (blade is balanced; use the computed COM anyway)
    axle_cad = np.array([0.0, WEAPON_AXLE[0], WEAPON_AXLE[1]])
    dw = comw - axle_cad
    Iw_axle = Iw + Mw * (dw @ dw * np.eye(3) - np.outer(dw, dw))
    Iw_b = I_body(Iw_axle)
    print(f"weapon {Mw:.0f} g, COM offset from axle {np.linalg.norm(dw) * 25.4:.2f} mm, "
          f"I_axial {Iw_b[1, 1]:.3e} kg m^2 (blade alone, report: 153.6 oz in^2 = {153.6 * OZ * 1e-3 * IN * IN:.3e})")

    # ---------------------------------------------------------------- meshes
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)

    def budget(i, c):
        f = len(c.faces)
        diag = float(np.linalg.norm(c.extents))
        if diag < 0.15: return 0                                      # specks / tiny hidden hardware
        exterior = {*BILLET, *WHEEL_GUARDS, TOP_PLATE, BOTTOM_PLATE, *UPRIGHTS, *FRONT_PLATES, *SIDE_PLATES,
                    LONG_FORK, "fork_mirror", *SHORT_FORKS, *OUTER_GUARDS, *FORK_ADAPTERS, GUARD_TOP, BLADE,
                    *WPN_PULLEYS, *WPN_INTERFACES}
        if i in exterior: return min(f, 12000)
        if any(i in p for p in wheel_parts.values()): return min(f, 2500)
        if i in (BATTERY, WPN_MOTOR, WPN_ESC, *DRIVE_MOTORS, *GEARBOXES): return min(f, 1500)
        return min(f, max(60, int(40 * diag)))                        # fasteners etc.

    def simplified(i, c):
        n = budget(i, c)
        if n == 0: return None
        if n >= len(c.faces): return c
        try:
            v, f = fs.simplify(c.vertices.astype(np.float32), c.faces.astype(np.int32), target_reduction=1 - n / len(c.faces))
            return trimesh.Trimesh(v, f, process=False)
        except Exception:
            return c

    white = {*WHEEL_GUARDS, *OUTER_GUARDS, LONG_FORK, "fork_mirror", *UPRIGHTS, *FORK_ADAPTERS, GUARD_TOP}
    dark = {BATTERY, WPN_MOTOR, WPN_ESC, *DRIVE_MOTORS, *GEARBOXES}

    def paint(i, m, group):
        """[(mesh, colour)] for one simplified part."""
        if group == "weapon":
            return [(m, "gold" if i == BLADE else "black" if i in WPN_PULLEYS else "metal")]
        if group == "front_wheel":
            return [(m, "blue")]
        if group == "rear_wheel":
            return [(m, "gold" if (i in REAR_CLEAT_RINGS or max(comps[i].extents) < 0.5) else "white")]
        if i in BILLET:                          # gold back wall, white elsewhere
            back = m.triangles_center[:, 2] < -6.45
            return [(m.submesh([np.nonzero(back)[0]], append=True), "gold"),
                    (m.submesh([np.nonzero(~back)[0]], append=True), "white")]
        if i == TOP_PLATE: return [(m, "blue")]
        if i in FRONT_PLATES: return [(m, "gold")]
        if i == BOTTOM_PLATE or i in BELTS: return [(m, "black")]
        if i in white: return [(m, "white")]
        if i in dark: return [(m, "dark")]
        return [(m, "metal")]

    def export(parts, prefix, group, origin_body=np.zeros(3)):
        """Write one STL per colour; returns robot.json visual_parts and the face count."""
        by_col = {}
        for i in parts:
            m = simplified(i, comps[i])
            if m is None: continue
            for piece, col in paint(i, m, group):
                if len(piece.faces): by_col.setdefault(col, []).append(piece)
        out, nf = [], 0
        for col, ms in sorted(by_col.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(to_body(m.vertices) - origin_body, m.faces, process=False)
            fname = f"{prefix}_{col}.stl"
            m.export(OUT_MESH / fname)
            out.append({"mesh": fname, "rgba": PALETTE[col]})
            nf += len(m.faces)
        return out, nf

    for old in OUT_MESH.glob("apollo_*.stl"):     # previous single-colour meshes
        old.unlink()
    body_parts, nf = export(static, "apollo_body", "chassis")
    axle_b = to_body(axle_cad)
    weapon_parts, nw = export(sorted(weapon, key=str), "apollo_weapon", "weapon", axle_b)
    wheels_json = []
    for k, (wx, wy, wz, r, hw, driven) in WHEELS.items():
        cb = to_body(np.array([wx, wy, wz]))
        vparts, _ = export(sorted(wheel_parts[k], key=str), f"apollo_wheel_{k}", "front_wheel" if driven else "rear_wheel", cb)
        M, _, _ = wheel_props[k]
        wheels_json.append({"name": k, **({} if driven else {"tread": "cleat"}), "side": k[1], "driven": driven, "pos": cb.round(5).tolist(),
                            "radius": round(r * IN, 5), "half_width": round(hw * IN, 5), "mass": round(M * 1e-3, 4),
                            "visual_parts": vparts})
    print(f"visual faces: body {nf}, weapon {nw}")

    # ---------------------------------------------------------------- collision hulls (body frame)
    hulls = {"body": [], "wedge": [], "weapon": []}

    def save_hull(pts, name, kind, origin=np.zeros(3)):
        pts = np.asarray(pts, float)
        if len(pts) < 8: return
        try:
            h = ConvexHull(pts)
        except Exception:
            return
        m = trimesh.Trimesh(pts[h.vertices] if False else pts, h.simplices, process=True)
        m = m.convex_hull
        m.vertices -= origin
        m.export(OUT_MESH / f"{name}.stl")
        hulls[kind].append(name)

    def slabs(i, axis, edges, name, kind, overlap=0.08):
        v = comps[i].vertices
        dense = comps[i].sample(20000) if len(v) < 4000 else v
        pts = np.vstack([v, dense])
        for j in range(len(edges) - 1):
            a, b = edges[j] - overlap, edges[j + 1] + overlap
            s = pts[(pts[:, axis] >= a) & (pts[:, axis] <= b)]
            save_hull(to_body(s), f"{name}{j}", kind)

    for i, side in zip(BILLET, ("l", "r")):
        slabs(i, 2, [-7.0, -5.25, -3.5, -1.75, 0.05], f"col_billet_{side}", "body")
    for i, side in zip(WHEEL_GUARDS, ("l", "r")):
        slabs(i, 2, [-6.4, -4.0, -1.6, 0.6, 2.11], f"col_guard_{side}", "body")
    for i, side in zip(OUTER_GUARDS, ("l", "r")):
        slabs(i, 2, [-6.72, -4.2, -1.6, 1.05], f"col_outer_{side}", "body")
    for i, side in zip(UPRIGHTS, ("l", "r")):        # slabs: one hull would fill the air behind and under the slanted strut
        z = comps[i].vertices[:, 2]
        slabs(i, 2, np.linspace(z.min(), z.max(), 9), f"col_upright_{side}", "body", overlap=0.04)
    for i, nm in ((TOP_PLATE, "col_top"),
                  (GUARD_TOP, "col_guardtop"), (FORK_ADAPTERS[0], "col_adapter_l"), (FORK_ADAPTERS[1], "col_adapter_r")):
        save_hull(to_body(comps[nm if False else i].vertices), nm, "body")
    for i, nm in zip(SHORT_FORKS, ("col_sfork_a", "col_sfork_b", "col_sfork_c", "col_sfork_d")):
        save_hull(to_body(comps[i].vertices), nm, "wedge")
    for key, side in ((LONG_FORK, "r"), ("fork_mirror", "l")):
        slabs(key, 2, [0.9, 2.7, 4.5, 6.3, 8.1, 9.9], f"col_lfork_{side}", "wedge", overlap=0.05)

    # weapon: blade in 30 deg sectors about the axle (keeps the gaps between the cross arms), + pulleys
    bl = comps[BLADE]
    pts = np.vstack([bl.vertices, bl.sample(60000)])
    ang = np.arctan2(pts[:, 1] - WEAPON_AXLE[0], pts[:, 2] - WEAPON_AXLE[1])
    rad = np.hypot(pts[:, 1] - WEAPON_AXLE[0], pts[:, 2] - WEAPON_AXLE[1])
    for j in range(12):
        a0 = -np.pi + j * np.pi / 6
        s = pts[((ang >= a0 - 0.02) & (ang <= a0 + np.pi / 6 + 0.02)) | (rad < 0.4)]
        if (rad[(ang >= a0) & (ang < a0 + np.pi / 6)] > 1.8).any():
            save_hull(to_body(s), f"col_blade{j:02d}", "weapon", axle_b)
    for i, nm in zip(WPN_PULLEYS, ("col_wpulley_l", "col_wpulley_r")):
        save_hull(to_body(comps[i].vertices), nm, "weapon", axle_b)
    tip_r = float(rad.max()) * IN

    # ---------------------------------------------------------------- spec
    allv = to_body(np.vstack([comps[i].vertices for i in static]))
    body_v = to_body(np.vstack([comps[i].vertices for i in (*BILLET, *WHEEL_GUARDS)]))
    Ich = I_body(Is)
    spec = {
        "name": "Apollo (CRC Kinetic, fork config)",
        "class": "12lb",
        "mesh_dir": "../../meshes/apollo",
        "visual_parts": body_parts,
        "team_markers": [to_body(np.array(p)).round(4).tolist() for p in TEAM_MARKERS_CAD],
        "collision": {"body_hulls": hulls["body"], "wedge_hulls": hulls["wedge"], "body_boxes": []},
        "footprint": {"x": [round(float(body_v[:, 0].min()), 4), round(float(axle_b[0] + tip_r), 4)],
                      "half_width": round(float(np.abs(body_v[:, 1]).max()), 4)},
        "mass_lb": 12.0,
        "chassis_com_cad": com_b.round(5).tolist(),
        "chassis_inertia_full": [float(Ich[0, 0]), float(Ich[1, 1]), float(Ich[2, 2]),
                                 float(Ich[0, 1]), float(Ich[0, 2]), float(Ich[1, 2])],
        "chassis_mass_nominal": round(Mt * 1e-3, 4),
        "chassis_inertia_box": [0.25, 0.42, 0.06],
        "extra_masses": [],
        "wheels": wheels_json,
        "coupling": "XL belt, equal pulleys: rear wheel turns with the front on each side",
        "drive": {"kv": 1090, "gear": 14, "R": 0.076, "eff": 0.85, "ilim": 35, "battV": 24.0, "tireMu": 1.0,
                  "notes": "BadAss 2320-1090kv (0.056 ohm ph-ph) + Repeat Ultra Mk2 14:1 per side, Repeat AM32 35A "
                           "ESC; R adds ~0.015 ohm battery + ~0.005 wiring. 6S LiHV 4500 mAh (22.8 V nominal, "
                           "26.1 V full) -> 24 V under light load. Urethane front tread, cleated rear."},
        "weapon": {"type": "vertical", "axle": axle_b.round(5).tolist(), "axis": [0, -1, 0],
                   "mass": round(Mw * 1e-3, 4),
                   "inertia": [[float(Iw_b[r, c]) for c in range(3)] for r in range(3)],
                   "tip_r": round(tip_r, 4), "teeth": 1, "half_width": round(0.1875 * IN, 5),
                   "hulls": hulls["weapon"], "visual_parts": weapon_parts,
                   "kv": 880, "R": 0.034, "ilim": 120, "ratio": 1.43, "drag": 10.6, "competition": 0.6,
                   "throttle_map": [[0.0, 0.0], [0.5, 0.795], [0.6, 0.82], [0.7, 0.964], [0.8, 1.0], [1.0, 1.0]],
                   "throttle_map_notes": "Spring 2026 frequency test: 50% stick 10,500 rpm, 60% 10,820, 70% 12,720, "
                                         "80-100% 13,200 (plateau). Sim weapon-power slider = stick %.",
                   "notes": "9 in, 3/8 in steel cross blade 30.999 oz, 153.6 oz in^2 (report) + PA-CF pulleys, Al interfaces, "
                            "bolts. BadAss 3520-880kv (0.014 ohm) via two J-section poly-V belts, sleeve groove "
                            "r 0.975 in / pulley groove r 1.407 in -> ~1.43:1. V-Good 120A ESC. Drag fitted to the "
                            "measured 13,200 rpm plateau (Spring 2026 frequency test)."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1))
    json.dump({"mass_g": {str(k): round(v, 2) for k, v in mass.items() if v > 5},
               "weapon_parts": sorted(map(str, weapon)), "wheel_parts": {k: sorted(map(str, v)) for k, v in wheel_parts.items()},
               "chassis_g": Mt, "weapon_g": Mw, "total_g": total}, open(OUT_MESH / "apollo_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
