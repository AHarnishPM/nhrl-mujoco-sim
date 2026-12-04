#!/usr/bin/env python3
"""Build the Benny R. Johm (CRC Kinetic, 12 lb hub-motor drum) sim model from its Fusion STEP export.

    python tools/robot_import/build_benny.py "/path/to/Benny R. Johm.step"

Needs `pip install -r requirements-tools.txt` plus `cascadio` (STEP -> GLB). Unlike Apollo's STL, the
STEP keeps the assembly tree, so parts are picked by their CAD names and painted with their CAD
colours (glTF linear RGB -> sRGB). Output: models/meshes/benny/*.stl + models/robots/benny/robot.json.

CAD frame (mm): x = rearward, y = port -> starboard, z = up; the robot is symmetric top/bottom
(invertible). Body frame: +x forward, +y left (port), +z up, origin on the floor mid-wheelbase.
Benny rests nose-down on its big front wheels (cleat tips) and rear cleats; the import rotates the
CAD so that this ground line is level.

Config: big wedge (as in the team's photo). The STEP also holds a parked steep-wedge set ~120 mm
above the robot and a stray slotted steel piece below it; both are dropped. The front-wheel urethane
and front cleats are missing from both exports, so they are rebuilt (tread ring + the rear cleat
scaled up), sized so that the big wedge sits flush with the floor (reports: wedges were "flush with
the ground with front and back cleats") -> contact radius 50 mm.

Masses: datasheet / report values where known, volume x density for metal parts, and the 3D-printed
parts (TPU billet / guards / adapters / hubs, PA6-CF wheels / pulleys) share what is left of the
12.0 lb weigh-in.
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import numpy as np
import trimesh
import fast_simplification as fs
from scipy.spatial import ConvexHull

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT_MESH = ROOT / "models" / "meshes" / "benny"
OUT_SPEC = ROOT / "models" / "robots" / "benny"
LB = 453.59237

# ------------------------------------------------------------------ geometry facts (CAD mm)
WEAPON_AXLE = np.array([-51.15, -0.31])      # (x, z): bearing / sleeve / blade COM all agree
Y_MID = 103.0                                # robot centre line (between the front wheels)
FRONT_R = 50.0                               # front contact radius (cleat tips), see docstring
REAR_R = 39.64                               # rear cleat tips (CAD)
FLIP_CLEATS = ("rr",)                        # cleat plates drawn front-to-back in the CAD (hooked teeth must face rear)
BELT_TEETH = (27, 37)                        # rear pulley / front hub groove (FFT of the tooth profile)
TREAD_R = (44.9, 48.0)                       # rebuilt urethane ring on the front hub's tread land

# ------------------------------------------------------------------ part selection by CAD path
DROP_KEYS = ("Steep Wedge:1 / Big Wedge:1_1", "Wedgelet", "Revised TPU Steep Adapter", "=>[0:1:1:24]",
             '"WeaponPulley"?')
WEAPON_KEYS = ("Weapon Blade", "TPU Shock Absorber", "TPU to Motor Screws")
WPN_MOTOR_KEY = "BA-3530-Motor"
REAR_WHEEL_KEYS = ("Revamp Backwheel Pulley", "NEW benny wheel", "hex outline piece", "Back Cleat", "OutputShaft",
                   "97710A122", "94017A258", "99461A215", "94500A284")
FRONT_WHEEL_KEYS = ("wheel hub", "Front Wheel Bushing")
SIDES = {"rl": "Benny revamp PORT", "rr": "Starboard back wheel assembly",
         "fl": "Port Front Wheel Assembly", "fr": "Starboard Front Wheel Assembly"}

# densities g/cc and fixed masses g
DENS = {"Weapon Blade": 7.83, "Upright": 2.70, "Titanium Ring": 4.43, "Big Wedge:1": 4.43, "Cleat": 4.43,
        "Top Plate": 1.85, "UHMW Butt": 0.94, "Cas Shaft": 2.70, "Motor to Shaft Assembly:1 / Shaft": 2.70,
        "Connector Cap": 2.70, "Steel Sleeve": 7.85, "Spacer1": 7.85, "Spacer2": 7.85, "Bearing": 6.3,
        "1309-0016-4008": 2.70, "Front Wheel Bushing": 8.8, "Wire Block": 2.70}
PRINTED = ("Billet", "Big WG", "TPU Adapter", "Gearbox Holder", "NEW benny wheel", "Revamp Backwheel Pulley",
           "wheel hub", "TPU Shock Absorber", "Interior Spacer")
FIXED_GROUPS = {"BA-2320-Motor": 92.4, "UltraMk2GB": 105.0}      # per motor / gearbox, spread over its bodies
FIXED = {"Weapon ESC": 80.2, "Battery": 473.0, "Power switch": 25.0}
WPN_MOTOR_G, WPN_ROTOR_FRAC = 321.0, 0.5     # BadAss 3530-890: 321 g; ~half is the spinning can + magnets
ELECTRONICS_EXTRA = 2 * 5.0 + 2.0 + 45.0     # drive ESCs, receiver, wiring (not in the CAD)

# paint: STEP colours (sRGB) collapsed to a small palette
PALETTE = {"black": [0.09, 0.09, 0.10, 1], "gold": [0.86, 0.64, 0.22, 1], "lightgold": [0.90, 0.72, 0.36, 1],
           "metal": [0.63, 0.63, 0.64, 1], "dark": [0.26, 0.26, 0.27, 1], "motor": [0.82, 0.82, 0.84, 1],
           "teal": [0.42, 0.77, 0.86, 1], "bronze": [0.66, 0.53, 0.33, 1], "white": [0.95, 0.95, 0.93, 1]}
COLOUR_OVERRIDE = {"Top Plate": "metal"}   # STEP paints its faces black; the team's render (and USD SteelSatin) are grey
TEAM_MARKERS_CAD = [(40.0, 60.0, 34.5), (40.0, 146.0, 34.5)]      # on the top plate, front corners


def srgb(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * np.power(c, 1 / 2.4) - 0.055)


def colour_name(rgb):
    keys = {"black": (0.09, 0.09, 0.10), "gold": (0.91, 0.68, 0.13), "lightgold": (0.95, 0.90, 0.66),
            "metal": (0.63, 0.63, 0.63), "dark": (0.25, 0.25, 0.25), "motor": (0.80, 0.80, 0.80),
            "teal": (0.42, 0.77, 0.86), "bronze": (0.61, 0.53, 0.37), "white": (0.96, 0.96, 0.95),
            "metal2": (0.70, 0.70, 0.70)}
    best = min(keys, key=lambda k: np.linalg.norm(np.array(keys[k]) - rgb))
    return "metal" if best == "metal2" else best


# ------------------------------------------------------------------ frame
class Frame:
    """CAD mm -> body m. Pre-map (x -> -x, y -> -(y - Y_MID)), then pitch so the ground line is level."""

    def __init__(self, front_c, rear_c):
        f, r = self.pre(front_c), self.pre(rear_c)          # wheel centres (X, Z) in metres
        d = np.hypot(*(f[[0, 2]] - r[[0, 2]]))
        a_line = math.atan2(f[2] - r[2], f[0] - r[0]) - math.asin((FRONT_R - REAR_R) * 1e-3 / d)
        self.psi = a_line                                    # ground line slope angle (negative: nose down)
        c, s = math.cos(-self.psi), math.sin(-self.psi)
        self.R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]]) @ np.diag([-1.0, -1.0, 1.0])
        fr, rr = self.R @ (np.array(front_c) * 1e-3 - [0, Y_MID * 1e-3, 0]), self.R @ (np.array(rear_c) * 1e-3 - [0, Y_MID * 1e-3, 0])
        z0 = min(fr[2] - FRONT_R * 1e-3, rr[2] - REAR_R * 1e-3)
        self.t = -np.array([(fr[0] + rr[0]) / 2, 0.0, z0])
        self.front_b, self.rear_b = fr + self.t, rr + self.t

    @staticmethod
    def pre(p):
        p = np.asarray(p, float) * 1e-3
        return np.array([-p[0], -(p[1] - Y_MID * 1e-3), p[2]])

    def __call__(self, v):
        v = np.asarray(v, float) * 1e-3 - [0, Y_MID * 1e-3, 0]
        return v @ self.R.T + self.t

    def inertia(self, I_cad_g_mm2):
        return self.R @ I_cad_g_mm2 @ self.R.T * 1e-9      # g mm^2 -> kg m^2


# ------------------------------------------------------------------ helpers
def load_parts(step):
    """One entry per CAD solid. The STEP splits a solid into several bodies by face colour
    ("Top Plate:1_<hash>" = edge faces, another = top/bottom faces), so those are merged back
    together; the solid takes the colour of its largest face group (or COLOUR_OVERRIDE)."""
    import re
    import cascadio
    glb = pathlib.Path("/tmp/benny_import.glb")
    cascadio.step_to_glb(str(step), str(glb), 0.05, 0.25)
    sc = trimesh.load(glb, force="scene")
    g = sc.graph
    solids = {}
    for node in g.nodes_geometry:
        T, gname = g[node]
        path, cur = [], node
        while cur != g.base_frame:
            path.append(cur)
            cur = g.transforms.parents[cur]
        full = " / ".join(path[::-1])
        key = re.sub(r"_[0-9a-f]{6}$", "", full)
        m = sc.geometry[gname].copy()
        m.apply_transform(T)
        col = np.array(m.visual.material.baseColorFactor[:3], float) / 255.0
        solids.setdefault(key, []).append((trimesh.Trimesh(m.vertices * 1000.0, m.faces, process=False), srgb(col)))
    parts = []
    for key, pieces in solids.items():
        m = trimesh.util.concatenate([q for q, _ in pieces])
        m.merge_vertices()
        trimesh.repair.fix_winding(m)                        # STEP faces come with mixed winding
        if m.volume < 0:                                     # some bodies come out fully inverted
            m.invert()
        rgb = max(pieces, key=lambda qc: qc[0].area)[1]
        rgb = next((PALETTE[c][:3] for k, c in COLOUR_OVERRIDE.items() if k in key), rgb)
        parts.append({"path": key, "mesh": trimesh.Trimesh(m.vertices, m.faces, process=False), "rgb": rgb})
    return parts


def has(p, keys):
    return any(k in p["path"] for k in keys)


def closed_volume(m):
    """Signed volume (mm^3) if the B-rep tessellation is closed and consistently oriented, else None.
    Fusion bodies tessellate closed but are not always welded watertight, so check against the hull."""
    try:
        v, hull = float(m.volume), float(m.convex_hull.volume)
    except Exception:
        return None
    return v if 1e-3 < v <= hull * 1.01 else None


def volume_cc(m):
    v = closed_volume(m)
    return (v if v is not None else 0.5 * float(m.convex_hull.volume)) / 1000


def mesh_inertia(m, mass):
    """(COM mm, inertia g mm^2 about COM) for a part of `mass` grams."""
    try:
        v = closed_volume(m)
        if v is not None:
            return m.center_mass, m.moment_inertia / v * mass
    except Exception:
        pass
    e = m.extents
    return m.bounds.mean(0), np.diag([e[1] ** 2 + e[2] ** 2, e[0] ** 2 + e[2] ** 2, e[0] ** 2 + e[1] ** 2]) * mass / 12


def shift(I, m, d):
    d = np.asarray(d, float)
    return I + m * (d @ d * np.eye(3) - np.outer(d, d))


def ring_mesh(r_in, r_out, y0, y1, cx, cz, n=96):
    """Annulus about a CAD y axis (tread ring)."""
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    rings = []
    for r in (r_in, r_out):
        for y in (y0, y1):
            rings.append(np.c_[cx + r * np.cos(a), np.full(n, y), cz + r * np.sin(a)])
    v = np.vstack(rings)                                     # 0: in y0, 1: in y1, 2: out y0, 3: out y1
    f = []
    for i in range(n):
        j = (i + 1) % n
        for A, B, flip in ((2, 3, False), (0, 1, True), (0, 2, False), (1, 3, True)):
            q = [A * n + i, A * n + j, B * n + j, B * n + i]
            t1, t2 = [q[0], q[1], q[2]], [q[0], q[2], q[3]]
            if flip: t1, t2 = t1[::-1], t2[::-1]
            f += [t1, t2]
    m = trimesh.Trimesh(v, np.array(f), process=True)
    trimesh.repair.fix_normals(m)
    return m


# ------------------------------------------------------------------ main
def main(step):
    np.random.seed(0)
    parts = load_parts(step)
    print(f"{len(parts)} CAD bodies")
    parts = [p for p in parts if not has(p, DROP_KEYS)]
    blade = [p for p in parts if "Weapon Blade" in p["path"]]
    assert len(blade) == 1 and abs(volume_cc(blade[0]["mesh"]) - 165.6) < 1.0, "weapon blade changed"
    bc = blade[0]["mesh"].center_mass
    assert abs(bc[0] - WEAPON_AXLE[0]) < 0.3 and abs(bc[2] - WEAPON_AXLE[1]) < 0.3, f"weapon axle moved: {bc}"

    # ---------------------------------------------------------------- groups
    def side_of(p):
        for k, prefix in SIDES.items():
            if prefix in p["path"]:
                return k
        return None

    for p in parts:
        k = side_of(p)
        if has(p, WEAPON_KEYS):
            p["group"] = "weapon"
        elif k and k[0] == "r" and has(p, REAR_WHEEL_KEYS):
            p["group"] = k
        elif k and k[0] == "f" and has(p, FRONT_WHEEL_KEYS):
            p["group"] = k
        else:
            p["group"] = "chassis"

    hubs = {k: next(p for p in parts if p["group"] == k and "wheel hub" in p["path"]) for k in ("fl", "fr")}
    rears = {k: next(p for p in parts if p["group"] == k and "NEW benny wheel" in p["path"]) for k in ("rl", "rr")}
    centre = lambda m: np.array([m.bounds.mean(0)[0], m.bounds.mean(0)[1], m.bounds.mean(0)[2]])
    wc = {k: centre(p["mesh"]) for k, p in {**hubs, **rears}.items()}
    F = Frame(np.mean([wc["fl"], wc["fr"]], 0) * [1, 0, 1] + [0, Y_MID, 0],
              np.mean([wc["rl"], wc["rr"]], 0) * [1, 0, 1] + [0, Y_MID, 0])
    print(f"pitch to level the ground line: {math.degrees(F.psi):.2f} deg (nose down in CAD)")

    # rebuilt front tread + cleat (missing in the export)
    rear_cleat = next(p for p in parts if p["group"] == "rl" and "Cleat" in p["path"])
    for k, hub in hubs.items():
        hm = hub["mesh"]; c = wc[k]
        out = -1 if k == "fl" else 1                       # outboard direction in CAD y
        y_mid = c[1] + out * 5.5                           # tread land (from the hub's radial profile)
        tread = ring_mesh(TREAD_R[0], TREAD_R[1], y_mid - 3.5, y_mid + 3.5, c[0], c[2])
        parts.append({"path": f"{k} rebuilt urethane tread", "mesh": tread, "rgb": PALETTE["black"][:3], "group": k,
                      "mass_g": tread.volume / 1000 * 1.1})
        cl = rear_cleat["mesh"].copy()
        rc = wc["rl"]
        v = cl.vertices - [rc[0], cl.bounds.mean(0)[1], rc[2]]
        s = FRONT_R / REAR_R
        v[:, 0] *= s; v[:, 2] *= s
        v += [c[0], y_mid + out * 4.5, c[2]]
        cm = trimesh.Trimesh(v, cl.faces.copy(), process=False)
        parts.append({"path": f"{k} rebuilt front cleat", "mesh": cm, "rgb": rear_cleat["rgb"], "group": k,
                      "mass_g": 1.5 * s * s * 4.43})

    # the CAD's rear-right cleat is mounted front-to-back vs the left one: mirror it about its axle (CAD x = rearward)
    for p in parts:
        if p["group"] in FLIP_CLEATS and "Cleat" in p["path"]:
            v = p["mesh"].vertices.copy(); v[:, 0] = 2 * wc[p["group"]][0] - v[:, 0]
            p["mesh"] = trimesh.Trimesh(v, p["mesh"].faces[:, ::-1].copy(), process=False)

    # ---------------------------------------------------------------- masses (g)
    fixed_total = 0.0
    for p in parts:
        if "mass_g" in p:
            continue
        path = p["path"]
        hit = next((v for k, v in FIXED.items() if k in path), None)
        if hit is not None:
            p["mass_g"] = hit
            continue
        if WPN_MOTOR_KEY in path:
            p["mass_g"] = WPN_MOTOR_G
            continue
        grp = next((k for k in FIXED_GROUPS if k in path), None)
        if grp:
            p["fixed_group"] = (grp, path.split(grp)[0])       # one motor / gearbox instance
            continue
        if has(p, PRINTED):
            p["printed"] = True
            p["mass_g"] = volume_cc(p["mesh"]) * 1.0           # placeholder, scaled below
            continue
        d = next((v for k, v in DENS.items() if k in path), 7.9)   # everything else: steel hardware
        p["mass_g"] = volume_cc(p["mesh"]) * d
    for grp, g_mass in FIXED_GROUPS.items():                       # spread fixed masses by volume
        inst = {}
        for p in parts:
            if p.get("fixed_group", (None,))[0] == grp:
                inst.setdefault(p["fixed_group"][1], []).append(p)
        for members in inst.values():
            vs = [volume_cc(q["mesh"]) for q in members]
            for q, v in zip(members, vs):
                q["mass_g"] = g_mass * v / sum(vs)
    target = 12.0 * LB
    printed = [p for p in parts if p.get("printed")]
    other = sum(p["mass_g"] for p in parts if not p.get("printed"))
    pv = sum(p["mass_g"] for p in printed)
    k_print = (target - ELECTRONICS_EXTRA - other) / pv
    for p in printed:
        p["mass_g"] *= k_print
    print(f"non-printed parts {other:.0f} g, electronics extra {ELECTRONICS_EXTRA:.0f} g, printed parts "
          f"{pv:.0f} cc -> effective density {k_print:.2f} g/cc ({pv * k_print:.0f} g)")
    for key in ("Weapon Blade", "Upright:1", "Billet", "Titanium Ring", "Big Wedge:1", "Port Big WG:1"):
        for p in parts:
            if key in p["path"] and p["mass_g"] > 5:
                print(f"   {p['path'][-60:]:60s} {p['mass_g']:7.1f} g")

    # ---------------------------------------------------------------- inertia (CAD mm, grams)
    def props(ps, extra=()):
        items = [(p["mass_g"], *mesh_inertia(p["mesh"], p["mass_g"])) for p in ps] + list(extra)
        M = sum(m for m, _, _ in items)
        com = sum(m * c for m, c, _ in items) / M
        I = sum(shift(Ii, m, c - com) for m, c, Ii in items)
        return M, com, I

    axle = np.array([WEAPON_AXLE[0], 0.0, WEAPON_AXLE[1]])
    motor = next(p for p in parts if WPN_MOTOR_KEY in p["path"])
    mc = motor["mesh"].bounds.mean(0)
    rotor_g = WPN_MOTOR_G * WPN_ROTOR_FRAC
    ro, ri, L = 21.75, 17.5, 30.0                           # can outer / magnet inner radius, length (mm)
    Iax = rotor_g * (ro * ro + ri * ri) / 2
    Itr = rotor_g * (3 * (ro * ro + ri * ri) + L * L) / 12
    rotor = (rotor_g, np.array([axle[0], mc[1], axle[2]]), np.diag([Itr, Iax, Itr]))
    motor["mass_g"] = WPN_MOTOR_G - rotor_g                 # stator half stays on the chassis

    wpn = [p for p in parts if p["group"] == "weapon"]
    Mw, comw, Iw = props(wpn, [rotor])
    Mw_axle = shift(Iw, Mw, comw - [axle[0], comw[1], axle[2]])
    wheels = {k: props([p for p in parts if p["group"] == k]) for k in ("fl", "fr", "rl", "rr")}
    chassis = [p for p in parts if p["group"] == "chassis"]
    batt = next(p for p in parts if "Battery" in p["path"])
    e_item = (ELECTRONICS_EXTRA, batt["mesh"].bounds.mean(0) + [-25.0, 0, 0], np.zeros((3, 3)))
    Mc, comc, Ic = props(chassis, [e_item])
    total = Mc + Mw + sum(w[0] for w in wheels.values())
    # The team: Benny's COM is centred left/right (the CAD's one-sided hardware puts it ~8 mm to port)
    # and sits between the battery and the weapon fore/aft (it does, ~40% of the way from the battery).
    y_all = (Mc * comc[1] + Mw * comw[1] + sum(w[0] * w[1][1] for w in wheels.values())) / total
    comc = comc - [0.0, (y_all - Y_MID) * total / Mc, 0.0]
    print(f"total {total:.0f} g = {total / LB:.2f} lb; chassis {Mc:.0f} g, weapon {Mw:.0f} g, wheels "
          + ", ".join(f"{k} {w[0]:.0f} g" for k, w in wheels.items()))

    Iw_b = F.inertia(Mw_axle)
    Ic_b = F.inertia(Ic)
    com_b = F(comc)
    axle_b = F(axle + [0, Y_MID, 0])
    print("chassis COM (body, m):", com_b.round(4), f"; weapon COM offset {np.hypot(*(comw - axle)[[0, 2]]):.2f} mm,"
          f" I_axial {Iw_b[1, 1]:.3e} kg m^2 (blade alone {F.inertia(props(blade)[2])[1, 1]:.3e})")

    # ---------------------------------------------------------------- visual meshes
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()
    exterior = ("Billet", "Big WG", "Upright", "Top Plate", "Titanium Ring", "Big Wedge", "TPU Adapter", "UHMW Butt",
                "Weapon Blade", "wheel hub", "Cleat", "rebuilt", "NEW benny wheel", "Backwheel Pulley")
    internal = ("Battery", "Weapon ESC", "BA-", "UltraMk2GB", "Gearbox Holder", "Power switch")

    def simplified(p):
        m = p["mesh"]; f = len(m.faces); diag = float(np.linalg.norm(m.extents))
        if diag < 4.0:
            return None
        n = (min(f, 14000) if has(p, exterior) else min(f, 1500) if has(p, internal)
             else min(f, max(60, int(5 * diag))))
        if n >= f:
            return m
        try:
            v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_reduction=1 - n / f)
            return trimesh.Trimesh(v, ff, process=False)
        except Exception:
            return m

    def colour(p):
        return colour_name(np.asarray(p["rgb"])[:3])

    def export(ps, prefix, origin_b):
        by_col = {}
        for p in ps:
            m = simplified(p)
            if m is not None and len(m.faces):
                by_col.setdefault(colour(p), []).append(m)
        out, nf = [], 0
        for col, ms in sorted(by_col.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(F(m.vertices) - origin_b, m.faces, process=False)
            fname = f"{prefix}_{col}.stl"
            m.export(OUT_MESH / fname)
            out.append({"mesh": fname, "rgba": PALETTE[col]})
            nf += len(m.faces)
        return out, nf

    body_vis, nb = export([p for p in chassis if p is not motor], "benny_body", np.zeros(3))   # motor drawn with the drum
    wpn_vis, nw = export(wpn + [{"path": "rotor", "mesh": motor["mesh"], "rgb": motor["rgb"]}], "benny_weapon", axle_b)
    print(f"visual faces: body {nb}, weapon {nw}")

    # ---------------------------------------------------------------- wheels
    ratio = BELT_TEETH[0] / BELT_TEETH[1]
    wheels_json = []
    for k in ("rl", "rr", "fl", "fr"):
        front = k[0] == "f"
        c = wc[k]
        cb = F(np.array([c[0], c[1], c[2]]))
        cb[2] = (F.front_b if front else F.rear_b)[2]       # exact axle heights after levelling
        vis, _ = export([p for p in parts if p["group"] == k], f"benny_wheel_{k}", cb)
        w = {"name": k, "tread": "cleat", "side": "l" if k[1] == "l" else "r", "driven": not front, "pos": cb.round(5).tolist(),
             "radius": round((FRONT_R if front else REAR_R) * 1e-3, 5),
             "half_width": 0.0045 if front else 0.0035, "mass": round(wheels[k][0] * 1e-3, 4), "visual_parts": vis}
        if front:
            w["belt_ratio"] = round(ratio, 4)
        wheels_json.append(w)

    # ---------------------------------------------------------------- collision hulls (body frame)
    hulls = {"body": [], "wedge": [], "weapon": []}

    def save_hull(pts_b, name, kind, origin=np.zeros(3)):
        pts_b = np.asarray(pts_b, float)
        if len(pts_b) < 8:
            return
        try:
            ConvexHull(pts_b)
        except Exception:
            return
        m = trimesh.Trimesh(pts_b - origin, process=False).convex_hull
        m.export(OUT_MESH / f"{name}.stl")
        hulls[kind].append(name)

    def pts_of(p, n=20000):
        m = p["mesh"]
        return np.vstack([m.vertices, m.sample(n)])

    def slabs(p, axis, n, name, kind, overlap=1.0):
        P = pts_of(p)
        lo, hi = P[:, axis].min(), P[:, axis].max()
        e = np.linspace(lo, hi, n + 1)
        for j in range(n):
            s = P[(P[:, axis] >= e[j] - overlap) & (P[:, axis] <= e[j + 1] + overlap)]
            save_hull(F(s), f"{name}{j}", kind)

    find = lambda key: [p for p in parts if key in p["path"]]
    slabs(find("Billet")[0], 0, 4, "col_billet", "body")
    for p, s in zip(sorted(find("Upright"), key=lambda p: p["mesh"].bounds.mean(0)[1]), ("l", "r")):
        slabs(p, 0, 4, f"col_upright_{s}", "body")
    for p, s in zip(sorted(find("Big WG"), key=lambda p: p["mesh"].bounds.mean(0)[1]), ("l", "r")):
        slabs(p, 0, 5, f"col_guard_{s}", "body")
    for p, nm in zip(sorted(find("Titanium Ring"), key=lambda p: p["mesh"].bounds.mean(0)[2]), ("col_ring_bot", "col_ring_top")):
        save_hull(F(pts_of(p, 4000)), nm, "body")
    save_hull(F(pts_of(find("UHMW Butt")[0], 4000)), "col_butt", "body")
    wedge = [p for p in find("Big Wedge:1") if "WG" not in p["path"]]
    slabs(wedge[0], 1, 3, "col_wedge", "wedge")
    for p, s in zip(sorted(find("TPU Adapter"), key=lambda p: p["mesh"].bounds.mean(0)[1]), ("l", "r")):
        save_hull(F(pts_of(p, 4000)), f"col_adapter_{s}", "wedge")

    # weapon: blade in 30 deg sectors about the axle (keeps the tooth gaps); the shock absorber is inside
    P = pts_of(blade[0], 60000)
    ang = np.arctan2(P[:, 2] - WEAPON_AXLE[1], P[:, 0] - WEAPON_AXLE[0])
    rad = np.hypot(P[:, 2] - WEAPON_AXLE[1], P[:, 0] - WEAPON_AXLE[0])
    for j in range(12):
        a0 = -np.pi + j * np.pi / 6
        sel = (ang >= a0 - 0.02) & (ang <= a0 + np.pi / 6 + 0.02)
        save_hull(F(np.vstack([P[sel], P[rad < 12.0]])), f"col_blade{j:02d}", "weapon", axle_b)
    tip_r = float(rad.max()) * 1e-3

    # ---------------------------------------------------------------- spec
    body_pts = F(np.vstack([p["mesh"].vertices for p in chassis]))
    front_x = max(float(body_pts[:, 0].max()), float(axle_b[0] + tip_r))
    spec = {
        "name": "Benny R. Johm (CRC Kinetic, big-wedge config)",
        "class": "12lb",
        "mesh_dir": "../../meshes/benny",
        "visual_parts": body_vis,
        "team_markers": [F(np.array(p)).round(4).tolist() for p in TEAM_MARKERS_CAD],
        "team_marker_r": 0.012,
        "collision": {"body_hulls": hulls["body"], "wedge_hulls": hulls["wedge"], "body_boxes": []},
        "footprint": {"x": [round(float(body_pts[:, 0].min()), 4), round(front_x, 4)],
                      "half_width": round(float(np.abs(body_pts[:, 1]).max()), 4)},
        "mass_lb": 12.0,
        "chassis_com_cad": com_b.round(5).tolist(),
        "chassis_inertia_full": [float(Ic_b[0, 0]), float(Ic_b[1, 1]), float(Ic_b[2, 2]),
                                 float(Ic_b[0, 1]), float(Ic_b[0, 2]), float(Ic_b[1, 2])],
        "chassis_mass_nominal": round(Mc * 1e-3, 4),
        "chassis_inertia_box": [0.25, 0.36, 0.09],
        "extra_masses": [],
        "wheels": wheels_json,
        "scoring": {"sEB": 0.5, "sTE": -0.4, "sWC": 0.0,
                    "notes": "Aaron (Dec 2026): a drum wins by getting the wedge under the opponent (wedge->body 0.5); "
                             "the big wedge is armour (their weapon->our wedge -0.4); clashes 0 because the sim has no "
                             "impact physics and Benny's drum stores less energy than Apollo's or Beater's."},
        "coupling": f"HTD-5M-style belt per side: {BELT_TEETH[0]}T pulley on the driven rear wheel -> {BELT_TEETH[1]}T "
                    f"groove on the front hub, so the front wheel turns at {ratio:.3f}x the rear (its 50 mm cleat "
                    "tips then run ~8% slower than the 39.6 mm rear cleats: the real robot scrubs the same way)",
        "drive": {"kv": 1090, "gear": 14, "R": 0.076, "eff": 0.85, "ilim": 35, "battV": 24.0, "tireMu": 1.0,
                  "notes": "Same as Apollo (team): BadAss 2320-1090kv + Repeat Ultra Mk2 14:1 per side directly on the "
                           "rear cleat wheel (inside the billet), Repeat AM32 35A ESC; R adds battery + wiring. Shared "
                           "6S LiHV 4500 (Spring 2026) -> 24 V. Rear: cleat only, r 39.6 mm (CAD). Front: urethane + "
                           "cleat, r 50 mm rebuilt (missing in the CAD). tireMu is a guess."},
        "weapon": {"type": "vertical", "axle": axle_b.round(5).tolist(), "axis": [0, -1, 0],
                   "mass": round(Mw * 1e-3, 4),
                   "inertia": [[float(Iw_b[r, c]) for c in range(3)] for r in range(3)],
                   "tip_r": round(tip_r, 4), "teeth": 2, "half_width": 0.09,
                   "hulls": hulls["weapon"], "visual_parts": wpn_vis,
                   "kv": 890, "R": 0.034, "ilim": 120, "ratio": 1.0, "drag": 21.6, "competition": 0.65,
                   "throttle_map": [[0.0, 0.0], [0.5, 0.597], [1.0, 1.0]],
                   "throttle_map_notes": "Values are motor drive fractions. Spring 2025 frequency test: ~10,000 rpm at "
                                         "50% stick and a 13,200 rpm plateau at the top (only ~2,000 rpm between 50 and "
                                         "100%). With the 120 A limit the sim reaches the plateau from ~75% stick.",
                   "notes": "Hub-motor drum (2-tooth S7 blade, 3.5 in dia, revamp geometry from the CAD, "
                            f"{props(blade)[0]:.0f} g) + TPU shock absorber + half of the BadAss 3530-890kv (321 g, "
                            "0.014 ohm) as the spinning can; direct drive (ratio 1). 120A ESC. Drag fitted so the "
                            "120 A current limit holds the measured 13,200 rpm plateau (Spring 2025; old blade): "
                            "~1.8 kW at full speed, matching the measured 3,600 mAh per 3 min at top speed."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1))
    json.dump({"mass_g": {p["path"]: round(p["mass_g"], 2) for p in parts if p["mass_g"] > 3},
               "groups": {p["path"]: p["group"] for p in parts},
               "printed_effective_density": k_print, "chassis_g": Mc, "weapon_g": Mw, "total_g": total},
              open(OUT_MESH / "benny_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
