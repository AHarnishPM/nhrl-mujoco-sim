#!/usr/bin/env python3
"""Build the Mech Tyson sim model (CRC "Team 5", 3 lb vertical spinner: two-tooth steel bar on a live shaft between
two uprights, belted straight off the weapon motor's bell, behind a full-width wedge; machined billet U-chassis,
4WD with the rear wheels on Repeat gearmotors and the fronts belted 1:1) from its Fusion STEP export.

    python tools/robot_import/build_mech_tyson.py "/path/to/Mech Tyson Full CAD.step"

Needs `pip install -r requirements-tools.txt` plus `cascadio`. Shares helpers with build_benny.py.
Output: models/meshes/mech_tyson/*.stl + models/robots/mech_tyson/robot.json. Robot id: `mech_tyson`.

CAD frame (mm): x = lateral (+x = robot LEFT), y = up, z = forward (the wedge is at +z).
Body frame: +x forward, +y left, +z up, origin on the floor mid-wheelbase, laterally centred on the billet:
    X = z - z_mid,  Y = x - x_mid,  Z = y - y_ground
The front and rear wheel bottoms differ by 0.2 mm in the CAD (CAD noise), so no pitch is applied.

What the CAD / BOM give and what is assumed (see also the robot.json notes and the README):
  * Dropped: "Top Plate:1 / Chassis:1_1", an exact copy of the billet stacked 36.8 mm higher (its axle holes sit 37 mm
    above the real axles, its floor overlaps the top plate). A reference copy left visible in the top-plate component.
  * The BOM (Team 5 template, Dec 5 2026) lists only the weapon motor (BadAss 2310-900, 58 g; the CAD draws the 2315
    model) and the two drive gearmotors (Repeat "Max Brushless 2006 Mk2", 66 g each). Everything else is CAD volume x a
    guessed density (DENS), and the electronics (battery, ESCs, receiver, switch, wiring) are not drawn: ELECTRONICS.
  * No belts are drawn. Every wheel has the same pulley moulded on its inner face -> the fronts are belted 1:1 to the
    driven rears. The weapon pulley (r 15.25 mm) sits in line with the 2315/2310 can (r 14.55 mm): the belt runs on the
    bell, ratio 1.048.
  * Battery not in the BOM: a 4S pack is assumed (BATT_V). Drive motor kv / gearbox from the Repeat Drive Max that Bink
    uses (2100 kv, 27:1); the Repeat page could not be read.
"""

from __future__ import annotations

import json
import pathlib
import re
import sys

import numpy as np
import trimesh
import fast_simplification as fs
from scipy.spatial import ConvexHull

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from build_benny import srgb, has, closed_volume, mesh_inertia, shift   # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT_MESH = ROOT / "models" / "meshes" / "mech_tyson"
OUT_SPEC = ROOT / "models" / "robots" / "mech_tyson"
LB = 453.59237

DROP_KEYS = ("Top Plate:1 / Chassis:1_1",)
HIDDEN = ("Magnet", "23x10x", "SMR84ZZ", "694HZZ", "Spacer-4mm", "C-Clip")     # motor internals: mass only, no visual
WPN_MOTOR_KEY = "BA-2315-Motor"
WEAPON_KEYS = ("Weapon:1", "Weapon shaft")

# ------------------------------------------------------------------ masses
BOM_G = {"weapon_motor": 58.0,        # BadAss 2310-900kv (BOM; maker: 58.0 g)
         "drive_motor": 66.0}         # Repeat Max Brushless 2006 Mk2 beetleweight planetary gearmotor, each (BOM)
# densities (g/cc) by CAD body name: all GUESSES (no materials in the BOM)
DENS = [("Weapon:1", 7.85),           # two-tooth bar: hardened steel (AR500 / S7 class)
        ("Weapon shaft", 2.70),       # live shaft + bell-drive pulley in one body: 6061
        ("Weapon Uprights", 2.70),    # 6061 (same appearance as the shaft)
        ("/ Chassis:1", 2.70),        # "Billet Body": machined 6061 bucket (1.3 mm walls)
        ("Top Plate", 2.70),          # hex-pocketed 2.3 mm plate: 6061
        ("Brace", 2.70),              # motor / wheel braces: 6061
        ("Front Wheel Shaft", 7.85),   # steel stub axles
        ("Horizontal Wedge", 1.22),   # printed (TPU / nylon class): same appearance as the guards
        ("Wheel Guard", 1.22),
        ("wheelbase", 1.20)]          # printed wheel with the belt pulley moulded in
BATT_V = 15.6                         # ASSUMED 4S LiPo, ~3.9 V/cell under load (Bink's 5S is modelled at 19.5 V)
ELECTRONICS = {                       # not in the CAD or BOM: grams, CAD-mm centre, CAD-mm box (x, y, z); all guesses
    "battery 4S 650 mAh": (80.0, (88.9, 18.0, -108.0), (55.0, 28.0, 32.0)),   # rear bay between the drive gearmotors
    "ESCs + receiver + switch": (32.0, (19.0, 18.0, -45.0), (30.0, 25.0, 70.0)),   # left side arm of the billet
    "wiring, screws, belts": (40.0, (88.9, 20.0, -90.0), (170.0, 30.0, 120.0)),
}
TEAM_MARKERS_CAD = [(19.0, None, -60.0), (158.8, None, -60.0)]      # on the top plate's side arms (height filled in)


def colour_name(rgb):
    return "c%02x%02x%02x" % tuple(int(round(float(c) * 255 / 4) * 4) for c in rgb[:3])


# ------------------------------------------------------------------ load
def load_parts(src):
    import cascadio
    src = pathlib.Path(src)
    glb = src
    if src.suffix.lower() in (".step", ".stp"):
        glb = pathlib.Path("/tmp/mech_tyson_import.glb")
        cascadio.step_to_glb(str(src), str(glb), 0.05, 0.25)
    sc = trimesh.load(glb, force="scene")
    g = sc.graph
    solids = {}
    for node in g.nodes_geometry:
        T, gname = g[node]
        path, cur = [], node
        while cur != g.base_frame:
            path.append(cur)
            cur = g.transforms.parents[cur]
        key = re.sub(r"_[0-9a-f]{6}$", "", " / ".join(path[::-1]))     # face-colour bodies of one solid
        m = sc.geometry[gname].copy()
        m.apply_transform(T)
        col = srgb(np.array(m.visual.material.baseColorFactor[:3], float) / 255.0)
        solids.setdefault(key, []).append((trimesh.Trimesh(m.vertices * 1000.0, m.faces, process=False), col))
    parts, dropped = [], []
    for key, pieces in solids.items():
        if any(k in key for k in DROP_KEYS):
            dropped.append(key)
            continue
        m = trimesh.util.concatenate([q for q, _ in pieces])
        m.merge_vertices()
        trimesh.repair.fix_winding(m)
        if m.volume < 0:
            m.invert()
        rgb = max(pieces, key=lambda qc: qc[0].area)[1]
        parts.append({"path": key, "mesh": trimesh.Trimesh(m.vertices, m.faces, process=False), "rgb": rgb})
    assert len(dropped) == 1, f"expected the one stacked chassis copy, dropped {dropped}"
    print("dropped:", dropped)
    return parts


class Frame:
    """CAD mm -> body m (a pure axis permutation + offset: right-handed both ways)."""

    def __init__(self, x_mid, y_ground, z_mid):
        self.o = np.array([x_mid, y_ground, z_mid], float)

    def __call__(self, v):
        v = np.asarray(v, float) - self.o
        return np.stack([v[..., 2], v[..., 0], v[..., 1]], -1) * 1e-3

    @staticmethod
    def inertia(I_cad_g_mm2):
        P = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)    # body = P @ cad
        return P @ I_cad_g_mm2 @ P.T * 1e-9


def find(parts, key):
    out = [p for p in parts if key in p["path"]]
    assert out, f"no CAD body matches {key!r}"
    return out


def box_I(m, e):
    return np.diag([e[1] ** 2 + e[2] ** 2, e[0] ** 2 + e[2] ** 2, e[0] ** 2 + e[1] ** 2]) * m / 12


# ------------------------------------------------------------------ main
def main(src):
    np.random.seed(0)
    parts = load_parts(src)
    print(f"{len(parts)} CAD bodies")
    for p in parts:
        assert closed_volume(p["mesh"]) is not None or p["mesh"].volume > 0, p["path"]

    # ---------------------------------------------------------------- groups
    WHEELS = ("fl", "fr", "rl", "rr")
    billet = find(parts, "Mech Tyson Full CAD / Chassis:1")[0]["mesh"]
    blo, bhi = billet.bounds
    x_mid = (blo[0] + bhi[0]) / 2
    for p in parts:
        p["group"] = "chassis"
        if has(p, WEAPON_KEYS):
            p["group"] = "weapon"
        elif "wheelbase" in p["path"]:                     # by position: front = "Front Wheel Assembly", +x = left
            front = "Front Wheel Assembly" in p["path"]
            assert front or "Rear Drivetrain Assembly" in p["path"]
            p["group"] = ("f" if front else "r") + ("l" if p["mesh"].bounds.mean(0)[0] > x_mid else "r")
    assert sorted(p["group"] for p in parts if "wheelbase" in p["path"]) == sorted(WHEELS)

    # ---------------------------------------------------------------- wheels: contact ring (CAD mm)
    wc, wr, whw = {}, {}, {}
    for k in WHEELS:
        m = next(p for p in parts if p["group"] == k)["mesh"]
        lo, hi = m.bounds
        c = (lo + hi) / 2
        r = np.hypot(m.vertices[:, 1] - c[1], m.vertices[:, 2] - c[2])
        ring = m.vertices[r > r.max() - 0.6]                     # the tread rib
        wc[k] = np.array([(ring[:, 0].min() + ring[:, 0].max()) / 2, c[1], c[2]])
        wr[k] = float(r.max())
        whw[k] = float(np.ptp(ring[:, 0])) / 2
        side = "l" if wc[k][0] > x_mid else "r"                 # +x = left
        assert side == k[1], f"wheel {k} on the wrong side"
    side_ok = all((wc["f" + s][2] > wc["r" + s][2]) for s in "lr")
    assert side_ok, "front wheels must be at larger CAD z (forward)"
    R = float(np.mean(list(wr.values())))
    y_ground = min(wc[k][1] - wr[k] for k in WHEELS)
    z_mid = (np.mean([wc["fl"][2], wc["fr"][2]]) + np.mean([wc["rl"][2], wc["rr"][2]])) / 2
    F = Frame(x_mid, y_ground, z_mid)
    print("wheels (CAD):", {k: (v.round(2).tolist(), round(wr[k], 2), round(whw[k], 2)) for k, v in wc.items()})
    print(f"ground y {y_ground:.2f}; billet bottom {blo[1] - y_ground:.2f} mm above the floor; wheel r {R:.2f}")

    # ---------------------------------------------------------------- weapon axle, belt ratio
    shaft = find(parts, "Weapon shaft")[0]["mesh"]
    axle_yz = shaft.bounds.mean(0)[1:]
    blade = find(parts, "Weapon:1")[0]["mesh"]
    rb = np.hypot(blade.vertices[:, 1] - axle_yz[0], blade.vertices[:, 2] - axle_yz[1])
    tip_r_mm = float(rb.max())
    pulley_r = float(np.ptp(shaft.vertices[:, 1])) / 2
    can = find(parts, "2315-Fluxring")[0]["mesh"]
    can_r = float(np.ptp(can.vertices[:, 1])) / 2
    wpn_ratio = pulley_r / can_r
    assert abs(tip_r_mm - 38.6) < 1.0 and abs(pulley_r - 15.25) < 0.2, (tip_r_mm, pulley_r)
    # pulley in line with the motor can (bell drive)?
    sx, cx = (shaft.vertices[np.hypot(shaft.vertices[:, 1] - axle_yz[0], shaft.vertices[:, 2] - axle_yz[1]) > 12, 0],
              can.vertices[:, 0])
    print(f"weapon axle (CAD y, z) {axle_yz.round(2).tolist()}, tip r {tip_r_mm:.2f} mm, lowest tip "
          f"{axle_yz[0] - tip_r_mm - y_ground:.1f} mm above the floor; pulley r {pulley_r:.2f} (x {sx.min():.1f}..{sx.max():.1f}) "
          f"/ can r {can_r:.2f} (x {cx.min():.1f}..{cx.max():.1f}) = belt ratio {wpn_ratio:.3f}")

    # ---------------------------------------------------------------- masses (g)
    for p in parts:
        v = p["mesh"].volume / 1000
        p["v"] = v
        if WPN_MOTOR_KEY in p["path"]:
            p["bucket"] = "wmotor"
        elif "Repeat Max 2006" in p["path"]:
            p["bucket"] = "drive"
        else:
            d = next((d for k, d in DENS if k in p["path"]), None)
            assert d is not None, f"no density for {p['path']}"
            p["mass_g"] = v * d
    for b, total in (("wmotor", BOM_G["weapon_motor"]), ("drive", None)):
        ps = [p for p in parts if p.get("bucket") == b]
        if b == "drive":
            for p in ps:
                p["mass_g"] = BOM_G["drive_motor"]
            assert len(ps) == 2
        else:
            tv = sum(p["v"] for p in ps)
            for p in ps:
                p["mass_g"] = total * p["v"] / tv
    cad_g = sum(p["mass_g"] for p in parts)
    elec_g = sum(e[0] for e in ELECTRONICS.values())
    print("masses (g): " + ", ".join(f"{k} {sum(p['mass_g'] for p in parts if k in p['path']):.0f}" for k in
                                     ("Weapon:1", "Weapon shaft", "Uprights", "/ Chassis:1", "Top Plate", "Wedge", "Guard",
                                      "wheelbase", "Brace", "BA-2315", "Repeat")))
    total = cad_g + elec_g
    print(f"CAD bodies {cad_g:.0f} g + electronics (guessed) {elec_g:.0f} g = {total:.0f} g = {total / LB:.3f} lb")
    assert 0.8 * 3 * LB < total < 3.05 * LB, "mass estimate is off"

    # ---------------------------------------------------------------- inertia (CAD mm, g)
    def props(items):
        M = sum(m for m, _, _ in items)
        com = sum(m * c for m, c, _ in items) / M
        return M, com, sum(shift(Ii, m, c - com) for m, c, Ii in items)

    def items_of(ps):
        return [(p["mass_g"], *mesh_inertia(p["mesh"], p["mass_g"])) for p in ps]

    wpn = [p for p in parts if p["group"] == "weapon"]
    Mw, comw, Iw = props(items_of(wpn))
    axle = np.array([comw[0], *axle_yz])
    Iw_ax = shift(Iw, Mw, comw - axle)
    Iw_b = F.inertia(Iw_ax)
    print(f"weapon {Mw:.0f} g (bar {find(parts, 'Weapon:1')[0]['mass_g']:.0f} + shaft/pulley), I_axial {Iw_b[1, 1]:.3e} kg m^2, "
          f"COM {np.hypot(*(comw[1:] - axle_yz)):.2f} mm off the axle (put on it in the sim)")
    lumps = [(g, np.array(c, float), box_I(g, np.array(e, float))) for g, c, e in ELECTRONICS.values()]
    chassis = [p for p in parts if p["group"] == "chassis"]
    Mc, comc, Ic = props(items_of(chassis) + lumps)
    wheels = {k: props(items_of([p for p in parts if p["group"] == k])) for k in WHEELS}
    total = Mc + Mw + sum(w[0] for w in wheels.values())
    com_all = (Mc * comc + Mw * axle + sum(w[0] * w[1] for w in wheels.values())) / total
    cb = F(com_all)
    fx, rx = F(wc["fl"])[0], F(wc["rl"])[0]
    front_share = (cb[0] - rx) / (fx - rx)
    print(f"total {total:.0f} g = {total / LB:.3f} lb (chassis {Mc:.0f}, weapon {Mw:.0f}, wheels "
          f"{sum(w[0] for w in wheels.values()):.0f}); robot COM body {(cb * 1000).round(1).tolist()} mm -> "
          f"{front_share:.0%} on the front wheels")
    assert rx < cb[0] < fx and abs(cb[1]) < 0.02, "COM outside the wheelbase"

    # ---------------------------------------------------------------- visuals
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()

    def decimate(m, n):
        try:
            v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32),
                                target_reduction=max(0.0, 1 - n / len(m.faces)))
            return trimesh.Trimesh(v, ff, process=False)
        except Exception:
            return m

    def simplified(p):
        m, path = p["mesh"], p["path"]
        if any(k in path for k in HIDDEN):
            return None
        if WPN_MOTOR_KEY in path:                          # visible in the notch under the weapon
            return decimate(m, 600) if len(m.faces) > 600 else m
        if "Repeat Max" in path:                           # inside the billet
            return decimate(m, 1500)
        return decimate(m, 8000) if len(m.faces) > 8000 else m

    palette = {}

    def export(ps, prefix, origin_b):
        by_col = {}
        for p in ps:
            m = simplified(p)
            if m is None or not len(m.faces):
                continue
            c = np.array(p["rgb"][:3], float)
            name = colour_name(c)
            palette[name] = [round(float(x), 3) for x in (*(np.round(c * 63) / 63), 1.0)]
            by_col.setdefault(name, []).append(m)
        out, nf = [], 0
        for col, ms in sorted(by_col.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(F(m.vertices) - origin_b, m.faces, process=False)
            fname = f"{prefix}_{col}.stl"
            m.export(OUT_MESH / fname)
            out.append({"mesh": fname, "rgba": palette[col]})
            nf += len(m.faces)
        return out, nf

    axle_b = F(axle)
    body_vis, nb = export(chassis, "mt_body", np.zeros(3))
    wpn_vis, nw = export(wpn, "mt_weapon", axle_b)
    print(f"visual faces: body {nb}, weapon {nw}")

    wheels_json = []
    for k in ("fl", "fr", "rl", "rr"):
        pos = F(wc[k])
        pos[2] = R * 1e-3                                  # both axles at the mean contact radius (CAD differs 0.2 mm)
        vis, _ = export([p for p in parts if p["group"] == k], f"mt_wheel_{k}", pos)
        w = {"name": k, "side": k[1], "driven": k[0] == "r", "pos": pos.round(5).tolist(), "radius": round(R * 1e-3, 5),
             "half_width": round(whw[k] * 1e-3, 5), "mass": round(wheels[k][0] * 1e-3, 4), "visual_parts": vis}
        if k[0] == "f":
            w["belt_ratio"] = 1.0
        wheels_json.append(w)

    # ---------------------------------------------------------------- collision hulls (body frame)
    hulls = {"body": [], "wedge": [], "weapon": []}

    def save_hull(pts_b, name, kind, origin=np.zeros(3)):
        pts_b = np.asarray(pts_b, float)
        if len(pts_b) < 8:
            return
        ConvexHull(pts_b)
        trimesh.Trimesh(pts_b - origin, process=False).convex_hull.export(OUT_MESH / f"{name}.stl")
        hulls[kind].append(name)

    def pts_of(m, n=20000):
        return np.vstack([m.vertices, m.sample(n)])

    def slabs(P, axis, n, name, kind, overlap=1.0):
        e = np.linspace(P[:, axis].min(), P[:, axis].max(), n + 1)
        for j in range(n):
            save_hull(F(P[(P[:, axis] >= e[j] - overlap) & (P[:, axis] <= e[j + 1] + overlap)]), f"{name}{j}", kind)

    # billet + top plate: U shape -> rear block + two side arms
    tp = find(parts, "Top Plate:1 / =>")[0]["mesh"]
    U = np.vstack([pts_of(billet, 40000), pts_of(tp, 20000)])
    notch_x = (38.1, 114.3)
    Bs = pts_of(billet, 60000)
    notch_z = float(Bs[(Bs[:, 0] > notch_x[0] + 5) & (Bs[:, 0] < notch_x[1] - 5), 2].max())    # back wall of the weapon notch
    assert -95 < notch_z < -80, notch_z
    save_hull(F(U[U[:, 2] <= notch_z + 0.5]), "col_billet_rear", "body")
    save_hull(F(U[(U[:, 2] >= notch_z - 1) & (U[:, 0] <= notch_x[0] + 0.5)]), "col_billet_l", "body")
    save_hull(F(U[(U[:, 2] >= notch_z - 1) & (U[:, 0] >= notch_x[1] - 0.5)]), "col_billet_r", "body")
    for i, p in enumerate(find(parts, "Weapon Uprights")):
        save_hull(F(pts_of(p["mesh"], 6000)), f"col_upright{i}", "body")
    for s, p in (("l", find(parts, "Left Wheel Guard")[0]), ("r", find(parts, "Right Wheel Guard")[0])):
        slabs(pts_of(p["mesh"]), 2, 6, f"col_guard_{s}", "body")
    motor = [p["mesh"] for p in parts if WPN_MOTOR_KEY in p["path"] and "Shaft" not in p["path"]]
    motor.append(find(parts, "Weapon Motor Brace")[0]["mesh"])
    save_hull(F(np.vstack([m.vertices for m in motor])), "col_wpn_motor", "body")
    wedge = trimesh.util.concatenate([p["mesh"] for p in find(parts, "Horizontal Wedge")])
    for j, piece in enumerate(sorted(wedge.split(only_watertight=False), key=lambda m: m.bounds.mean(0)[0])):
        n = max(1, int(round(piece.extents[0] / 15.0)))
        slabs(pts_of(piece), 0, n, f"col_wedge{j}_", "wedge")
    # weapon: two-tooth bar in 20 deg sectors about the axle (keeps the gaps between the teeth), + the pulley hub
    P = pts_of(blade, 60000)
    ang = np.arctan2(P[:, 2] - axle_yz[1], P[:, 1] - axle_yz[0])
    NS = 18
    for j in range(NS):
        a0 = -np.pi + j * 2 * np.pi / NS
        save_hull(F(P[(ang >= a0 - 0.02) & (ang <= a0 + 2 * np.pi / NS + 0.02)]), f"col_blade{j:02d}", "weapon", axle_b)
    save_hull(F(pts_of(shaft, 8000)), "col_wpn_hub", "weapon", axle_b)
    print("hulls:", {k: len(v) for k, v in hulls.items()})

    # ---------------------------------------------------------------- spec
    body_pts = F(np.vstack([p["mesh"].vertices for p in chassis]))
    tip_r = tip_r_mm * 1e-3
    up = tp.face_normals[:, 1] > 0.999                       # plate top surface: the level with the most upward-facing area
    lv = np.round(tp.triangles_center[up, 1], 1)             # (the domes stick up higher; vertex percentiles land on them)
    tp_top = float(max(np.unique(lv), key=lambda h: tp.area_faces[up][lv == h].sum()))
    markers = [F(np.array([x, tp_top + 1.0, z])).round(4).tolist() for x, _, z in TEAM_MARKERS_CAD]
    wedge_b = F(wedge.vertices)
    spec = {
        "name": "Mech Tyson (CRC Team 5, 3 lb vertical spinner)",
        "class": "3lb",
        "mesh_dir": "../../meshes/mech_tyson",
        "visual_parts": body_vis,
        "team_markers": markers,
        "team_marker_r": 0.012,
        "collision": {"body_hulls": hulls["body"], "wedge_hulls": hulls["wedge"], "body_boxes": []},
        "footprint": {"x": [round(float(body_pts[:, 0].min()), 4), round(float(body_pts[:, 0].max()), 4)],
                      "half_width": round(float(np.abs(body_pts[:, 1]).max()), 4)},
        "mass_lb": round(total / LB, 3),
        "mass_notes": f"As designed, estimated: {total / LB:.2f} lb (not weighed; the BOM has no total). BOM weights for the "
                      "weapon motor (BadAss 2310-900, 58 g) and the two Repeat gearmotors (66 g each); every other part is "
                      "CAD volume x a guessed density: steel bar, 6061 billet / top plate / uprights / shaft / braces, "
                      "printed wedge, guards and wheels. Battery (4S 650 mAh, 80 g, rear bay), ESCs + receiver + switch "
                      "(32 g) and wiring/screws/belts (40 g) are not in the CAD: guessed. The stacked copy of the billet "
                      "in the STEP's top-plate component is dropped. Kept at the estimate (Aaron), not scaled to the 3 lb limit.",
        "chassis_com_cad": F(comc).round(5).tolist(),
        "chassis_inertia_full": [float(x) for x in (F.inertia(Ic)[0, 0], F.inertia(Ic)[1, 1], F.inertia(Ic)[2, 2],
                                                     F.inertia(Ic)[0, 1], F.inertia(Ic)[0, 2], F.inertia(Ic)[1, 2])],
        "chassis_mass_nominal": round(Mc * 1e-3, 4),
        "chassis_inertia_box": [0.2, 0.19, 0.055],
        "extra_masses": [],
        "wheels": wheels_json,
        "coupling": "4WD: a Repeat gearmotor on each rear wheel; each front wheel belted 1:1 from the rear (same pulley "
                    "moulded into every wheel; belts not drawn in the CAD).",
        "drive": {"kv": 2100, "gear": 27, "R": 0.22, "eff": 0.85, "ilim": 8, "battV": BATT_V, "tireMu": 0.8,
                  "notes": "Repeat 'Max Brushless 2006 Mk2' beetleweight gearmotor per side (BOM). kv 2100 / 27:1 / R 0.22 "
                           "ohm / AM32 8 A limit copied from Bink's Repeat Drive Max (the Repeat page could not be read: "
                           "ASSUMED). Battery not in the BOM: ASSUMED 4S at 15.6 V under load. Printed wheels, contact "
                           f"r {R:.1f} mm (the tread rib); tireMu 0.8 is a guess (as Bink)."},
        "weapon": {"type": "vertical", "axle": axle_b.round(5).tolist(), "axis": [0, -1, 0],
                   "mass": round(Mw * 1e-3, 4),
                   "inertia": [[float(Iw_b[r, c]) for c in range(3)] for r in range(3)],
                   "tip_r": round(tip_r, 4), "teeth": 2,
                   "half_width": round(float(np.ptp(blade.vertices[:, 0])) / 2e3, 4),
                   "hulls": hulls["weapon"], "visual_parts": wpn_vis,
                   "kv": 900, "R": 0.20, "ilim": 30, "ratio": round(wpn_ratio, 4), "drag": 10,
                   "notes": f"Two-tooth bar, {blade.volume / 1000:.1f} cc, steel ASSUMED ({find(parts, 'Weapon:1')[0]['mass_g']:.0f} g), "
                            f"tip r {tip_r_mm:.1f} mm, on a live shaft with the pulley in one 6061 body, between two uprights. "
                            "BadAss 2310-900kv (BOM; Rm 0.165 ohm phase-phase, 16 A continuous, 58 g; the CAD draws the 2315 "
                            "model): the belt runs straight on the motor can, pulley r 15.25 / can r 14.55 = "
                            f"{wpn_ratio:.3f}. R 0.20 adds the battery and wiring. ESC not in the BOM: 30 A limit ASSUMED. "
                            "Drag 10% (as Bink) is a guess: no measured rpm."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1, ensure_ascii=False))
    json.dump({"mass_g": {p["path"]: round(p["mass_g"], 2) for p in parts if p["mass_g"] > 1},
               "electronics_g": {k: v[0] for k, v in ELECTRONICS.items()},
               "groups": {p["path"]: p["group"] for p in parts if p["group"] != "chassis"},
               "chassis_g": Mc, "weapon_g": Mw, "total_g": total, "front_load_share": front_share,
               "wheel_r_mm": R, "weapon_tip_r_mm": tip_r_mm, "weapon_belt_ratio": wpn_ratio,
               "wedge_bottom_mm": float(wedge_b[:, 2].min() * 1000), "billet_bottom_mm": float(blo[1] - y_ground)},
              open(OUT_MESH / "mech_tyson_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
