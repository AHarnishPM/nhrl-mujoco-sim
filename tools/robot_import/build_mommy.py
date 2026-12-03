#!/usr/bin/env python3
"""Build the Mommy Issues sim model (CRC, 3 lb "for fun" robot: aluminium box, two rear drive wheels, two
front floor sliders, and an arm weapon: two posts holding signs, swung about a lateral axle by a geared
brushless motor) from its Fusion STEP export.

    python tools/robot_import/build_mommy.py "/path/to/Mommy Issues.step"     # or a .glb from cascadio

Needs `pip install -r requirements-tools.txt` plus `cascadio`. Output: models/meshes/mommy_issues/*.stl +
models/robots/mommy_issues/robot.json. Robot id: `mommy_issues`.

CAD frame (mm): x = lateral (+x = robot left), y = up, z = forward (the face plate is at +z).
Body frame: +x forward, +y left, +z up, origin on the floor under the drive-wheel axle, laterally centred:
    X = z - Z_AXLE, Y = x - X_MID, Z = y - Y_GROUND
The wheel bottoms and the slider domes sit within 0.1 mm of each other in the CAD, so no pitch is needed.

The CAD is incomplete (the team's words): the drive motors (2204-2300kv) are drawn on the wheels with no
gearbox, and the weapon motor sits 25 mm off the arm axle with nothing between them. Modelled with an assumed
drive gearbox (DRIVE_GEAR) and a 25:1 arm gearbox (Aaron's choice). The robot is ~4.4 lb as designed (BOM;
the 1/4" 6061 box alone is ~2.5 lb): Aaron chose to model it as designed.

Paint follows the team's Fusion render (the STEP only has black/white): red fabric sides and back, black
fabric top, grey front plate with the cut-out face (black inlay), gold trim at the front corners, gold
leather signs on silver posts. The face is kept at full detail (never decimated).
"""

from __future__ import annotations

import json
import math
import pathlib
import re
import sys

import numpy as np
import trimesh
import fast_simplification as fs
from scipy.spatial import ConvexHull

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from build_benny import srgb, has, volume_cc, mesh_inertia, shift   # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT_MESH = ROOT / "models" / "meshes" / "mommy_issues"
OUT_SPEC = ROOT / "models" / "robots" / "mommy_issues"
LB = 453.59237

# ------------------------------------------------------------------ BOM ("Group 2 Base Kit BOM.xlsx", lb -> g)
TOTAL_LB = 4.4014252                  # BOM "Total Weight"
BOM_G = {
    "battery": 0.370377 * LB,         # Turnigy nano-tech 3S 2200 mAh 25C
    "switch": 0.01 * LB,              # FingerTech mini switch
    "esc": 0.209439 * LB,             # each of 3: 80 A (2-6S) bidirectional ESC, 4 A SBEC
    "drive_motor": 0.0551156 * LB,    # each of 2: Racerstar 2300 kv (2204 in the CAD)
    "weapon_motor": 0.132 * LB,       # PropDrive v2 2826 1100 kv
    "axle": 0.113 * LB,               # 1/4" carbon steel rod, 8"
    "arm": 2 * 0.165 * LB,            # 2x 3/4 x 3/4 x 3" aluminium bar stock -> posts, elbows, signs
    "wheel": 0.03875 * LB,            # each of 2: BaneBots T40 2-3/8" x 0.4" (cut down to 2" x 1/2" in the CAD)
}
AL = 2.70                             # 6061 chassis (BOM: 27 in^3 of 1/4" plate, 2.63 lb)
EST_G = {"receiver": 15.0,            # FS-iA6B class receiver (BOM lists 0 lb)
         "slider_density": 1.24,      # domes: printed PLA (guess)
         "bearing": 3.0}              # 60355K151 flanged 1/4" ball bearing (each, guess)

DRIVE_GEAR = 23.0                     # ASSUMED: no gearbox in the CAD or BOM (direct drive would be ~70 m/s no-load)
# Arm: a position servo (Aaron: servo-style control instead of the BOM's 2826 + ESC), sized like the 2826 (~60 g):
# a standard-size high-voltage servo, ~30 kg cm stall and 0.10 s / 60 deg no-load (e.g. Savox/Power HD HV class).
SERVO = {"stall_torque": 2.94,        # N m (30 kg cm)
         "speed_s_per_60": 0.10,      # s per 60 deg, no load
         "band_deg": 6.0,             # full power until this close to the target, then proportional
         "armature": 2.0e-3,          # kg m^2: servo motor rotor x gear ratio^2 seen at the output (estimate)
         "damping": 0.002}            # N m s / rad: gear-train friction

PALETTE = {"red": [0.67, 0.20, 0.17, 1], "top": [0.13, 0.13, 0.13, 1], "front": [0.62, 0.62, 0.64, 1],
           "gold": [0.72, 0.56, 0.10, 1], "black": [0.04, 0.04, 0.04, 1], "metal": [0.78, 0.79, 0.80, 1],
           "dark": [0.25, 0.25, 0.26, 1], "wheel": [0.72, 0.72, 0.73, 1], "slider": [0.90, 0.90, 0.90, 1],
           "copper": [0.80, 0.47, 0.37, 1]}
SHELL_KEYS = ("BaseChassis:1 / =>[0:1:1:23]", "BaseChassis:1 / Component1:1", "BaseChassis:1 / Component1(Mirror):1")
DROP_KEYS = ("Winding", "Magnet", "Leads")              # hidden inside the motors
TEAM_MARKERS = [(-0.012, 0.045, None), (-0.012, -0.045, None)]   # body X, Y on the top plate (Z filled in)


# ------------------------------------------------------------------ load
def load_parts(src):
    import cascadio
    src = pathlib.Path(src)
    glb = src
    if src.suffix.lower() in (".step", ".stp"):
        glb = pathlib.Path("/tmp/mommy_import.glb")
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
    parts = []
    for key, pieces in solids.items():
        if has({"path": key}, DROP_KEYS):
            continue
        m = trimesh.util.concatenate([q for q, _ in pieces])
        m.merge_vertices()
        trimesh.repair.fix_winding(m)
        if m.volume < 0:
            m.invert()
        parts.append({"path": key, "mesh": trimesh.Trimesh(m.vertices, m.faces, process=False),
                      "pieces": pieces})
    return parts


class Frame:
    """CAD mm -> body m (a pure axis permutation + offset: right-handed both ways)."""

    def __init__(self, x_mid, y_ground, z_axle):
        self.o = np.array([x_mid, y_ground, z_axle], float)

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


# ------------------------------------------------------------------ main
def main(src):
    np.random.seed(0)
    parts = load_parts(src)
    print(f"{len(parts)} CAD solids")

    # ---------------------------------------------------------------- reference geometry (CAD mm)
    wl, wr = find(parts, "ButtWheel v1(Mirror)")[0], find(parts, "ButtWheel:2")[0]     # +x = left
    cl, cr = wl["mesh"].bounds.mean(0), wr["mesh"].bounds.mean(0)
    assert cl[0] > 0 > cr[0], "wheel sides swapped"
    wheel_r = float(wl["mesh"].extents[1]) / 2
    wheel_hw = float(wl["mesh"].extents[0]) / 2
    y_ground = float(min(wl["mesh"].bounds[0][1], wr["mesh"].bounds[0][1]))
    x_mid, z_axle = (cl[0] + cr[0]) / 2, (cl[2] + cr[2]) / 2
    assert abs(wheel_r - 25.4) < 0.2, f"wheel radius changed: {wheel_r}"
    F = Frame(x_mid, y_ground, z_axle)
    shell = [p for p in parts if has(p, SHELL_KEYS)]
    assert len(shell) == 3
    shell_v = np.vstack([p["mesh"].vertices for p in shell])
    smin, smax = shell_v.min(0), shell_v.max(0)
    print(f"wheels r {wheel_r:.2f} hw {wheel_hw:.2f} mm, centre lateral {x_mid:.2f}, axle z {z_axle:.2f}, ground y {y_ground:.2f}; "
          f"shell x {smin[0]:.1f}..{smax[0]:.1f} y {smin[1]:.1f}..{smax[1]:.1f} z {smin[2]:.1f}..{smax[2]:.1f}")

    # arm axle: centre of the two flanged bearings
    brg = find(parts, "Ball Bearing")
    axle_c = np.mean([p["mesh"].bounds.mean(0) for p in brg], 0)
    axle_yz = axle_c[1:]
    print(f"arm axle (CAD y, z) {axle_yz.round(2).tolist()}: {smax[2] - axle_yz[1]:.1f} mm behind the face, "
          f"{axle_yz[0] - y_ground:.1f} mm above the floor")

    # sliders: two printed domes under the front (one solid in the CAD: split it)
    slider_solid = find(parts, "Component4:1")[0]["mesh"]
    domes = [s for s in slider_solid.split(only_watertight=False) if s.extents.max() > 10]
    assert len(domes) in (2, 4), len(domes)                # one dome per side (its flat cap may split off)
    dome_parts = []
    for side in (1, -1):
        ms = [s for s in domes if np.sign(s.bounds.mean(0)[0] - x_mid) == side]
        dome_parts.append(trimesh.util.concatenate(ms))
    sliders = []
    for side, dm in zip(("l", "r"), dome_parts):
        lo, hi = dm.bounds
        r = float(hi[0] - lo[0]) / 2
        c = np.array([(lo[0] + hi[0]) / 2, lo[1] + r, (lo[2] + hi[2]) / 2])     # sphere centre: dome bottom + r
        sliders.append({"name": side, "pos": F(c).round(5).tolist(), "radius": round(r * 1e-3, 5),
                        "bottom_mm": round(float(lo[1] - y_ground), 2)})
    print("sliders:", sliders)

    # ---------------------------------------------------------------- groups + masses (g)
    arm_parts = find(parts, "Arm build")
    for p in parts:
        p["group"] = "chassis"
    for p in arm_parts:
        p["group"] = "weapon"
    wl["group"], wr["group"] = "wl", "wr"

    def set_mass(key, grams):
        hit = find(parts, key)
        vs = [volume_cc(p["mesh"]) for p in hit]
        for p, v in zip(hit, vs):
            p["mass_g"] = grams * v / sum(vs)

    for p in shell:
        p["mass_g"] = volume_cc(p["mesh"]) * AL
    shell_g = sum(p["mass_g"] for p in shell)
    set_mass("Battery", BOM_G["battery"])
    set_mass("Power Switch", BOM_G["switch"])
    for k in ("Brushless ESC:1", "Brushless ESC:3", "Brushless ESC:4"):
        set_mass(k, BOM_G["esc"])
    set_mass("Drive motor:1", BOM_G["drive_motor"])
    set_mass("Drive motor v1(Mirror):1", BOM_G["drive_motor"])
    set_mass("Weapon motor", BOM_G["weapon_motor"])
    set_mass("Receiver", EST_G["receiver"])
    for p in brg:
        p["mass_g"] = EST_G["bearing"]
    find(parts, "Component4:1")[0]["mass_g"] = sum(volume_cc(d) for d in dome_parts) * EST_G["slider_density"]
    for p in find(parts, "face:1"):
        p["mass_g"] = volume_cc(p["mesh"]) * AL            # face inlay: cut from the same plate
    wl["mass_g"] = wr["mass_g"] = BOM_G["wheel"]
    arm_g = BOM_G["axle"] + BOM_G["arm"]
    for p in arm_parts:
        p["mass_g"] = 0.0                                   # set below from the split arm pieces
    missing = [p["path"] for p in parts if "mass_g" not in p]
    assert not missing, f"no mass for {missing}"
    assigned = sum(p["mass_g"] for p in parts) + arm_g
    extra = TOTAL_LB * LB - assigned
    print(f"shell {shell_g:.0f} g (BOM 2.63 lb = {2.63 * LB:.0f} g), arm {arm_g:.0f} g, everything else "
          f"{assigned - shell_g - arm_g:.0f} g -> {extra:.0f} g left for wiring / screws (lump in the middle)")
    assert 0 < extra < 150, "BOM / CAD mass bookkeeping is off"

    # ---------------------------------------------------------------- the arm: axle + per side link/post + sign
    arm_m = trimesh.util.concatenate([p["mesh"] for p in arm_parts])
    pts = np.vstack([arm_m.vertices, arm_m.sample(80000)])
    lat = pts[:, 0] - x_mid
    rel = pts[:, 1:] - axle_yz                              # (up, forward) from the axle
    half_in = (smax[0] - smin[0]) / 2                       # body half width
    signs = [q for p in arm_parts for q, col in p["pieces"] if np.allclose(col, 0, atol=0.05)]   # the black sign plates
    sign_m = trimesh.util.concatenate(signs)
    sign_lo = float(sign_m.bounds[0][1])                    # bottom of the signs (CAD y)
    pieces = {}
    for side, sg in (("l", 1), ("r", -1)):
        s = (np.sign(lat) == sg)
        pieces[f"sign_{side}"] = pts[s & (pts[:, 1] >= sign_lo - 0.01)]
        out = s & (np.abs(lat) > half_in + 1.0) & (pts[:, 1] < sign_lo - 0.01)
        pieces[f"post_{side}"] = pts[out & (rel[:, 0] > 9.0)]
        pieces[f"elbow_{side}"] = pts[out & (rel[:, 0] <= 9.0)]
    pieces["axle"] = pts[(np.abs(lat) <= half_in + 1.0) & (np.abs(rel[:, 0]) < 4.0) & (np.abs(rel[:, 1]) < 4.0)]
    hull_of = {k: trimesh.Trimesh(v, process=False).convex_hull for k, v in pieces.items() if len(v) >= 8}
    vol = {k: h.volume / 1000 for k, h in hull_of.items() if k != "axle"}
    arm_items = []
    axle_len = float(np.ptp(pts[:, 0][np.abs(rel).max(1) < 4.0]))
    for k, h in hull_of.items():
        if k == "axle":
            # 1/4" steel rod along CAD x through the bearings
            m_ax = BOM_G["axle"]
            r = 3.175
            I = np.diag([0.5 * m_ax * r * r, m_ax * (3 * r * r + axle_len ** 2) / 12, m_ax * (3 * r * r + axle_len ** 2) / 12])
            arm_items.append((m_ax, np.array([x_mid, *axle_yz]), I))
        else:
            mg = BOM_G["arm"] * vol[k] / sum(vol.values())
            arm_items.append((mg, h.center_mass, h.moment_inertia / h.volume * mg))
    Mw = sum(m for m, _, _ in arm_items)
    comw = sum(m * c for m, c, _ in arm_items) / Mw
    axle_pt = np.array([comw[0], *axle_yz])
    Iw_ax = sum(shift(Ii, m, c - axle_pt) for m, c, Ii in arm_items)    # about the axle line (COM moved onto it below)
    Iw_b = F.inertia(Iw_ax)
    lever = math.hypot(*(comw[1:] - axle_yz))
    print(f"arm {Mw:.0f} g, COM {lever:.1f} mm from the axle ({(comw[1] - axle_yz[0]):+.1f} up, {(comw[2] - axle_yz[1]):+.1f} fwd), "
          f"I about the axle {Iw_b[1, 1]:.3e} kg m^2 (+ servo {SERVO['armature']:.1e} reflected); "
          f"gravity torque horizontal {Mw * 1e-3 * 9.81 * lever * 1e-3:.3f} N m")

    # range of motion: the signs land on the top plate going back; the floor stops it going forward
    def hits_body(theta):
        c, s = math.cos(theta), math.sin(theta)
        up, fw = rel[:, 0] * c - rel[:, 1] * s, rel[:, 0] * s + rel[:, 1] * c     # rotate about +Y (forward swing > 0)
        y, z = axle_yz[0] + up, axle_yz[1] + fw
        inside = ((pts[:, 0] > smin[0]) & (pts[:, 0] < smax[0]) & (y > smin[1]) & (y < smax[1]) & (z > smin[2]) & (z < smax[2])
                  & (np.hypot(up, fw) > 10.0))                                     # ignore the axle and elbows in the bearings
        return bool(inside.any())
    back = next(-a for a in np.arange(0.0, 180.0, 0.25) if hits_body(-math.radians(a)))
    fwd = next(a for a in np.arange(5.0, 360.0, 0.25) if hits_body(math.radians(a)))
    def floor_z(theta):                                    # lowest arm point above the floor (mm), robot level
        c, s_ = math.cos(theta), math.sin(theta)
        return float((axle_yz[0] + rel[:, 0] * c - rel[:, 1] * s_ - y_ground).min())
    floor_fwd = next(a for a in np.arange(0.0, 180.0, 0.1) if floor_z(math.radians(a)) <= 0.0)
    print(f"arm travel: back stop {back:.1f} deg (signs on the top plate), hands touch the floor in front at {floor_fwd:.1f} deg, "
          f"through the bottom (robot lifted) to {fwd:.1f} deg")

    # ---------------------------------------------------------------- chassis inertia (CAD mm, g)
    def props(items):
        M = sum(m for m, _, _ in items)
        com = sum(m * c for m, c, _ in items) / M
        return M, com, sum(shift(Ii, m, c - com) for m, c, Ii in items)

    def box_I(m, e):
        return np.diag([e[1] ** 2 + e[2] ** 2, e[0] ** 2 + e[2] ** 2, e[0] ** 2 + e[1] ** 2]) * m / 12

    items = []
    for p in parts:
        if p["group"] != "chassis":
            continue
        if "Battery" in p["path"] or "Component4" in p["path"] or "Ball Bearing" in p["path"]:
            items.append((p["mass_g"], p["mesh"].bounds.mean(0), box_I(p["mass_g"], p["mesh"].extents)))
        else:
            items.append((p["mass_g"], *mesh_inertia(p["mesh"], p["mass_g"])))
    lump_c = np.array([x_mid, (smin[1] + smax[1]) / 2, (smin[2] + smax[2]) / 2])
    items.append((extra, lump_c, box_I(extra, (120.0, 30.0, 100.0))))
    Mc, comc, Ic = props(items)
    wheels = {"l": (wl["mass_g"], cl), "r": (wr["mass_g"], cr)}
    total = Mc + Mw + sum(m for m, _ in wheels.values())
    com_all = (Mc * comc + Mw * comw + sum(m * c for m, c in wheels.values())) / total
    cb = F(com_all)
    slider_x = float(np.mean([s["pos"][0] for s in sliders]))
    on_sliders = cb[0] / slider_x
    print(f"total {total:.0f} g = {total / LB:.3f} lb (chassis {Mc:.0f}, arm {Mw:.0f}, wheels {2 * wl['mass_g']:.0f}); "
          f"robot COM body {(cb * 1000).round(1).tolist()} mm -> {on_sliders:.0%} of the weight on the sliders, "
          f"{1 - on_sliders:.0%} on the drive wheels")
    assert 0.05 < on_sliders < 0.8 and abs(cb[1]) < 0.01, "COM outside the wheel/slider base"

    # ---------------------------------------------------------------- visuals
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()
    front_trim_z = float(find(parts, "BaseChassis:1 / =>[0:1:1:23]")[0]["mesh"].bounds[1][2])   # side walls end here

    def shell_colours(m):
        """Per-face paint from the render: top black fabric, sides + back red fabric, front grey,
        gold trim on the front plate's corners/edges, bottom dark."""
        n, c = m.face_normals, m.triangles_center
        col = np.full(len(n), "red", dtype=object)
        col[n[:, 1] < -0.7] = "dark"
        col[n[:, 1] > 0.7] = "top"
        front = c[:, 2] > front_trim_z - 0.01
        col[front & (n[:, 2] > 0.7)] = "front"
        edge = np.abs(c[:, 0] - x_mid) > (smax[0] - smin[0]) / 2 - 8.0             # the plate's outer side edges
        col[front & (np.abs(n[:, 2]) <= 0.7) & (np.abs(n[:, 1]) <= 0.7) & edge] = "gold"
        col[(n[:, 1] > 0.7) & (c[:, 1] < smax[1] - 8.0)] = "dark"      # inner up-facing faces (notches in the top stay "top")
        col[front & (np.abs(n[:, 2]) <= 0.7) & ~edge & (c[:, 1] < smax[1] - 1.0) & (c[:, 1] > smin[1] + 1.0)] = "black"   # cut-out walls
        return col

    def decimate(m, n):
        try:
            v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32),
                                target_reduction=max(0.0, 1 - n / len(m.faces)))
            return trimesh.Trimesh(v, ff, process=False)
        except Exception:
            return m

    by_col = {"body": {}, "weapon": {}, "wl": {}, "wr": {}}

    def add(group, col, m):
        by_col[group].setdefault(col, []).append(m)

    for p in parts:
        m, path = p["mesh"], p["path"]
        if has(p, SHELL_KEYS):
            cols = shell_colours(m)
            for col in set(cols):
                sub = m.submesh([np.flatnonzero(cols == col)], append=True)
                add("body", col, sub)
            for q, qc in p["pieces"]:      # the nose: a zero-thickness black sliver lying on the face plate
                if np.allclose(qc, 0.08, atol=0.06) and q.area < 200 and q.bounds[0][2] > front_trim_z:
                    q = q.copy(); q.vertices[:, 2] += 0.25            # stand it 0.25 mm proud (no z-fighting)
                    add("body", "black", q)
        elif "face:1" in path:
            add("body", "black", m)                        # the face: full detail
        elif "Component4" in path:
            add("body", "slider", m)
        elif "Ball Bearing" in path:
            add("body", "metal", decimate(m.convex_hull, 200))
        elif p["group"] in ("wl", "wr"):
            add(p["group"], "wheel", m)
        elif p["group"] == "weapon":
            for q, col in p["pieces"]:
                q = q.copy(); q.merge_vertices()
                add("weapon", "gold" if np.allclose(col, 0, atol=0.05) else "metal", q)
        else:                                               # electronics, motors: hidden inside the box
            add("body", "copper" if "Battery" in path else "dark", decimate(m, 300) if len(m.faces) > 300 else m)

    axle_b = F(axle_pt)
    origins = {"body": np.zeros(3), "weapon": axle_b, "wl": None, "wr": None}
    wheel_pos = {"l": F(cl), "r": F(cr)}
    wheel_pos["l"][2] = wheel_pos["r"][2] = wheel_r * 1e-3
    origins["wl"], origins["wr"] = wheel_pos["l"], wheel_pos["r"]
    vis, nfaces = {}, {}
    for group, cols in by_col.items():
        vis[group], nfaces[group] = [], 0
        for col, ms in sorted(cols.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(F(m.vertices) - origins[group], m.faces, process=False)
            fname = f"mommy_{group}_{col}.stl"
            m.export(OUT_MESH / fname)
            vis[group].append({"mesh": fname, "rgba": PALETTE[col]})
            nfaces[group] += len(m.faces)
    print("visual faces:", nfaces)

    # ---------------------------------------------------------------- collision hulls (body frame)
    body_hulls, weapon_hulls = [], []

    def save_hull(pts_b, name, out, origin=np.zeros(3)):
        pts_b = np.asarray(pts_b, float)
        ConvexHull(pts_b)
        trimesh.Trimesh(pts_b - origin, process=False).convex_hull.export(OUT_MESH / f"{name}.stl")
        out.append(name)

    save_hull(F(shell_v), "col_box", body_hulls)            # the box (rounded front corners included)
    for k, v in pieces.items():
        if k != "axle":
            save_hull(F(v), f"col_arm_{k}", weapon_hulls, axle_b)
    tip_r = float(np.hypot(rel[:, 0], rel[:, 1]).max()) * 1e-3

    # ---------------------------------------------------------------- spec
    arm_b = F(pts)
    body_b = F(shell_v)
    top_z = float(body_b[:, 2].max())
    sign_b = F(np.vstack([pieces["sign_l"], pieces["sign_r"]]))
    spec = {
        "name": "Mommy Issues (CRC, 3 lb arm bot)",
        "class": "3lb",
        "mesh_dir": "../../meshes/mommy_issues",
        "visual_parts": vis["body"],
        "team_markers": [[x, y, round(top_z + 0.0008, 4)] for x, y, _ in TEAM_MARKERS],
        "team_marker_r": 0.012,
        "collision": {"body_hulls": body_hulls, "wedge_hulls": [], "body_boxes": []},
        "sliders": [{"name": s["name"], "pos": s["pos"], "radius": s["radius"]} for s in sliders],
        "slider_notes": "Two 1 in printed domes under the front ride on the floor (Component4 in the CAD). Contact = "
                        "a sphere at the dome; friction from the 'sliderMu' slider (PLA/UHMW on painted plywood, "
                        "estimate). Their bottoms are level with the wheel bottoms in the CAD "
                        f"({', '.join(str(s['bottom_mm']) for s in sliders)} mm).",
        "footprint": {"x": [round(float(body_b[:, 0].min()), 4), round(float(max(body_b[:, 0].max(), arm_b[:, 0].max())), 4)],
                      "half_width": round(float(max(np.abs(body_b[:, 1]).max(), np.abs(arm_b[:, 1]).max())), 4)},
        "mass_lb": round(TOTAL_LB, 4),
        "mass_notes": f"As designed (Aaron): BOM total {TOTAL_LB:.2f} lb, over the 3 lb class. The 1/4 in 6061 box "
                      f"is {shell_g:.0f} g by CAD volume (BOM: 2.63 lb of plate). Receiver {EST_G['receiver']:.0f} g, "
                      f"slider domes and bearings are estimates; {extra:.0f} g left of the BOM total (wiring, "
                      "screws) is a lump in the middle of the box.",
        "chassis_com_cad": F(comc).round(5).tolist(),
        "chassis_inertia_full": [float(x) for x in (Frame.inertia(Ic)[0, 0], Frame.inertia(Ic)[1, 1], Frame.inertia(Ic)[2, 2],
                                                     Frame.inertia(Ic)[0, 1], Frame.inertia(Ic)[0, 2], Frame.inertia(Ic)[1, 2])],
        "chassis_mass_nominal": round(Mc * 1e-3, 4),
        "chassis_inertia_box": [0.142, 0.165, 0.053],
        "extra_masses": [],
        "wheels": [{"name": k, "side": k[1], "driven": True, "pos": wheel_pos[k[1]].round(5).tolist(),
                    "radius": round(wheel_r * 1e-3, 5), "half_width": round(wheel_hw * 1e-3, 5),
                    "mass": round(BOM_G["wheel"] * 1e-3, 4), "visual_parts": vis[f"w{k[1]}"]} for k in ("wl", "wr")],
        "coupling": "Two-wheel drive (rear), one motor per wheel; the front rides on two sliders.",
        "drive": {"kv": 2300, "gear": DRIVE_GEAR, "R": 0.14, "eff": 0.85, "ilim": 30, "battV": 11.5, "tireMu": 0.9,
                  "notes": "Racerstar 2300 kv (2204 size; Rm ~0.10 ohm, estimate) per wheel; R adds the 3S pack, ESC and "
                           f"wiring. ASSUMED {DRIVE_GEAR:.0f}:1 gearbox: the CAD draws the wheel straight on the motor "
                           "bell, which would be ~70 m/s no-load. 80 A bidirectional car ESCs have no current limit: "
                           "ilim 30 A stands for the 3S 2200 mAh 25C pack (55 A) shared by three motors. Turnigy "
                           "nano-tech 3S at 11.5 V under load. BaneBots T40 tread, tireMu 0.9 is a guess."},
        "weapon": {"type": "arm", "axle": axle_b.round(5).tolist(), "axis": [0, 1, 0],
                   "mass": round(Mw * 1e-3, 4),
                   "inertia": [[float(Iw_b[r, c]) for c in range(3)] for r in range(3)],
                   "tip_r": round(tip_r, 4), "half_width": round(float(np.abs(arm_b[:, 1]).max()), 4),
                   "sign_y": [round(float(np.abs(sign_b[:, 1]).min()), 4), round(float(np.abs(sign_b[:, 1]).max()), 4)],
                   "range": [round(back, 1), round(fwd, 1)],
                   "control": "servo", "servo": SERVO,
                   "hulls": weapon_hulls, "visual_parts": vis["weapon"],
                   "com_lever": round(lever * 1e-3, 4),
                   "competition": round(fwd / (fwd - back), 3),     # weapon setting that holds the arms upright
                   "notes": "Arm weapon: 1/4 in steel axle through two flanged bearings, aluminium elbows + posts, signs "
                            "on top. Driven as a position servo (Aaron prefers servo control to the BOM's 2826 + ESC): "
                            "a standard-size HV servo about the size of the 2826, 30 kg cm stall, 0.10 s/60 deg "
                            "(estimates). Weapon 100% = all the way back (hands on the top plate); 0% = all the way "
                            "forward, round under the robot until the hands hit the chassis bottom (Aaron). Those are "
                            "the hard stops. With the robot level the floor blocks the arm at ~121 deg on the way "
                            "round, so going further levers the robot up. 'competition' is the "
                            "weapon % that holds the arms upright (scripted opponents use it). Arm mass from the BOM "
                            "bar stock + axle, spread over the CAD shapes."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1))
    json.dump({"mass_g": {p["path"]: round(p["mass_g"], 2) for p in parts if p.get("mass_g", 0) > 1},
               "arm_g": Mw, "chassis_g": Mc, "total_g": total, "not_in_cad_g": extra, "slider_load_share": on_sliders,
               "arm_range_deg": [back, fwd], "arm_floor_contact_deg": float(floor_fwd)},
              open(OUT_MESH / "mommy_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
