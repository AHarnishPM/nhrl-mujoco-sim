#!/usr/bin/env python3
"""Build Bink (Repeat Robotics "Peter Bar Kit", 3 lb 4WD vertical spinner) from the kit's SolidWorks STEP, in both
front configs: `bink` (titanium plow) and `bink_noplow` (the kit's plain TPU front armor).

    python tools/robot_import/build_bink.py "/path/to/000-PBK-Mk2.2.STEP"

Needs `pip install -r requirements-tools.txt`. Shares helpers with build_benny.py.
Output: models/meshes/bink/*.stl + bink_derived.json, models/robots/{bink,bink_noplow}/robot.json.

CAD frame (mm): x = lateral (+x = robot LEFT), y = up, z = forward. Body frame: +x forward, +y left, +z up, origin on
the floor under CAD z = 0 (1 mm ahead of mid-wheelbase), pitched 0.15 deg so that both axles' tires touch the floor.

What the CAD gives and what is assumed (see also the robot.json notes):
  * The STEP draws BOTH front armor sets on top of each other: 302 (plain, 2 blocks) and 312 (2 blocks that carry the
    310 plow). They're alternatives: `bink` = 312 + 310, `bink_noplow` = 302.
  * cascadio names the nodes NAUO<n>; the part numbers are read from the STEP's own assembly records.
  * Belts: motor pulley 17T, front hub 17T, REAR HUB 20T (tooth count of the hub cross-sections; the 171 and 207 mm
    belt lengths agree) -> the rear wheels turn at 17/20 of the front ones: their tires are bigger, so surface speeds match.
  * Weapon belt 195-3M runs smooth-side pulleys: motor can r 14.0, hub r 16.4. The belt length puts its cord 1.3 mm
    outside both -> ratio 17.7 / 15.3 = 1.157.
  * Not in the CAD: battery, ESCs, receiver, wiring (LUMPS). TPU prints share what is left of the 3.0 lb of `bink`
    (about 0.48 g/cc: normal infill); `bink_noplow` uses the same print density, so it is lighter.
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

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from build_benny import srgb, mesh_inertia, shift   # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT_MESH = ROOT / "models" / "meshes" / "bink"
OUT_SPEC = ROOT / "models" / "robots"
LB = 453.59237

# ------------------------------------------------------------------ geometry facts (CAD mm)
WEAPON_AXLE = np.array([28.5, 87.88])        # (y, z): shaft / bearings / disks agree
MOTOR_AXLE = np.array([9.75, 46.29])         # weapon motor
PULLEY_R = (14.0, 16.4)                      # belt lands: motor can, weapon hub
WPN_BELT_MM = 195.0
TEETH = {"motor": 17, "front": 17, "rear": 20}

# ------------------------------------------------------------------ masses
MASS_LB = 3.0                                # `bink`, weighed class limit (the team's robot is at weight)
WEAPON_G = 275.0                             # weapon assembly; its TPU hubs take what the metal parts leave
FIXED_G = {"RepeatMax": 66.0,                # Repeat Drive Max gearmotor, each (retailer listing)
           "evo2836": 75.0,                  # Repeat 2836 weapon motor: GUESS (not published where we looked)
           "Mini_Power_Switch": 4.0}
LUMPS = [("battery (Palm Power 5S 850)", 140.0, (0.0, 2.0, -40.0), (35.0, 28.0, 62.0)),      # g, centre, box (CAD mm)
         ("electronics", 30.0, (0.0, 1.0, 0.0), (20.0, 15.0, 30.0))]                         # ESCs, receiver, wiring
TPU, UHMW, CF, AL, TI, STEEL = "tpu", 0.95, 1.55, 2.80, 4.43, 7.85
DENS = [("001-", UHMW), ("002-", TPU), ("003-", TPU), ("004-", TPU), ("302-", TPU), ("312-", TPU), ("201-", "hub"),
        ("005-", CF), ("006-", CF), ("007-", CF), ("020-", CF), ("010-", AL), ("310-", TI),     # plow: 2 mm Gr5 Ti
        ("202-", STEEL), ("210-", TI), ("0312x0500", 6.3), ("8-32x0250x2250", 2.70), ("8-32x.625", STEEL),
        ("0318-18", STEEL), ("5-16-18", STEEL), ("6-32x0250x30mm", 2.70), ("Mini_nutstrip", 2.70), ("RR-40", AL),
        ("17T HTD", 2.70), ("LEGO", 1.15), ("111-", 1.24), ("113-", 1.24), ("Drive Bushings", 8.8), ("FR104", 7.0),
        ("171-3M", 1.2), ("207-3m", 1.2), ("195-3M", 1.2), ("6-32x", STEEL), ("6X0375", STEEL), ("M2x6", STEEL),
        ("M3x6", STEEL), ("M4 set", STEEL), ("No6 Washer", STEEL)]
PLOW, PLAIN = ("310-", "312-"), ("302-",)    # front parts of each config

# ------------------------------------------------------------------ paint: CAD colours, except uncoloured (white) parts
BLACK, CARBON, WHITE = (0.13, 0.13, 0.14), (0.20, 0.20, 0.22), (0.93, 0.93, 0.91)
PAINT = {"001-": BLACK, "005-": CARBON, "006-": CARBON, "007-": CARBON, "020-": CARBON, "202-": (0.55, 0.52, 0.49),
         "310-": (0.72, 0.70, 0.67), "LEGO": BLACK, "171-3M": BLACK, "207-3m": BLACK, "195-3M": BLACK,
         "111-": (0.45, 0.45, 0.47), "113-": (0.45, 0.45, 0.47)}
METAL = (0.66, 0.66, 0.68)
MARKERS_CAD = [(60.0, -20.0), (-60.0, -20.0)]     # (x, z) on the top plate
FACES = [("001-", 6000), ("004-", 6000), ("111-", 5000), ("113-", 5000), ("LEGO", 5000), ("17T HTD", 2500),
         ("171-3M", 4000), ("207-3m", 4000), ("195-3M", 6000), ("evo2836", 5000), ("RepeatMax", 3000), ("RR-40", 1500),
         ("0318-18", 1500), ("5-16-18", 1500), ("Mini_Power_Switch", 1500), ("FR104", 600), ("0312x0500", 800),
         ("8-32x", 900), ("6-32x0250x30mm", 400), ("6-32x", 700), ("6X0375", 500), ("M2x6", 150), ("M3x6", 300), ("M4 set", 100)]


def lookup(table, name, default=None):
    return next((v for k, v in table if name.startswith(k)), default)


# ------------------------------------------------------------------ load
def step_names(step):
    """NAUO<n> (assembly occurrence id) -> part name, from the STEP's product records."""
    text = pathlib.Path(step).read_text(errors="replace")
    ent = {m[1]: (m[2], m[3]) for m in re.finditer(
        r"#(\d+)\s*=\s*(PRODUCT|PRODUCT_DEFINITION|PRODUCT_DEFINITION_FORMATION\w*|NEXT_ASSEMBLY_USAGE_OCCURRENCE)"
        r"\s*\((.*?)\)\s*;", text, re.S)}

    def refs(a):
        return re.findall(r"#(\d+)", re.sub(r"'(?:[^']|'')*'", "", a))

    def strs(a):
        return re.findall(r"'((?:[^']|'')*)'", a)

    def product(pd):
        return strs(ent[refs(ent[refs(ent[pd][1])[0]][1])[0]][1])[0]
    return {strs(a)[0]: product(refs(a)[1]) for k, a in ent.values() if k.startswith("NEXT")}


def load_parts(step):
    """One entry per CAD part occurrence: name (part number), parents, mesh in CAD mm, sRGB colour."""
    import cascadio
    glb = pathlib.Path("/tmp/bink_import.glb")
    cascadio.step_to_glb(str(step), str(glb), 0.05, 0.25)
    names = step_names(step)
    sc = trimesh.load(glb, force="scene")
    g = sc.graph
    solids = {}
    for node in g.nodes_geometry:
        T, gname = g[node]
        path, cur = [], node
        while cur != g.base_frame:
            path.append(cur)
            cur = g.transforms.parents[cur]
        # "NAUO105_4ee6e1" = a body of NAUO105; "NAUO171_1" = NAUO171 inside the second copy of its subassembly
        path = [re.sub(r"_[0-9a-f]{6}$", "", p) for p in path[::-1]]
        ids = [re.match(r"NAUO\d+", p)[0] for p in path if p.startswith("NAUO")]
        nm = [names[i] for i in dict.fromkeys(ids)]
        m = sc.geometry[gname].copy()
        m.apply_transform(T)
        col = srgb(np.array(m.visual.material.baseColorFactor[:3], float) / 255.0)
        name = nm[0] if nm[0] == "Mini_Power_Switch" else nm[-1]
        solids.setdefault(" / ".join(dict.fromkeys(path)), (name, nm[:-1], []))[2].append(
            (trimesh.Trimesh(m.vertices * 1000.0, m.faces, process=False), col))
    parts = []
    for key, (name, parents, pieces) in solids.items():
        m = trimesh.util.concatenate([q for q, _ in pieces])
        m.merge_vertices()
        trimesh.repair.fix_winding(m)
        if m.volume < 0:
            m.invert()
        parts.append({"path": key, "name": name, "parents": parents, "rgb": max(pieces, key=lambda q: q[0].area)[1],
                      "mesh": trimesh.Trimesh(m.vertices, m.faces, process=False)})
    return parts


class Frame:
    """CAD mm -> body m: axis permutation, then a tiny pitch that levels the line under the two axles."""
    P = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)

    def __init__(self, front, rear):                   # ((y, z) of the axle, tire radius)
        (fy, fz), fr = front
        (ry, rz), rr = rear
        a = math.atan2(fy - ry, fz - rz) - math.asin((fr - rr) / math.hypot(fz - rz, fy - ry))
        c, s = math.cos(a), math.sin(a)
        self.pitch = a
        self.R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ self.P
        self.t = np.array([0, 0, -((self.R @ [0, fy, fz])[2] - fr)]) * 1e-3

    def __call__(self, v):
        return np.asarray(v, float) @ self.R.T * 1e-3 + self.t

    def inertia(self, i_cad):                          # g mm^2 -> kg m^2
        return self.R @ i_cad @ self.R.T * 1e-9


def box_inertia(m, e):
    return np.diag([e[1] ** 2 + e[2] ** 2, e[0] ** 2 + e[2] ** 2, e[0] ** 2 + e[1] ** 2]) * m / 12


def combine(items):
    """[(g, COM, I about COM)] -> the same for all of them together."""
    M = sum(i[0] for i in items)
    com = sum(i[0] * np.asarray(i[1]) for i in items) / M
    return M, com, sum(shift(i[2], i[0], np.asarray(i[1]) - com) for i in items)


def tooth_count(m, axis_yz, x):
    """Teeth of a pulley from the FFT of its outer radius vs angle in the cross-section at CAD x."""
    seg = trimesh.intersections.mesh_plane(m, [1, 0, 0], [x, 0, 0])
    p = np.vstack([seg[:, 0] + t * (seg[:, 1] - seg[:, 0]) for t in np.linspace(0, 1, 30)])
    r, a = np.hypot(p[:, 1] - axis_yz[0], p[:, 2] - axis_yz[1]), np.arctan2(p[:, 2] - axis_yz[1], p[:, 1] - axis_yz[0])
    b = ((a + np.pi) / (2 * np.pi) * 720).astype(int) % 720
    prof = np.zeros(720)
    np.maximum.at(prof, b, r)
    ok = prof > 0
    prof = np.interp(np.arange(720), np.flatnonzero(ok), prof[ok])
    return int(np.abs(np.fft.rfft(prof - prof.mean()))[8:60].argmax() + 8)


# ------------------------------------------------------------------ main
def main(step):
    np.random.seed(0)
    parts = load_parts(step)
    print(f"{len(parts)} CAD parts")

    def find(prefix, n=None):
        out = [p for p in parts if p["name"].startswith(prefix)]
        assert out and (n is None or len(out) == n), f"{prefix}: {len(out)} parts"
        return out

    # ---------------------------------------------------------------- groups
    for p in parts:
        left = p["mesh"].bounds.mean(0)[0] > 0
        p["group"] = "chassis"
        if any(q.startswith("200-") for q in p["parents"]):
            p["group"] = "weapon"
        elif any(q.startswith("110-") for q in p["parents"]):
            p["group"] = "fl" if left else "fr"
        elif any(q.startswith("115-") for q in p["parents"]):
            p["group"] = "rl" if left else "rr"
        elif p["name"].startswith(PLOW):
            p["group"] = "plow"
        elif p["name"].startswith(PLAIN):
            p["group"] = "plain"
    WHEELS = ("fl", "fr", "rl", "rr")
    n = {k: sum(p["group"] == k for p in parts) for k in ("weapon", "plow", "plain", *WHEELS)}
    assert n == {"weapon": 26, "plow": 3, "plain": 2, "fl": 4, "fr": 4, "rl": 4, "rr": 4} or \
        n == {"weapon": 26, "plow": 3, "plain": 2, "fl": 3, "fr": 3, "rl": 3, "rr": 3}, n

    # ---------------------------------------------------------------- wheels, frame
    wc, wr, whw = {}, {}, {}
    for k in WHEELS:
        tire = next(p for p in parts if p["group"] == k and p["name"].startswith("LEGO"))["mesh"]
        lo, hi = tire.bounds
        wc[k], wr[k], whw[k] = (lo + hi) / 2, float(hi[2] - lo[2]) / 2, float(hi[0] - lo[0]) / 2
    F = Frame((wc["fl"][1:], wr["fl"]), (wc["rl"][1:], wr["rl"]))
    for k in WHEELS:
        assert abs(F(wc[k])[2] * 1000 - wr[k]) < 0.02, k
    hubs = {"front": ("111-", 58.8, "fl"), "rear": ("113-", 60.3, "rl")}
    for k, (pre, x, w) in hubs.items():
        hub = next(p for p in parts if p["name"].startswith(pre) and p["group"] == w)["mesh"]
        t = tooth_count(hub, wc[w][1:], x)
        assert t == TEETH[k], f"{k} hub has {t} teeth"
    rear_ratio = TEETH["front"] / TEETH["rear"]
    print(f"pitch {math.degrees(F.pitch):.2f} deg; tires r {wr['fl']:.2f} / {wr['rl']:.2f} mm; rear belt ratio {rear_ratio:.3f} -> "
          f"rear surface speed {rear_ratio * wr['rl'] / wr['fl']:.3f} x front")

    # weapon belt: cord offset h outside both smooth lands from the belt length
    C = float(np.hypot(*(WEAPON_AXLE - MOTOR_AXLE)))
    r1, r2 = PULLEY_R
    h = ((WPN_BELT_MM - 2 * C - (r2 - r1) ** 2 / C) / math.pi - r1 - r2) / 2
    wpn_ratio = (r2 + h) / (r1 + h)
    assert 0.5 < h < 2.0, h
    disks = find("202-", 2)
    dv = np.vstack([p["mesh"].vertices for p in disks])
    tip_mm = float(np.hypot(dv[:, 1] - WEAPON_AXLE[0], dv[:, 2] - WEAPON_AXLE[1]).max())
    print(f"weapon tip r {tip_mm:.2f} mm, belt cord offset {h:.2f} mm, ratio {wpn_ratio:.3f}")

    # ---------------------------------------------------------------- masses (g)
    for p in parts:
        p["cc"] = abs(float(p["mesh"].volume)) / 1000
        fixed = next((g for k, g in FIXED_G.items() if p["name"].startswith(k)), None)
        if fixed is not None:
            p["g"] = fixed / sum(q["name"] == p["name"] and (k_same(p, q)) for q in parts)
        else:
            d = lookup(DENS, p["name"])
            assert d is not None, f"no density for {p['name']}"
            p["dens"] = d
            p["g"] = p["cc"] * d if not isinstance(d, str) else None
    hub = [p for p in parts if p.get("dens") == "hub"]
    hub_d = (WEAPON_G - sum(p["g"] for p in parts if p["group"] == "weapon" and p["g"])) / sum(p["cc"] for p in hub)
    for p in hub:
        p["g"] = p["cc"] * hub_d
    lumps = [(g, np.array(c, float), box_inertia(g, e)) for _, g, c, e in LUMPS]
    in_bink = [p for p in parts if p["group"] != "plain"]
    tpu = [p for p in in_bink if p["g"] is None]
    tpu_d = (MASS_LB * LB - sum(p["g"] for p in in_bink if p["g"]) - sum(x[0] for x in lumps)) / sum(p["cc"] for p in tpu)
    assert 0.35 < tpu_d < 1.2 and 0.35 < hub_d < 1.2, (tpu_d, hub_d)
    for p in parts:
        if p["g"] is None:
            p["g"] = p["cc"] * tpu_d
        p["item"] = (p["g"], *mesh_inertia(p["mesh"], p["g"]))
    print(f"TPU prints {tpu_d:.2f} g/cc, weapon hubs {hub_d:.2f} g/cc")

    Mw, comw, Iw = combine([p["item"] for p in parts if p["group"] == "weapon"])
    axle = np.array([0.0, *WEAPON_AXLE])
    Iw_b = F.inertia(shift(Iw, Mw, comw - axle))
    wheels = {k: combine([p["item"] for p in parts if p["group"] == k]) for k in WHEELS}
    print(f"weapon {Mw:.0f} g, I_axial {Iw_b[1, 1]:.3e} kg m^2, COM {np.hypot(*(comw - axle)[1:]):.2f} mm off the axle; "
          f"wheels {wheels['fl'][0]:.1f} / {wheels['rl'][0]:.1f} g")

    # ---------------------------------------------------------------- output helpers
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()

    def visual(p):
        m, nf = p["mesh"], lookup(FACES, p["name"], 8000)
        if len(m.faces) <= nf:
            return m
        v, f = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32), target_reduction=1 - nf / len(m.faces),
                           agg=5)          # the default leaves the threads and knurls at 3-10x the target
        return trimesh.Trimesh(v, f, process=False)

    def colour(p):
        c = lookup(PAINT.items(), p["name"])
        if c is None:
            c = WHITE if min(p["rgb"]) > 0.99 else METAL if np.ptp(p["rgb"]) < 0.35 and min(p["rgb"]) > 0.35 else p["rgb"]
        return tuple(round(float(x), 3) for x in c)

    faces = {}

    def export(ps, prefix, origin=np.zeros(3)):
        by = {}
        for p in ps:
            by.setdefault(colour(p), []).append(visual(p))
        out = []
        for col, ms in sorted(by.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(F(m.vertices) - origin, m.faces, process=False)
            name = f"{prefix}_{''.join('%02x' % round(c * 255) for c in col)}.stl"
            m.export(OUT_MESH / name)
            faces[prefix] = faces.get(prefix, 0) + len(m.faces)
            out.append({"mesh": name, "rgba": [*col, 1.0]})
        return out

    hulls = {"body": [], "plow": [], "plain": [], "weapon": []}

    def save(P, name, kind, origin=np.zeros(3)):
        trimesh.Trimesh(F(P) - origin, process=False).convex_hull.export(OUT_MESH / f"{name}.stl")
        hulls[kind].append(name)

    def pts(ps, n=30000):
        return np.vstack([np.vstack([p["mesh"].vertices, trimesh.sample.sample_surface(p["mesh"], n, seed=0)[0]]) for p in ps])

    def slabs(P, axis, n, name, kind, overlap=0.5):
        e = np.linspace(P[:, axis].min(), P[:, axis].max(), n + 1)
        for j in range(n):
            save(P[(P[:, axis] >= e[j] - overlap) & (P[:, axis] <= e[j + 1] + overlap)], f"{name}{j}", kind)

    # ---------------------------------------------------------------- visuals
    ax_b = F(axle)
    vis = {k: export([p for p in parts if p["group"] == g], f"bink_{k}")
           for k, g in (("body", "chassis"), ("plow", "plow"), ("plain", "plain"))}
    vis_w = export([p for p in parts if p["group"] == "weapon"], "bink_weapon", ax_b)
    wheels_json = []
    for k in WHEELS:
        pos = F(wc[k])
        w = {"name": k, "side": k[1], "driven": k[0] == "f", "pos": pos.round(5).tolist(), "radius": round(wr[k] * 1e-3, 5),
             "half_width": round(whw[k] * 1e-3, 5), "mass": round(wheels[k][0] * 1e-3, 4),
             "visual_parts": export([p for p in parts if p["group"] == k], f"bink_wheel_{k}", pos)}
        if k[0] == "r":
            w["belt_ratio"] = round(rear_ratio, 4)
        wheels_json.append(w)
    print("visual faces:", faces)

    # ---------------------------------------------------------------- collision hulls
    for i, p in enumerate(sorted(find("001-", 2), key=lambda p: -p["mesh"].bounds.mean(0)[0])):
        slabs(pts([p]), 2, 8, f"col_rail{'lr'[i]}", "body")
    for s, pre in (("l", "002-"), ("r", "003-")):                     # outer panel + the boss that reaches the frame
        P = pts(find(pre, 1))
        assert (P[:, 0].mean() > 0) == (s == "l")
        save(P[np.abs(P[:, 0]) >= 84.0], f"col_side_{s}", "body")
        save(P[np.abs(P[:, 0]) <= 87.0], f"col_side_boss_{s}", "body")
    save(pts(find("004-", 1)), "col_butt", "body")
    save(pts(find("005-", 1)), "col_top", "body")
    save(pts(find("006-", 1)), "col_bottom", "body")
    W = pts(find("007-", 1))                                          # weapon plate: a T over the weapon motor
    save(W[W[:, 2] <= 27.0], "col_wplate", "body")
    save(W[(W[:, 2] >= 26.0) & (np.abs(W[:, 0]) <= 24.0)], "col_wplate_tongue", "body")
    for s, sg in (("l", 1), ("r", -1)):
        q = W[(W[:, 2] >= 26.0) & (W[:, 0] * sg > 24.0)]
        if len(q) > 50:
            save(q, f"col_wplate_{s}", "body")
    save(pts(find("evo2836") + find("010-", 2), 8000), "col_wpn_motor", "body")
    save(pts(find("RepeatMax", 2), 8000), "col_drive_motors", "body")
    for i, s in enumerate("lr"):
        for cfg, pre in (("plow", "312-"), ("plain", "302-")):
            save(pts([p for p in find(pre, 2) if (p["mesh"].bounds.mean(0)[0] > 0) == (s == "l")]), f"col_farmor_{cfg}_{s}", cfg)
    slabs(pts(find("310-", 1), 120000), 0, 14, "col_plow", "plow")
    for p, s in zip(sorted(disks, key=lambda p: -p["mesh"].bounds.mean(0)[0]), "lr"):
        P = pts([p], 40000)
        a = np.arctan2(P[:, 2] - WEAPON_AXLE[1], P[:, 1] - WEAPON_AXLE[0]) + np.pi
        for j in range(12):                                           # 30 deg sectors keep the teeth's hooks
            d = (a - j * np.pi / 6 + 0.02) % (2 * np.pi)
            save(P[d <= np.pi / 6 + 0.04], f"col_disk_{s}{j:02d}", "weapon", ax_b)
    save(pts(hub, 8000), "col_wpn_hub", "weapon", ax_b)
    print("hulls:", {k: len(v) for k, v in hulls.items()})

    # ---------------------------------------------------------------- specs
    plate = find("005-", 1)[0]["mesh"]
    normal = F.R @ [0, 1, 0]
    markers = [[*F([x, plate.bounds[1][1] + 0.6, z]).round(4).tolist(), *normal.round(4).tolist()] for x, z in MARKERS_CAD]
    derived = {"tpu_g_cc": tpu_d, "weapon_hub_g_cc": hub_d, "weapon_ratio": wpn_ratio, "teeth": TEETH, "tip_r_mm": tip_mm,
               "part_g": {}, "configs": {}}
    for p in parts:
        derived["part_g"][p["name"]] = round(derived["part_g"].get(p["name"], 0) + p["g"], 2)

    for rid, title, front in (("bink", "Bink (Peter Bar Kit)", "plow"), ("bink_noplow", "Bink without plow", "plain")):
        ch = [p for p in parts if p["group"] in ("chassis", front)]
        Mc, comc, Ic = combine([p["item"] for p in ch] + lumps)
        total = Mc + Mw + sum(w[0] for w in wheels.values())
        com = (Mc * comc + Mw * axle + sum(w[0] * w[1] for w in wheels.values())) / total
        cb = F(com)
        fx, rx = F(wc["fl"])[0], F(wc["rl"])[0]
        share = (cb[0] - rx) / (fx - rx)
        assert rx < cb[0] < fx and abs(cb[1]) < 0.005, cb
        B = F(np.vstack([p["mesh"].vertices for p in ch]))
        low = float(F(np.vstack([p["mesh"].vertices for p in parts if p["group"] == front]))[:, 2].min() * 1000)
        x1 = max(float(B[:, 0].max()), ax_b[0] + tip_mm * 1e-3)       # without the plow the weapon is the front
        x0 = min(float(B[:, 0].min()), F(wc["rl"])[0] - wr["rl"] * 1e-3)
        print(f"{rid}: {total:.0f} g = {total / LB:.3f} lb, COM {(cb * 1000).round(1).tolist()} mm, {share:.0%} on the front "
              f"wheels, front parts {low:.2f} mm above the floor")
        I = F.inertia(Ic)
        derived["configs"][rid] = {"total_g": total, "chassis_g": Mc, "front_load": share, "front_clearance_mm": low}
        spec = {
            "name": title, "class": "3lb", "mesh_dir": "../../meshes/bink",
            "visual_parts": vis["body"] + vis[front],
            "team_markers": markers, "team_marker_r": 0.011,
            "collision": {"body_hulls": hulls["body"] + (hulls["plain"] if front == "plain" else []),
                          "wedge_hulls": hulls["plow"] if front == "plow" else [], "body_boxes": []},
            "footprint": {"x": [round(x0, 4), round(x1, 4)], "half_width": round(float(np.abs(B[:, 1]).max()), 4)},
            "mass_lb": round(total / LB, 3),
            "mass_notes": "Built from the kit STEP 000-PBK-Mk2.2 by tools/robot_import/build_bink.py. "
                          f"`bink` is set to {MASS_LB:.1f} lb: metal, carbon, UHMW and PLA parts by CAD volume x density, drive "
                          "motors 66 g each, weapon motor 75 g (guess), battery 140 g, ESCs/receiver/wiring 30 g (guess); the "
                          f"TPU prints take the rest ({tpu_d:.2f} g/cc). `bink_noplow` uses the same part weights with the "
                          "kit's plain front armor instead of the titanium plow and its mounts.",
            "chassis_com_cad": F(comc).round(5).tolist(),
            "chassis_inertia_full": [float(x) for x in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])],
            "chassis_mass_nominal": round(Mc * 1e-3, 4),
            "chassis_inertia_box": [0.2, 0.19, 0.055], "extra_masses": [],
            "wheels": wheels_json,
            "coupling": "4WD belts: 17T motor pulley -> 17T front hub and 20T rear hub (tooth counts from the CAD; belts 171-3M "
                        "and 207-3M agree)",
            "drive": {"kv": 2100, "gear": 27, "R": 0.22, "eff": 0.85, "ilim": 8, "battV": 19.5, "tireMu": 0.8,
                      "notes": "Repeat Drive Max 2100kv 27:1, 17T:17T belt to the front wheels, 17T:20T to the rear, AM32 dual "
                               "ESC (current limited)"},
            "weapon": {"type": "vertical", "axle": ax_b.round(5).tolist(), "axis": [0, -1, 0], "mass": round(Mw * 1e-3, 4),
                       "inertia": [[float(x) for x in r] for r in Iw_b], "tip_r": round(tip_mm * 1e-3, 4), "teeth": 2,
                       "half_width": round(float(np.abs(dv[:, 0]).max()) * 1e-3, 4), "hulls": hulls["weapon"],
                       "visual_parts": vis_w, "kv": 1800, "R": 0.045, "ilim": 45, "ratio": round(wpn_ratio, 3), "drag": 10,
                       "notes": "2x AR500 90 mm disks on TPU hubs, 275 g, Repeat 2836 1800kv, 45A BLHeli_S. Belt 195-3M on smooth "
                                f"lands (motor can r {r1}, hub r {r2} mm, cord {h:.1f} mm outside): ratio {wpn_ratio:.3f}. Drag 10% "
                                "is a guess."},
        }
        (OUT_SPEC / rid).mkdir(parents=True, exist_ok=True)
        (OUT_SPEC / rid / "robot.json").write_text(json.dumps(spec, indent=1, ensure_ascii=False))
    (OUT_MESH / "bink_derived.json").write_text(json.dumps(derived, indent=1))
    print("wrote", ", ".join(str(OUT_SPEC / r / "robot.json") for r in ("bink", "bink_noplow")))


def k_same(p, q):
    """Bodies of the same motor / switch occurrence (they share its fixed weight)."""
    return p["path"].split(" / ")[1] == q["path"].split(" / ")[1]


if __name__ == "__main__":
    main(sys.argv[1])
