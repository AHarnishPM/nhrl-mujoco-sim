#!/usr/bin/env python3
"""Build the Beater B. Barker (CRC Kinetic 2023-24, beater-bar vertical spinner with a counter-rotating
anti-gyro flywheel) sim model from its Fusion STEP export.

    python tools/robot_import/build_beater.py "/path/to/Beater B. Barker.step"     # or a .glb from cascadio

Needs `pip install -r requirements-tools.txt` plus `cascadio`. Shares helpers with build_benny.py (the
template for STEP imports). Output: models/meshes/beater/*.stl + models/robots/beater/robot.json.

CAD frame (mm): x = lateral (+x = port = robot left), y = rearward (forward is -y), z = up.
Body frame: +x forward, +y left, +z up, origin on the floor mid-wheelbase:
    X = -(y - y_mid), Y = x, Z = z - z_ground   (plus a tiny pitch so the cleat-tip ground line is level)

Config in the CAD: medium wedges (one Ti wedge on each side, no fork). A duplicate set of nut strips
("Wedge and Nut Strips") is dropped. Robot id: `beater`.

Masses come from the team's BOM (14.113 lb total, which the team says is right: minibot weight bonus).
Each BOM line is spread over the CAD bodies it names, by volume; hardware the BOM lumps together is
taken by volume x density; whatever is left of the BOM total (wiring, connectors, receiver, the BOM's
second battery line) is a lump in the electronics bay. The real SMC 4400 mAh battery is 140x45x45 mm,
bigger than the 1550 mAh pack drawn in the CAD, so its inertia uses the real size at the CAD position.

Weapon: blade + weapon pulley + its screws spin on the dead shaft. Flywheel: brass ring + 2 support
disks + pulley rod + flywheel pulley + set screws, a separate body spinning the other way. The report's
gyro cancellation (Fall 2023, Table 5: 42.8% with the weapon at 16,071 rpm and the flywheel at 19,885 rpm,
75% power) fixes I_fly / I_wpn = 0.428 * 16071 / 19885; the flywheel inertia is set from the CAD weapon
inertia with that ratio (the CAD's own flywheel inertia is printed for comparison).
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
from build_benny import srgb, has, closed_volume, volume_cc, mesh_inertia, shift   # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT_MESH = ROOT / "models" / "meshes" / "beater"
OUT_SPEC = ROOT / "models" / "robots" / "beater"
LB = 453.59237
TOTAL_LB = 14.113                     # BOM "Weight in competition" 14.11278 lb

# ------------------------------------------------------------------ geometry / report facts
AXLE_YZ = np.array([-78.0, 62.0])     # dead shaft (CAD y, z)
CANCEL = 0.428                        # Fall 2023 report, Table 5
CANCEL_W_RPM, CANCEL_F_RPM = 16071.0, 19885.0
WPN_RATIO = 22932.0 / 17856.0         # report: 910 kv x 25.2 V -> 17,856 rpm with the 1.8" pulley; CAD groove
                                      # dia 46.76 / 2820 can 36.4 = 1.2846
FLY_RATIO = 1120 * 25.2 * 0.75 / 19885.0   # report: 19,885 rpm at 75%; CAD groove 39.14 / 2814 can 36.7 = 1.0665
GEAR = 19.2                           # Long Robotics LR planetary (Longbox) 19.2:1
MOTOR_T, FRONT_T, REAR_T = 25, 22, 27   # drive belt teeth (Fall 2023 report, Table 9)

DROP_KEYS = ("Wedge and Nut Strips",)
WEAPON_KEYS = ("Weapon Blade", "Assembly - Weapon:1 / Weapon Pulley", "90380A312")
FLY_KEYS = ("Assembly - Weapon:1 / Flywheel:1", "Flywheel Support Disk", "Flywheel Pulley Rod",
            "Flywheel Pulley - Zander", "92785A522", "Flywheel Pulley Interior Spacer")
WHEEL_KEYS = {"fl": "Front Wheel - Isaac:1", "fr": "Front Wheel - Isaac:2",
              "rl": "Sportsman/Kinetic Cleats:1", "rr": "Sportsman/Kinetic Cleats:2"}

# BOM (grams, for all the CAD bodies that match every substring; split by volume). First match wins.
BOM = [
    (("Weapon Blade",), 802.8), (("Assembly - Weapon:1 / Weapon Pulley",), 60.0), (("90380A312",), 39.0),
    (("Assembly - Weapon:1 / Flywheel:1",), 411.8), (("Flywheel Support Disk",), 135.2),
    (("Flywheel Pulley Rod",), 86.6), (("Flywheel Pulley Interior Spacer",), 36.7),
    (("Flywheel Pulley - Zander",), 29.5), (("92785A522",), 19.7),
    (("Small ACB",), 60.9), (("Big ACB",), 73.9), (("Needle Roller Bearing",), 21.0),
    (("Longer Weapon Spacer",), 14.3), (("Shorter Weapon Spacer",), 2.9), (("90447A750",), 208.2),
    (("92048A190",), 16.7),
    (("BBBillet",), 303.5), (("Weapon Upright (port)",), 285.5), (("Weapon Upright (starboard)",), 273.1),
    (("Wheel Guard",), 205.9), (("Standoff (91075A943)",), 247.3), (("Medium Nut Strip",), 25.0),
    (("Electronics Cover",), 44.5),
    (("BA-2315-Motor",), 150.3), (("Drive Gearbox (Longbox)",), 399.4), (("Motor Pulley",), 78.0),
    (("8mm Shaft Collar",), 19.8), (("BA-2820-Motor",), 148.0), (("BA-2814-Motor",), 117.0),
    (("Drive ESC",), 15.0), (("Weapon ESC",), 74.1), (("Flywheel ESC",), 58.1), (("Battery:1",), 592.0),
    (("Front Wheel - Isaac", "=>[0:1:1:"), 50.8), (("Front Wheel - Isaac", "Urethane"), 24.2),
    (("Front Wheel - Isaac", "Cleat:"), 12.0),
    (("Sportsman/Kinetic Cleats", "=>[0:1:1:"), 113.3), (("Sportsman/Kinetic Cleats", "Urethane"), 32.5),
    (("Sportsman/Kinetic Cleats", "Cleat:"), 15.4),
    (("Acrylic Drive Bearing",), 156.0),          # the real robot runs R8 hex bearings (19.5 g each)
    (("Front Wheel Belt",), 3.7), (("Back Wheel Belt",), 3.1),
]
WEDGE_CLEAR = 0.0015                  # m: the CAD wedges sit exactly flush; in the sim a flush wedge carries the
                                      # nose (the real cleat tips sink into the plywood), so its hull skims 1.5 mm up
TI_PLATE_G = 410.5                    # BOM "Titanium plate (rings + big wedge)": rings by volume, the rest = wedges
DENS = {"Spacer": 1.2, "Protector": 1.2, "Adapter": 2.7, "Shaft": 7.85, "Belt": 1.2}   # else steel 7.9
BATTERY_MM = (140.0, 45.0, 45.0)      # SMC HCL-HVP 4400 mAh 6S (Spring 2024 report)

PALETTE = {"red": [0.77, 0.21, 0.15, 1], "darkred": [0.45, 0.13, 0.13, 1], "white": [0.94, 0.94, 0.92, 1],
           "metal": [0.66, 0.66, 0.67, 1], "dark": [0.27, 0.27, 0.28, 1], "black": [0.11, 0.11, 0.12, 1],
           "silver": [0.86, 0.87, 0.88, 1], "urethane": [0.85, 0.06, 0.06, 1], "copper": [0.80, 0.47, 0.37, 1],
           "smoke": [0.22, 0.22, 0.24, 1]}
COLOUR_OVERRIDE = {"Flywheel Support Disk": "metal", "Flywheel Pulley Rod": "metal", "Flywheel Pulley - Zander": "metal",
                   "Longer Weapon Spacer": "metal", "Shorter Weapon Spacer": "metal", "Electronics Cover": "smoke",
                   "Cleat:": "metal", "Standoff": "metal"}
FLIP_CLEATS = ("fl", "rr")      # cleat plates drawn front-to-back in the CAD (hooked teeth must face rear)
MIRROR_CHASSIS = ("Drive Motor Protector", "Standoff Screw 0.25-20")   # drawn on one side only
TEAM_MARKERS_CAD = [(55.0, 55.0), (-55.0, 55.0)]      # (x, y) on the sloped electronics cover; height and tilt from its mesh


def colour_name(rgb):
    keys = {"red": (0.77, 0.21, 0.15), "darkred": (0.60, 0.26, 0.26), "white": (0.96, 0.96, 0.95),
            "metal": (0.63, 0.63, 0.63), "dark": (0.26, 0.26, 0.26), "black": (0.12, 0.12, 0.12),
            "silver": (0.90, 0.92, 0.93), "urethane": (0.90, 0.0, 0.0), "copper": (0.84, 0.47, 0.37),
            "metal2": (0.76, 0.75, 0.72), "bronze": (0.46, 0.33, 0.11)}
    best = min(keys, key=lambda k: np.linalg.norm(np.array(keys[k]) - rgb))
    return {"metal2": "metal", "bronze": "copper"}.get(best, best)


# ------------------------------------------------------------------ load
def load_parts(src):
    import cascadio
    src = pathlib.Path(src)
    glb = src
    if src.suffix.lower() in (".step", ".stp"):
        glb = pathlib.Path("/tmp/beater_import.glb")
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
        col = np.array(m.visual.material.baseColorFactor[:3], float) / 255.0
        solids.setdefault(key, []).append((trimesh.Trimesh(m.vertices * 1000.0, m.faces, process=False), srgb(col)))
    parts = []
    for key, pieces in solids.items():
        m = trimesh.util.concatenate([q for q, _ in pieces])
        m.merge_vertices()
        trimesh.repair.fix_winding(m)
        if m.volume < 0:
            m.invert()
        rgb = max(pieces, key=lambda qc: qc[0].area)[1]
        col = next((c for k, c in COLOUR_OVERRIDE.items() if k in key), None) or colour_name(np.asarray(rgb)[:3])
        parts.append({"path": key, "mesh": trimesh.Trimesh(m.vertices, m.faces, process=False), "col": col})
    return parts


# ------------------------------------------------------------------ frame
class Frame:
    """CAD mm -> body m: pre-map (X=-(y-y_mid), Y=x, Z=z), then pitch so the cleat-tip ground line is level."""

    def __init__(self, front_c, rear_c, front_r, rear_r):
        self.y_mid = (front_c[1] + rear_c[1]) / 2
        f, r = self.pre(front_c), self.pre(rear_c)
        d = math.hypot(f[0] - r[0], f[2] - r[2])
        self.psi = math.atan2(f[2] - r[2], f[0] - r[0]) - math.asin((front_r - rear_r) * 1e-3 / d)
        c, s = math.cos(-self.psi), math.sin(-self.psi)
        self.R = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
        fr, rr = self.R @ f, self.R @ r
        z0 = min(fr[2] - front_r * 1e-3, rr[2] - rear_r * 1e-3)
        self.t = -np.array([(fr[0] + rr[0]) / 2, 0.0, z0])
        self.front_b, self.rear_b = fr + self.t, rr + self.t

    def pre(self, p):
        p = np.asarray(p, float)
        return np.stack([-(p[..., 1] - self.y_mid), p[..., 0], p[..., 2]], -1) * 1e-3

    def __call__(self, v):
        return self.pre(v) @ self.R.T + self.t

    def inertia(self, I_cad_g_mm2):
        P = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)     # CAD axes -> pre-map axes
        Q = self.R @ P
        return Q @ I_cad_g_mm2 @ Q.T * 1e-9


def mirror_missing(parts):
    """The CAD is missing hardware on one side: the left rear wheel's bearings / spacer / cleat screws, the
    starboard drive-motor cover and wheel-guard standoff screws. Mirror the other side's (x -> -x)."""
    def centre(p):
        return p["mesh"].bounds.mean(0)

    def twin(p, pool):
        c, v = centre(p), abs(p["mesh"].volume)
        return any(np.linalg.norm(centre(q) - c * [-1, 1, 1]) < 8 and abs(abs(q["mesh"].volume) - v) < 0.3 * v + 50
                   for q in pool)

    def leaf(p):
        return re.sub(r"=>\[[\d:]+\]", "hub", re.sub(r":\d+(_\d+)?$", "", p["path"].split(" / ")[-1]))

    added = []
    for src, dst in (("rr", "rl"), ("rl", "rr"), ("fr", "fl"), ("fl", "fr")):     # wheels: by part name
        have = {}
        for q in parts:
            if WHEEL_KEYS[dst] in q["path"]:
                have[leaf(q)] = have.get(leaf(q), 0) + 1
        for p in parts:
            if WHEEL_KEYS[src] in p["path"]:
                if have.get(leaf(p), 0) > 0:
                    have[leaf(p)] -= 1
                    continue
                m = p["mesh"].copy(); m.vertices[:, 0] *= -1; m.invert()
                added.append({"path": p["path"].replace(WHEEL_KEYS[src], WHEEL_KEYS[dst]) + " (mirrored)", "mesh": m, "col": p["col"]})
    for p in parts:                                                                 # chassis: by position
        if has(p, MIRROR_CHASSIS) and not twin(p, parts):
            m = p["mesh"].copy(); m.vertices[:, 0] *= -1; m.invert()
            added.append({"path": p["path"] + " (mirrored)", "mesh": m, "col": p["col"]})
    print(f"mirrored {len(added)} one-sided bodies: " + ", ".join(sorted({a['path'].split(' / ')[-1][:30] for a in added})))
    return parts + added


def radial(m, c_yz):
    return np.hypot(m.vertices[:, 1] - c_yz[0], m.vertices[:, 2] - c_yz[1])


# ------------------------------------------------------------------ main
def main(src):
    np.random.seed(0)
    parts = mirror_missing([p for p in load_parts(src) if not has(p, DROP_KEYS)])
    print(f"{len(parts)} CAD bodies")
    blade = [p for p in parts if "Weapon Blade" in p["path"]]
    assert len(blade) == 1 and abs(volume_cc(blade[0]["mesh"]) - 102.3) < 1.0, "weapon blade changed"
    bc = blade[0]["mesh"].center_mass
    assert abs(bc[1] - AXLE_YZ[0]) < 0.5 and abs(bc[2] - AXLE_YZ[1]) < 0.5, f"weapon axle moved: {bc}"

    # ---------------------------------------------------------------- groups
    for p in parts:
        if has(p, WEAPON_KEYS):
            p["group"] = "weapon"
        elif has(p, FLY_KEYS):
            p["group"] = "fly"
        else:
            p["group"] = next((k for k, key in WHEEL_KEYS.items() if key in p["path"]), "chassis")
    for k in WHEEL_KEYS:                                     # +x CAD = port = robot left
        xs = [p["mesh"].bounds.mean(0)[0] for p in parts if p["group"] == k]
        assert xs and (np.mean(xs) > 0) == (k[1] == "l"), f"wheel {k} on the wrong side"

    # wheel centres + contact radii (cleat tips) from the CAD
    wc, wr, ur = {}, {}, {}
    for k in WHEEL_KEYS:
        hub = next(p for p in parts if p["group"] == k and "=>[0:1:1:" in p["path"])
        c = hub["mesh"].bounds.mean(0)
        wc[k] = c
        cl = [p for p in parts if p["group"] == k and "Cleat:" in p["path"]]
        ure = [p for p in parts if p["group"] == k and "Urethane" in p["path"]]
        wr[k] = max(float(radial(p["mesh"], c[1:]).max()) for p in cl)
        ur[k] = max(float(radial(p["mesh"], c[1:]).max()) for p in ure)
    for p in parts:                                          # cleat plates drawn front-to-back: mirror about the axle
        if p["group"] in FLIP_CLEATS and "Cleat:" in p["path"]:
            v = p["mesh"].vertices.copy(); v[:, 1] = 2 * wc[p["group"]][1] - v[:, 1]
            p["mesh"] = trimesh.Trimesh(v, p["mesh"].faces[:, ::-1].copy(), process=False)
    FR, RR = np.mean([wr["fl"], wr["fr"]]), np.mean([wr["rl"], wr["rr"]])
    print("wheel centres (CAD):", {k: v.round(1).tolist() for k, v in wc.items()})
    print(f"cleat tips r front {FR:.2f} / rear {RR:.2f} mm; urethane r front {np.mean([ur['fl'], ur['fr']]):.2f} / "
          f"rear {np.mean([ur['rl'], ur['rr']]):.2f} mm; surface speed rear/front "
          f"{(RR / REAR_T) / (FR / FRONT_T):.4f}")
    F = Frame(np.mean([wc["fl"], wc["fr"]], 0) * [0, 1, 1], np.mean([wc["rl"], wc["rr"]], 0) * [0, 1, 1], FR, RR)
    print(f"pitch to level the ground line: {math.degrees(F.psi):.2f} deg")

    # ---------------------------------------------------------------- masses (g)
    rings = [p for p in parts if "Top Ring" in p["path"] or "Bottom Ring" in p["path"]]
    wedges = [p for p in parts if "Medium Wedge - " in p["path"]]
    for p in rings:
        p["mass_g"] = volume_cc(p["mesh"]) * 4.43
    for p in wedges:
        p["mass_g"] = (TI_PLATE_G - sum(q["mass_g"] for q in rings)) / len(wedges)
    for keys, grams in BOM:
        hit = [p for p in parts if "mass_g" not in p and all(k in p["path"] for k in keys)]
        assert hit, f"BOM line {keys} matched no CAD body"
        vs = [volume_cc(p["mesh"]) for p in hit]
        for p, v in zip(hit, vs):
            p["mass_g"] = grams * v / sum(vs)
            p["bom"] = True
    for p in parts:
        if "mass_g" not in p:
            p["mass_g"] = volume_cc(p["mesh"]) * next((v for k, v in DENS.items() if k in p["path"]), 7.9)
    target = TOTAL_LB * LB
    assigned = sum(p["mass_g"] for p in parts)
    extra = target - assigned
    unl = sorted([p for p in parts if not p.get("bom") and p not in rings + wedges], key=lambda p: -p["mass_g"])
    print(f"BOM-matched + Ti {sum(p['mass_g'] for p in parts if p.get('bom') or p in rings + wedges):.0f} g, "
          f"other CAD hardware {sum(p['mass_g'] for p in unl):.0f} g ({len(unl)} bodies; biggest: "
          + ", ".join(f"{p['path'].split(' / ')[-1][:28]} {p['mass_g']:.0f}" for p in unl[:4])
          + f"), not in CAD {extra:.0f} g -> lump in the electronics bay")
    assert 0 < extra < 600, "BOM / CAD mass bookkeeping is off"

    # ---------------------------------------------------------------- inertia (CAD mm, grams)
    def props(ps, extra_items=()):
        items = [(p["mass_g"], *mesh_inertia(p["mesh"], p["mass_g"])) for p in ps] + list(extra_items)
        M = sum(m for m, _, _ in items)
        com = sum(m * c for m, c, _ in items) / M
        I = sum(shift(Ii, m, c - com) for m, c, Ii in items)
        return M, com, I

    def box_I(m, a, b, c):
        return np.diag([b * b + c * c, a * a + c * c, a * a + b * b]) * m / 12

    batt = next(p for p in parts if "Battery:1" in p["path"])
    bcen = batt["mesh"].bounds.mean(0)
    batt_item = (batt["mass_g"], bcen, box_I(batt["mass_g"], *BATTERY_MM))
    lump_c = np.array([0.0, bcen[1] - 15.0, 55.0])               # wiring / receiver / connectors above the battery
    lump_item = (extra, lump_c, box_I(extra, 150.0, 70.0, 30.0))
    axle = np.array([bc[0], AXLE_YZ[0], AXLE_YZ[1]])

    wpn = [p for p in parts if p["group"] == "weapon"]
    fly = [p for p in parts if p["group"] == "fly"]
    Mw, comw, Iw = props(wpn)
    Mf, comf, If = props(fly)
    Iw_ax = shift(Iw, Mw, comw - [comw[0], *AXLE_YZ])
    If_ax = shift(If, Mf, comf - [comf[0], *AXLE_YZ])
    wheels = {k: props([p for p in parts if p["group"] == k]) for k in WHEEL_KEYS}
    chassis = [p for p in parts if p["group"] == "chassis" and p is not batt]
    Mc, comc, Ic = props(chassis, [batt_item, lump_item])
    total = Mc + Mw + Mf + sum(w[0] for w in wheels.values())
    print(f"total {total:.0f} g = {total / LB:.3f} lb; chassis {Mc:.0f} g, weapon {Mw:.0f} g, flywheel {Mf:.0f} g, wheels "
          + ", ".join(f"{k} {w[0]:.0f}" for k, w in wheels.items()))

    Iw_b, If_b, Ic_b = F.inertia(Iw_ax), F.inertia(If_ax), F.inertia(Ic)
    Iwa, Ifa_cad = Iw_b[1, 1], If_b[1, 1]
    ratio = CANCEL * CANCEL_W_RPM / CANCEL_F_RPM
    Ifa = ratio * Iwa
    print(f"I_axial weapon {Iwa:.3e} kg m^2 (report MATLAB: 94.035 oz in^2 = {94.035 * 1.82899783e-5:.3e}); "
          f"flywheel CAD {Ifa_cad:.3e} (report code comment 36.3 oz in^2 = {36.299 * 1.82899783e-5:.3e}) "
          f"-> set to {Ifa:.3e} for the report's {CANCEL:.1%} ({Ifa / Ifa_cad - 1:+.1%} vs CAD)")
    If_b = If_b * (Ifa / Ifa_cad)                             # keep the shape of the tensor, scale to the target

    com_all = (Mc * comc + Mw * comw + Mf * comf + sum(w[0] * w[1] for w in wheels.values())) / total
    com_b, com_all_b = F(comc), F(com_all)
    fb, rb = F.front_b[0], F.rear_b[0]
    front_share = (com_all_b[0] - rb) / (fb - rb)
    print(f"robot COM (body, mm): {(com_all_b * 1000).round(1).tolist()}; front axle x {fb * 1000:.1f}, rear {rb * 1000:.1f} "
          f"-> {front_share:.0%} of the weight on the front wheels")
    assert rb < com_all_b[0] < fb and abs(com_all_b[1]) < 0.03, "COM outside the wheels: check the masses"

    # ---------------------------------------------------------------- visuals
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()
    exterior = ("Weapon Upright", "Wheel Guard", "Medium Wedge - ", "Top Ring", "Bottom Ring", "BBBillet", "Electronics Cover",
                "Weapon Blade", "Flywheel", "Weapon Pulley", "Urethane", "Cleat:", "=>[0:1:1:")
    internal = ("Battery", "ESC", "BA-", "Gearbox", "Motor Pulley")

    def decimate(m, n):
        try:
            v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32),
                                target_reduction=max(0.0, 1 - n / len(m.faces)))
            return trimesh.Trimesh(v, ff, process=False)
        except Exception:
            return m

    def hull(m, n):
        h = m.convex_hull                                    # thread helices make dense hulls: thin them too
        return decimate(h, n) if len(h.faces) > n else h

    def simplified(p):
        m = p["mesh"]; f = len(m.faces); diag = float(np.linalg.norm(m.extents))
        if diag < 4.0:
            return None
        if has(p, internal) or "Stator" in p["path"] or "Magnet" in p["path"]:
            return hull(m, 300)                              # hidden inside the billet / uprights
        leaf = p["path"].split(" / ")[-1]                   # judge by the part itself, not its assembly
        exterior_part = any(k in leaf for k in exterior) and not any(k in leaf for k in ("Screw", "Nut"))
        n = min(f, 10000) if exterior_part else min(f, max(60, int(5 * diag)))
        if n >= f:
            return m
        out = m
        for _ in range(2):                                   # dense threads sometimes stall the first pass
            out = decimate(out, n)
            if len(out.faces) <= 2 * n:
                return out
        return hull(m, max(n, 120))                          # small hardware: its hull is plenty

    def export(ps, prefix, origin_b):
        by_col = {}
        for p in ps:
            m = simplified(p)
            if m is not None and len(m.faces):
                by_col.setdefault(p["col"], []).append(m)
        out, nf = [], 0
        for col, ms in sorted(by_col.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(F(m.vertices) - origin_b, m.faces, process=False)
            fname = f"{prefix}_{col}.stl"
            m.export(OUT_MESH / fname)
            out.append({"mesh": fname, "rgba": PALETTE[col]})
            nf += len(m.faces)
        return out, nf

    axle_b = F(axle)
    body_vis, nb = export([p for p in parts if p["group"] == "chassis"], "beater_body", np.zeros(3))
    wpn_vis, nw = export(wpn, "beater_weapon", axle_b)
    fly_vis, nf = export(fly, "beater_fly", axle_b)
    print(f"visual faces: body {nb}, weapon {nw}, flywheel {nf}")

    # ---------------------------------------------------------------- wheels (front driven: gearbox -> 25T -> 22T)
    wheels_json = []
    for k in ("fl", "fr", "rl", "rr"):
        front = k[0] == "f"
        cb = F(wc[k])
        cb[2] = (F.front_b if front else F.rear_b)[2]
        vis, _ = export([p for p in parts if p["group"] == k], f"beater_wheel_{k}", cb)
        ure = next(p for p in parts if p["group"] == k and "Urethane" in p["path"])
        w = {"name": k, "tread": "cleat", "side": "l" if k[1] == "l" else "r", "driven": front, "pos": cb.round(5).tolist(),
             "radius": round((FR if front else RR) * 1e-3, 5), "half_width": round(float(ure["mesh"].extents[0]) / 2e3, 4),
             "mass": round(wheels[k][0] * 1e-3, 4), "visual_parts": vis}
        if not front:
            w["belt_ratio"] = round(FRONT_T / REAR_T, 4)
        wheels_json.append(w)

    # ---------------------------------------------------------------- collision hulls (body frame)
    hulls = {"body": [], "wedge": [], "weapon": []}

    def save_hull(pts_b, name, kind, origin=np.zeros(3)):
        pts_b = np.array(pts_b, float)
        if kind == "wedge":
            pts_b[:, 2] = np.maximum(pts_b[:, 2], WEDGE_CLEAR)
        if len(pts_b) < 8:
            return
        try:
            ConvexHull(pts_b)
        except Exception:
            return
        trimesh.Trimesh(pts_b - origin, process=False).convex_hull.export(OUT_MESH / f"{name}.stl")
        hulls[kind].append(name)

    def pts_of(p, n=20000):
        return np.vstack([p["mesh"].vertices, p["mesh"].sample(n)])

    def slabs(p, axis, n, name, kind, overlap=1.0):
        P = pts_of(p)
        e = np.linspace(P[:, axis].min(), P[:, axis].max(), n + 1)
        for j in range(n):
            s = P[(P[:, axis] >= e[j] - overlap) & (P[:, axis] <= e[j + 1] + overlap)]
            save_hull(F(s), f"{name}{j}", kind)

    find = lambda key: [p for p in parts if key in p["path"]]
    slabs(find("BBBillet")[0], 1, 4, "col_billet", "body")
    for p in find("Weapon Upright"):
        slabs(p, 1, 5, f"col_upright_{'l' if 'port' in p['path'] else 'r'}", "body")
    for p in find("Wheel Guard"):
        slabs(p, 1, 6, f"col_guard_{'l' if p['mesh'].bounds.mean(0)[0] > 0 else 'r'}", "body")
    for p in rings:
        slabs(p, 1, 3, f"col_{'top' if 'Top' in p['path'] else 'bottom'}ring", "body")
    for p in find("Electronics Cover"):
        save_hull(F(pts_of(p, 6000)), f"col_cover{len([h for h in hulls['body'] if 'cover' in h])}", "body")
    for p in wedges:
        slabs(p, 0, 3, f"col_wedge_{'l' if p['mesh'].bounds.mean(0)[0] > 0 else 'r'}", "wedge")
    # weapon: the beater bar in 30 deg sectors about the axle (keeps the gaps between the two bars)
    P = pts_of(blade[0], 60000)
    ang = np.arctan2(P[:, 2] - AXLE_YZ[1], P[:, 1] - AXLE_YZ[0])
    rad = np.hypot(P[:, 2] - AXLE_YZ[1], P[:, 1] - AXLE_YZ[0])
    for j in range(12):
        a0 = -np.pi + j * np.pi / 6
        sel = (ang >= a0 - 0.02) & (ang <= a0 + np.pi / 6 + 0.02)
        save_hull(F(P[sel]), f"col_blade{j:02d}", "weapon", axle_b)
    tip_r = float(rad.max()) * 1e-3

    # ---------------------------------------------------------------- team markers: flat on the cover's sloped top
    def on_cover(x, y):
        """[x, y, z, normal] (body frame) of a disc lying on the electronics cover at CAD (x, y)."""
        X, Y, _ = F(np.array([x, y, 0.0]))
        best = None
        for p in find("Electronics Cover"):
            T = F(p["mesh"].vertices)[p["mesh"].faces]
            a, e1, e2 = T[:, 0], T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
            den = e1[:, 0] * e2[:, 1] - e2[:, 0] * e1[:, 1]
            ok = np.abs(den) > 1e-14
            den = np.where(ok, den, 1.0)
            u = ((X - a[:, 0]) * e2[:, 1] - e2[:, 0] * (Y - a[:, 1])) / den
            w = (e1[:, 0] * (Y - a[:, 1]) - (X - a[:, 0]) * e1[:, 1]) / den
            for i in np.nonzero(ok & (u >= 0) & (w >= 0) & (u + w <= 1))[0]:
                z = a[i, 2] + u[i] * e1[i, 2] + w[i] * e2[i, 2]
                if best is None or z > best[0]:
                    n = np.cross(e1[i], e2[i]); best = (z, n / np.linalg.norm(n) * np.sign(n[2]))
        assert best is not None, f"no cover under the team marker at CAD {x, y}"
        return [*(np.array([X, Y, best[0]]) + 0.001 * best[1]).round(4).tolist(), *best[1].round(4).tolist()]

    # ---------------------------------------------------------------- spec
    body_pts = F(np.vstack([p["mesh"].vertices for p in parts if p["group"] == "chassis"]))
    front_x = max(float(body_pts[:, 0].max()), float(axle_b[0] + tip_r))
    fly_I = [[float(If_b[r, c]) for c in range(3)] for r in range(3)]
    spec = {
        "name": "Beater B. Barker (CRC Kinetic, medium-wedge config)",
        "class": "12lb",
        "mesh_dir": "../../meshes/beater",
        "visual_parts": body_vis,
        "team_markers": [on_cover(*p) for p in TEAM_MARKERS_CAD],
        "team_marker_r": 0.012,
        "collision": {"body_hulls": hulls["body"], "wedge_hulls": hulls["wedge"], "body_boxes": []},
        "footprint": {"x": [round(float(body_pts[:, 0].min()), 4), round(front_x, 4)],
                      "half_width": round(float(np.abs(body_pts[:, 1]).max()), 4)},
        "mass_lb": TOTAL_LB,
        "mass_notes": "BOM total 14.113 lb (minibot weight bonus; the team says this is right). It counts both the "
                      "1550 mAh (242 g) and the 4400 mAh (592 g) battery lines; the Spring 2024 report gives a 13.2 lb "
                      f"limit. {extra:.0f} g of BOM mass has no CAD body and sits as a lump above the battery.",
        "chassis_com_cad": com_b.round(5).tolist(),
        "chassis_inertia_full": [float(Ic_b[0, 0]), float(Ic_b[1, 1]), float(Ic_b[2, 2]),
                                 float(Ic_b[0, 1]), float(Ic_b[0, 2]), float(Ic_b[1, 2])],
        "chassis_mass_nominal": round(Mc * 1e-3, 4),
        "chassis_inertia_box": [0.25, 0.36, 0.09],
        "extra_masses": [],
        "wheels": wheels_json,
        "coupling": f"One drive motor per side: Longbox {GEAR}:1 -> {MOTOR_T}T pulley, belted to the front wheel "
                    f"({FRONT_T}T) and the rear wheel ({REAR_T}T). Front modelled as driven at {GEAR * FRONT_T / MOTOR_T:.3f}:1, "
                    f"rear coupled at {FRONT_T}/{REAR_T}; cleat-tip surface speeds match within 1%.",
        "drive": {"kv": 1110, "gear": round(GEAR * FRONT_T / MOTOR_T, 4), "R": 0.122, "eff": 0.85, "ilim": 51,
                  "battV": 24.0, "tireMu": 1.0,
                  "notes": "BadAss 2315-1110kv (Rm 0.102 ohm, 30 A rated) + LR planetary 19.2:1 + 25T pulley per side; "
                           "Lumenier 51A BLHeli_32 ESCs; R adds battery + wiring. SMC 6S LiHV 4400 (22.8 V nominal) "
                           "modelled at 24 V. Contact on the Ti cleat tips (4-cleat drive at competition). tireMu is a "
                           "guess. Report (Fall 2023, Table 9): 10.8 mph top speed, 0.10 s to top speed."},
        "weapon": {"type": "vertical", "axle": axle_b.round(5).tolist(), "axis": [0, -1, 0],
                   "mass": round(Mw * 1e-3, 4),
                   "inertia": [[float(Iw_b[r, c]) for c in range(3)] for r in range(3)],
                   "tip_r": round(tip_r, 4), "teeth": 2, "half_width": round(float(blade[0]["mesh"].extents[0]) / 2e3, 4),
                   "hulls": hulls["weapon"], "visual_parts": wpn_vis,
                   "kv": 910, "R": 0.067, "ilim": 100, "ratio": round(WPN_RATIO, 4), "drag": 10.8, "competition": 1.0,
                   "notes": "S7 beater bar (802.8 g, BOM) + PA6-CF pulley + screws on a 12 mm dead shaft. BadAss "
                            "2820-910kv (Rm 0.047, 65 A) belted at 1.284 (competition 1.8 in pulley: report 17,856 rpm "
                            "no-load at 25.2 V); V-Good 100 A ESC. Drag fitted to the Spring 2024 3.5 min weapon + "
                            "flywheel battery test (87% of 4400 mAh, ~1.5 kW; ~0.93 kW for the weapon at full stick)."},
        "flywheel": {"axle": axle_b.round(5).tolist(), "axis": [0, 1, 0], "mass": round(Mf * 1e-3, 4),
                     "inertia": fly_I, "visual_parts": fly_vis,
                     "kv": 1120, "R": 0.066, "ilim": 60, "ratio": round(FLY_RATIO, 4), "drag": 11.4, "competition": 0.75,
                     "inertia_cad": round(float(Ifa_cad), 7),
                     "notes": "Counter-rotating brass flywheel (3 in OD x 0.125 in wall, 412 g) + 2 Al support disks + "
                              "pulley rod + pulley, inside the beater bar. BadAss 2814-1120kv (Rm 0.046) belted at 1.064, "
                              "V-Good 60 A ESC, own throttle (team: right dial; they ran 75%). Inertia set so the report's "
                              f"42.8% cancellation holds at its design point (weapon 16,071 rpm, flywheel 19,885 rpm): "
                              f"{Ifa:.3e} kg m^2 vs {Ifa_cad:.3e} from the CAD. Drag fitted to the Spring 2024 test "
                              "(flywheel alone at 75%: 67% of 1550 mAh in 2.5 min, ~0.56 kW)."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1))
    json.dump({"mass_g": {p["path"]: round(p["mass_g"], 2) for p in parts if p["mass_g"] > 3},
               "groups": {p["path"]: p["group"] for p in parts}, "not_in_cad_g": extra,
               "chassis_g": Mc, "weapon_g": Mw, "flywheel_g": Mf, "total_g": total,
               "front_load_share": front_share}, open(OUT_MESH / "beater_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
