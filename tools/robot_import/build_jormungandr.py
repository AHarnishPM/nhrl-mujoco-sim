#!/usr/bin/env python3
"""Build the Jörmungandr (CRC Sportsman 2025-26, 12 lb one-tooth vertical spinner, fork config) sim model
from the team's Fusion STEP export.

    python tools/robot_import/build_jormungandr.py "/path/to/Jormungandr assembly.step"

Needs `pip install -r requirements-tools.txt` plus `cascadio`. Shares helpers with build_benny.py (the
template for STEP imports). Output: models/meshes/jormungandr/*.stl + models/robots/jormungandr/robot.json.

CAD frame (mm): x = lateral (+x = robot RIGHT), y = forward, z = up. Body frame: +x forward, +y left, +z up,
origin on the floor mid-wheelbase:   X = y - y_mid,  Y = -(x - x_mid),  Z = z - z_ground
(plus a small pitch so the ground line through the rear cleat tips and the front tread is level).

The STEP holds three configs in one file; only the fork ("Wall Configuration") config is built here:
  * "Hammersaw Config" (Ti top + bottom plate, never fielded: overweight): dropped. It overlaps the
    Garolite top plate and the Ti bottom ring.
  * wedge config: not in the file.
Stray bodies in the export that are dropped (Aaron: "remove the mold", "extra upright behind", "two top
plates overlapping"): the grey casting-mold block round each rear wheel (r 52.5 mm, left in by accident), two
extra copies of the long upright (one inside the left-ear sub-assembly overlapping the left rear wheel, one
behind the robot inside the right-ear sub-assembly) and a second copy of the chassis bucket under the
rear-wedge sub-assembly.

Front wheel: the CAD front wheel is 38 mm in diameter, which gives only ~1 mm of weapon-to-floor clearance and
a belt speed 18% below the rear tire. The Spring 2026 report says the front wheels were made larger and puts the
weapon clearance at 0.234-0.27 in; both are met by a front tread radius of ~22.6 mm (45 mm dia; belt 21T/13T ->
front surface speed within 2% of the rear urethane). FRONT_R_MM sets it (the visual urethane is scaled to match);
set it to 19.0 to get the CAD wheel back.

Masses: BOM (Jormungandr Sportsman BOM, fork config) weights where they are consistent with the CAD volume,
volume x density otherwise; battery / ESCs / switch / receiver / wiring are not in the CAD and are lumps in the
free bay right of the weapon motor. Target = the Spring 2026 report's fork-config weigh-in, 11.86 lb.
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
OUT_MESH = ROOT / "models" / "meshes" / "jormungandr"
OUT_SPEC = ROOT / "models" / "robots" / "jormungandr"
LB = 453.59237
TOTAL_LB = 11.86                      # Sportsman Spring 2026 report 6.5: fork config weighed 11.86 lb (BOM sum 11.76)

# ------------------------------------------------------------------ geometry / report facts
X_MID = -73.5                         # robot centre line (CAD x): mid of the two rear wheels / the chassis
AXLE_YZ = np.array([178.3, 75.6])     # weapon bolt axis (CAD y, z): bolt, bearings and blade bore agree
FRONT_R_MM = 22.6                     # see docstring (CAD wheel: 19.0)
CAD_FRONT_R_MM = 19.0
GEAR = 14.0                           # Repeat Ultra Mk2 14:1, on the rear wheel shaft (direct drive)
REAR_T, FRONT_T = 21, 13              # XL belt pulleys (FFT of the CAD teeth; the report keeps the 13T front pulley)
WPN_KV, WPN_RPM_100 = 880.0, 14480.0  # BadAss 3520-880kv; Spring 2026 frequency test at 100% stick
BATT_V = 24.0
# Spring 2026 report 7.2.1 (frequency analysis): stick % -> weapon rpm
RPM_TABLE = [(0.4, 7500), (0.5, 8700), (0.6, 10200), (0.7, 12000), (0.75, 13200), (0.8, 13700), (1.0, 14480)]

DROP_KEYS = ("Hammersaw Config",)
WHEEL_KEYS = ("Back Wheel Assembly", "Front Wheel Assembly", "S-J-D-006", "S-J-D-010", "front wheel spacer", "S-J-D-007",
              "MOLD")
ELECTRONICS_CAD = {                   # battery bay: free box right of the weapon motor (CAD mm); sizes guessed
    "battery": dict(g=386.0, c=(-30.0, 100.0, 26.0), size=(42.0, 115.0, 38.0)),         # GNB 6S 2800 mAh (BOM)
    "esc_etc": dict(g=80.2 + 8.0 + 25.0 + 2.0 + 38.0, c=(-90.0, 62.0, 26.0), size=(120.0, 30.0, 20.0)),
}                                      # weapon ESC 80.2 + 2 drive ESC 4 + switch 25 + receiver 2 + wires 0.0836 lb

# BOM masses. TOTAL: all solids of that id share it by volume. UNIT: per solid. Everything else: volume x density.
TOTAL_G = {"S-J-C-001": 276.7, "S-J-C-002": 178.3, "S-J-C-003": 126.5, "S-J-C-004": 248.0, "S-J-C-005": 115.6,
           "S-J-C-006L": 106.9, "S-J-C-006R": 106.9, "S-J-C-007": 80.1, "S-J-C-008L": 17.5, "S-J-C-008R": 17.5,
           "S-J-C-009": 102.1, "S-J-C-012": 36.6, "S-J-C-013L": 100.9, "S-J-C-013R": 56.4, "S-J-C-014L": 13.5,
           "S-J-C-014R": 8.8, "S-J-C-032": 16.8, "S-J-W-001": 1221.4, "S-J-W-006": 21.4, "S-J-W-007": 2.7}
UNIT_G = {"S-J-C-015": 3.82, "S-J-C-017": 1.86, "S-J-C-018": 1.47, "S-J-C-019": 9.1, "S-J-C-020": 4.8, "S-J-C-021": 3.0,
          "S-J-C-022": 3.9, "S-J-C-023": 10.8, "S-J-C-024": 1.5, "S-J-C-025": 3.2, "S-J-C-026": 5.8, "S-J-C-027": 1.45,
          "S-J-C-028": 1.2, "S-J-C-029L": 5.61, "S-J-C-029R": 5.61, "S-J-C-031": 6.9, "S-J-D-006": 9.2, "S-J-D-008": 27.3,
          "S-J-D-009": 5.4, "S-J-D-010": 1.84, "S-J-D-012": 15.0, "S-J-W-004": 29.7, "S-J-W-008": 10.2}
DENS = {"S-J-D-002": 1.14, "S-J-D-003": 1.14, "S-J-D-005": 1.10, "ANTITIPS": 0.92, "front wheel spacer": 1.1,
        "Weapon Inner Spacer": 2.7}
WHEEL_G_PER_HUB = 31.0                # GoBilda hyper hub + set screws (BOM, per rear wheel)
DRIVE_UNIT_G = 92.4 + 105.0           # BadAss 2320-1090 + Repeat Ultra Mk2, per side (BOM)
WPN_MOTOR_G = 232.0                   # BadAss 3520-880 (BOM)
BOLT_G, NUT_G = 250.0, 34.2           # weapon bolt / nut (BOM; steel)
PULLEY_G = 217.2                      # 6061 pulley (BOM 7.66 oz = 80.5 cc x 2.70)

# paint: STEP colours (sRGB), a few overridden to match the team's photo (black uprights)
BLACK = (0.13, 0.13, 0.13)
GREEN = (0.27, 0.48, 0.40)            # the STEP's green (uprights, pulley, front walls)
COLOUR_OVERRIDE = {"S-J-C-001": BLACK, "S-J-C-002": BLACK, "Left Chassis Wall": BLACK,     # photo: black uprights / wall
                   "S-J-C-006": GREEN, "Left Guard": GREEN, "Right Guard": GREEN,          # photo: green wheel guards
                   "S-J-W-001": (0.42, 0.27, 0.16)}                                        # photo: rust-brown blade
FLIP_CLEATS = ("rl",)       # drawn front-to-back in the CAD (as Benny rr, Beater fl + rr): the hooked teeth must face rear
TEAM_MARKERS_CAD = [(-35.0, 25.0, 55.0), (-35.0, 105.0, 55.0)]      # on the top plate, right of the weapon motor


def colour_name(rgb):
    return "c%02x%02x%02x" % tuple(int(round(float(c) * 255 / 4) * 4) for c in rgb[:3])


# ------------------------------------------------------------------ load
def load_parts(src):
    import cascadio
    src = pathlib.Path(src)
    glb = src
    if src.suffix.lower() in (".step", ".stp"):
        glb = pathlib.Path("/tmp/jormungandr_import.glb")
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
        if "MOLD" in key:                                              # keep the mold's colour bodies apart
            key += "|%.2f" % col[0]
        solids.setdefault(key, []).append((trimesh.Trimesh(m.vertices * 1000.0, m.faces, process=False), col))
    parts = []
    for key, pieces in solids.items():
        m = trimesh.util.concatenate([q for q, _ in pieces])
        m.merge_vertices()
        trimesh.repair.fix_winding(m)
        if m.volume < 0:
            m.invert()
        rgb = max(pieces, key=lambda qc: qc[0].area)[1]
        parts.append({"path": key, "mesh": trimesh.Trimesh(m.vertices, m.faces, process=False), "rgb": rgb})
    return parts


def part_id(p):
    for x in reversed(p["path"].split(" / ")):
        m = re.search(r"S-J-[A-Z]-\d+[A-Z]*", x)
        if m:
            return m.group()
    return None


def drop_strays(parts):
    keep, dropped = [], []
    for p in parts:
        path, pid = p["path"], part_id(p)
        why = None
        if has(p, DROP_KEYS):
            why = "hammersaw config"
        elif "MOLD" in path and p["rgb"][0] > 0.5 and p["mesh"].extents.max() > 100:
            why = "wheel casting mold"
        elif pid == "S-J-C-001" and "Main Chassis" not in path:
            why = "extra long upright"
        elif pid == "S-J-C-004" and "Rear TPU Wedge" in path:
            why = "extra chassis bucket"
        (dropped if why else keep).append((p, why) if why else p)
    print("dropped:", ", ".join(f"{p['path'].split(' / ')[-1][:34]} ({w})" for p, w in dropped))
    return keep


def check_duplicates(parts):
    big = [p for p in parts if closed_volume(p["mesh"]) and closed_volume(p["mesh"]) > 5000]
    for i, a in enumerate(big):
        for b in big[i + 1:]:
            va, vb = closed_volume(a["mesh"]), closed_volume(b["mesh"])
            if abs(va - vb) < 0.02 * va and np.linalg.norm(a["mesh"].bounds.mean(0) - b["mesh"].bounds.mean(0)) < 2.0:
                raise AssertionError(f"duplicate bodies: {a['path']} / {b['path']}")


# ------------------------------------------------------------------ frame
class Frame:
    """CAD mm -> body m: pre-map (X = y - y_mid, Y = -(x - X_MID), Z = z), then pitch so the ground line is level."""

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
        return np.stack([p[..., 1] - self.y_mid, -(p[..., 0] - X_MID), p[..., 2]], -1) * 1e-3

    def __call__(self, v):
        return self.pre(v) @ self.R.T + self.t

    def inertia(self, I_cad_g_mm2):
        P = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float)      # CAD axes -> pre-map axes
        Q = self.R @ P
        return Q @ I_cad_g_mm2 @ Q.T * 1e-9


def radial(m, c_yz):
    return np.hypot(m.vertices[:, 1] - c_yz[0], m.vertices[:, 2] - c_yz[1])


# ------------------------------------------------------------------ main
def main(src):
    np.random.seed(0)
    parts = drop_strays(load_parts(src))
    check_duplicates(parts)
    print(f"{len(parts)} CAD bodies")

    # ---------------------------------------------------------------- groups
    def pid_is(p, *ids):
        return part_id(p) in ids

    for p in parts:
        pid = part_id(p)
        if pid == "S-J-W-001" or (pid == "S-J-W-002" and "Weapon Bolt" not in p["path"]) or pid in ("S-J-W-008", "S-J-W-004") \
                and "Nut" not in p["path"]:
            p["group"] = "weapon"
        elif has(p, WHEEL_KEYS):
            c = p["mesh"].bounds.mean(0)
            p["group"] = ("f" if c[1] > 80 else "r") + ("l" if c[0] < X_MID else "r")
        else:
            p["group"] = "chassis"
    wpn = [p for p in parts if p["group"] == "weapon"]
    blade = next(p for p in parts if pid_is(p, "S-J-W-001"))
    assert abs(volume_cc(blade["mesh"]) - 155.6) < 1.0, "weapon blade changed"
    bb = next(p for p in parts if "Weapon Bolt" in p["path"])["mesh"].bounds.mean(0)
    assert np.allclose(bb[1:], AXLE_YZ, atol=0.6), f"weapon axle moved: {bb}"
    WHEELS = ("fl", "fr", "rl", "rr")
    for k in WHEELS:
        assert any(p["group"] == k for p in parts), f"no parts for wheel {k}"

    # ---------------------------------------------------------------- wheels: centres, radii (CAD mm)
    wc, wr, ur = {}, {}, {}
    for k in WHEELS:
        front = k[0] == "f"
        if front:
            tyre = next(p for p in parts if p["group"] == k and pid_is(p, "S-J-D-005"))
            wc[k] = tyre["mesh"].bounds.mean(0)
            wr[k] = ur[k] = float(radial(tyre["mesh"], wc[k][1:]).max())
        else:
            ure = next(p for p in parts if p["group"] == k and "MOLD" in p["path"] and p["rgb"][0] < 0.1)
            cl = next(p for p in parts if p["group"] == k and pid_is(p, "S-J-D-006"))
            wc[k] = ure["mesh"].bounds.mean(0)
            ur[k] = float(radial(ure["mesh"], wc[k][1:]).max())
            wr[k] = float(radial(cl["mesh"], wc[k][1:]).max())          # cleat tips
    for p in parts:                                             # mirror front-to-back about the axle (CAD y = forward)
        if p["group"] in FLIP_CLEATS and pid_is(p, "S-J-D-006"):
            v = p["mesh"].vertices.copy(); v[:, 1] = 2 * wc[p["group"]][1] - v[:, 1]
            p["mesh"] = trimesh.Trimesh(v, p["mesh"].faces[:, ::-1].copy(), process=False)
    # front tread: scale the (old) CAD urethane to FRONT_R_MM about its axle
    sc_f = FRONT_R_MM / CAD_FRONT_R_MM
    for p in parts:
        if pid_is(p, "S-J-D-005"):
            c = wc["fl" if p["mesh"].bounds.mean(0)[0] < X_MID else "fr"]
            v = p["mesh"].vertices.copy()
            v[:, 1:] = c[1:] + (v[:, 1:] - c[1:]) * sc_f
            p["mesh"] = trimesh.Trimesh(v, p["mesh"].faces, process=False)
    for k in ("fl", "fr"):
        wr[k] = ur[k] = ur[k] * sc_f
    FR, RR = np.mean([wr["fl"], wr["fr"]]), np.mean([wr["rl"], wr["rr"]])
    print("wheel centres (CAD):", {k: v.round(1).tolist() for k, v in wc.items()})
    print(f"rear: cleat tips r {RR:.2f} mm, urethane {np.mean([ur['rl'], ur['rr']]):.2f}; front tread r {FR:.2f} mm "
          f"(CAD {CAD_FRONT_R_MM}); surface speed front/rear urethane = "
          f"{FR * REAR_T / FRONT_T / np.mean([ur['rl'], ur['rr']]):.3f}")
    F = Frame(np.mean([wc["fl"], wc["fr"]], 0) * [0, 1, 1], np.mean([wc["rl"], wc["rr"]], 0) * [0, 1, 1], FR, RR)
    print(f"pitch to level the ground line: {math.degrees(F.psi):.2f} deg")
    axle = np.array([blade["mesh"].bounds.mean(0)[0], *AXLE_YZ])
    axle_b = F(axle)
    # weapon clearance: weapon-axis to floor along the floor normal minus tip radius
    tip_r_mm = float(radial(blade["mesh"], AXLE_YZ).max())
    print(f"weapon tip r {tip_r_mm:.2f} mm; clearance to the floor at the lowest tip: "
          f"{(axle_b[2] * 1000 - tip_r_mm) :.1f} mm (report: 0.234-0.27 in = 5.9-6.9 mm)")

    # belt ratios from the CAD
    pulley = next(p for p in parts if pid_is(p, "S-J-W-002") and "Weapon Bolt" not in p["path"])
    pr = float(radial(pulley["mesh"], AXLE_YZ).max())
    can = next(p for p in parts if "3520-Fluxring" in p["path"])
    cr = float(np.ptp(can["mesh"].vertices[:, 1]) / 2)
    WPN_RATIO = pr / cr
    print(f"weapon belt: pulley land r {pr:.2f} mm / motor can r {cr:.2f} mm = {WPN_RATIO:.3f} (speccer: 1.4 PR)")

    # ---------------------------------------------------------------- masses (g)
    ids = {}
    for p in parts:
        ids.setdefault(part_id(p), []).append(p)
    for p in parts:
        pid, path = part_id(p), p["path"]
        v = volume_cc(p["mesh"])
        p["v"] = v
        if pid == "S-J-E-001":
            p["mass_g"] = None; p["bucket"] = "wmotor"
        elif ("Motor & Gearbox" in path or "R_Drivetrain" in path or "L_Drivetrain" in path) and p["group"] == "chassis" \
                and pid not in ("S-J-D-008", "S-J-D-012"):
            p["mass_g"] = None; p["bucket"] = "drive_" + ("l" if p["mesh"].bounds.mean(0)[0] < X_MID else "r")
        elif "Weapon Bolt" in path:
            p["mass_g"] = BOLT_G
        elif "Weapon Nut" in path:
            p["mass_g"] = NUT_G
        elif pid == "S-J-W-002":
            p["mass_g"] = PULLEY_G
        elif pid == "S-J-D-007":
            p["mass_g"] = None; p["bucket"] = "hub_" + p["group"]
        elif pid in TOTAL_G:
            p["mass_g"] = None; p["bucket"] = pid
        elif pid in UNIT_G:
            p["mass_g"] = UNIT_G[pid]
        elif "MOLD" in path:
            p["mass_g"] = v * (1.10 if p["rgb"][0] < 0.1 else 1.20)       # urethane tread / TPU hub
        elif any(k in path for k in DENS):
            p["mass_g"] = v * next(d for k, d in DENS.items() if k in path)
        elif pid in DENS:
            p["mass_g"] = v * DENS[pid]
        else:
            p["mass_g"] = v * 7.85
            p["guess"] = True
    totals = {"wmotor": WPN_MOTOR_G, "drive_l": DRIVE_UNIT_G, "drive_r": DRIVE_UNIT_G, "hub_rl": WHEEL_G_PER_HUB,
              "hub_rr": WHEEL_G_PER_HUB, "hub_fl": 0.0, "hub_fr": 0.0}
    totals.update({k: v for k, v in TOTAL_G.items()})
    buckets = {}
    for p in parts:
        if p["mass_g"] is None:
            buckets.setdefault(p["bucket"], []).append(p)
    for b, ps in buckets.items():
        tot = sum(p["v"] for p in ps)
        for p in ps:
            p["mass_g"] = totals[b] * p["v"] / max(tot, 1e-9)
    elec = sum(e["g"] for e in ELECTRONICS_CAD.values())
    cad_g = sum(p["mass_g"] for p in parts)
    target = TOTAL_LB * LB
    extra = target - cad_g - elec
    guess = sorted([p for p in parts if p.get("guess")], key=lambda p: -p["mass_g"])
    print(f"CAD bodies {cad_g:.0f} g + electronics {elec:.0f} g = {cad_g + elec:.0f} g vs target {target:.0f} g "
          f"({TOTAL_LB} lb): unaccounted {extra:+.0f} g; volume x steel guesses {sum(p['mass_g'] for p in guess):.0f} g "
          f"({len(guess)} bodies; biggest: " + ", ".join(f"{p['path'].split(' / ')[-1][:26]} {p['mass_g']:.0f}" for p in guess[:4]) + ")")
    assert -250 < extra < 400, "BOM / CAD mass bookkeeping is off"
    if extra < 0:                                  # CAD + BOM a little heavy: scale everything but the weapon to the weigh-in
        wpn_g = sum(p["mass_g"] for p in parts if pid_is(p, "S-J-W-001") or pid_is(p, "S-J-W-008")
                    or (pid_is(p, "S-J-W-002") and "Weapon Bolt" not in p["path"])) + 29.7
        k = (target - wpn_g) / (cad_g + elec - wpn_g)
        for p in parts:
            if not (p["group"] == "weapon"):
                p["mass_g"] *= k
        for e in ELECTRONICS_CAD.values():
            e["g"] *= k
        print(f"scaled the non-weapon masses by {k:.4f} to the {TOTAL_LB} lb weigh-in")
        extra = 0.0

    # ---------------------------------------------------------------- inertia (CAD mm, grams)
    def props(ps, extra_items=()):
        items = [(p["mass_g"], *mesh_inertia(p["mesh"], p["mass_g"])) for p in ps] + list(extra_items)
        M = sum(m for m, _, _ in items)
        com = sum(m * c for m, c, _ in items) / M
        I = sum(shift(Ii, m, c - com) for m, c, Ii in items)
        return M, com, I

    def box_I(m, a, b, c):
        return np.diag([b * b + c * c, a * a + c * c, a * a + b * b]) * m / 12

    lumps = []
    for e in ELECTRONICS_CAD.values():            # box sizes are (x, y, z) in CAD mm
        lumps.append((e["g"], np.array(e["c"], float), box_I(e["g"], *e["size"])))
    if extra > 0:                                  # screws / wiring the BOM and CAD miss: spread over the chassis bbox
        lumps.append((extra, np.array([-73.5, 60.0, 30.0]), box_I(extra, 140.0, 120.0, 40.0)))

    # weapon: blade + pulley + screws + the spinning half of the two bearings, about the bolt axis
    for p in wpn:
        if pid_is(p, "S-J-W-004"):
            p["mass_g"] *= 0.5
    Mw, comw, Iw = props(wpn)
    Iw_ax = shift(Iw, Mw, comw - [comw[0], *AXLE_YZ])
    for p in wpn:                                  # the other half of the bearings stays with the chassis
        if pid_is(p, "S-J-W-004"):
            p["mass_g"] *= 2
    chassis = [p for p in parts if p["group"] == "chassis"]
    # the non-spinning half of the bearings: add as a chassis body mass at the bearing
    brg_extra = [(p["mass_g"] / 2, p["mesh"].bounds.mean(0), mesh_inertia(p["mesh"], p["mass_g"] / 2)[1])
                 for p in wpn if pid_is(p, "S-J-W-004")]
    wheels = {k: props([p for p in parts if p["group"] == k]) for k in WHEELS}
    Mc, comc, Ic = props(chassis, lumps + brg_extra)
    total = Mc + Mw + sum(w[0] for w in wheels.values())
    print(f"total {total:.0f} g = {total / LB:.3f} lb; chassis {Mc:.0f} g, weapon {Mw:.0f} g, wheels "
          + ", ".join(f"{k} {w[0]:.0f}" for k, w in wheels.items()))
    Iw_b, Ic_b = F.inertia(Iw_ax), F.inertia(Ic)
    Iwa = Iw_b[1, 1]
    print(f"I_axial weapon {Iwa:.3e} kg m^2 (speccer 'Weapon + 1.4PR pulley': 138.4 oz in^2 = {138.4 * 1.82899783e-5:.3e}); "
          f"COM offset from the bolt axis {np.hypot(*(comw[1:] - AXLE_YZ)):.2f} mm (put on the axle in the sim)")

    com_all = (Mc * comc + Mw * comw + sum(w[0] * w[1] for w in wheels.values())) / total
    com_b, com_all_b = F(comc), F(com_all)
    fb, rb = F.front_b[0], F.rear_b[0]
    front_share = (com_all_b[0] - rb) / (fb - rb)
    print(f"robot COM (body, mm): {(com_all_b * 1000).round(1).tolist()}; front axle x {fb * 1000:.1f}, rear {rb * 1000:.1f} "
          f"-> {front_share:.0%} of the weight on the front wheels")
    assert rb < com_all_b[0] < fb and abs(com_all_b[1]) < 0.03, "COM outside the wheels: check the masses / battery position"

    # ---------------------------------------------------------------- visuals
    OUT_MESH.mkdir(parents=True, exist_ok=True)
    OUT_SPEC.mkdir(parents=True, exist_ok=True)
    for old in OUT_MESH.glob("*.stl"):
        old.unlink()
    exterior = ("Upright", "Wheel Guard", "Left Guard", "Right Guard", "Bucket", "Top Plate", "Bottom Ring", "Ear", "TPU",
                "Weapon Fang", "Testing New Bearing OD", "Weapon Pulley", "Front Wall", "Fork", "ANTITIP", "Cleat:",
                "Wheel Pulley", "Front Wheel", "MOLD", "Chassis Wall", "Weapon Bolt")
    internal = ("Weapon Motor", "Gearbox", "Drive Motor", "Rotor", "Endbell", "Mount", "BRG", "Fluxring")
    hidden = ("Stator-Plate", "Magnet")

    def decimate(m, n):
        try:
            v, ff = fs.simplify(m.vertices.astype(np.float32), m.faces.astype(np.int32),
                                target_reduction=max(0.0, 1 - n / len(m.faces)))
            return trimesh.Trimesh(v, ff, process=False)
        except Exception:
            return m

    def hull(m, n):
        h = m.convex_hull
        return decimate(h, n) if len(h.faces) > n else h

    def simplified(p):
        m = p["mesh"]; f = len(m.faces); diag = float(np.linalg.norm(m.extents))
        if diag < 4.0 or any(k in p["path"] for k in hidden):
            return None
        names = " / ".join(p["path"].split(" / ")[-2:])
        hw = any(k in names for k in ("Screw", "screw", "Nut", "Bolt", "Standoff", "Bearing", "BRG", "HZZ", "Collar",
                                      "Retaining", "retaining", "Spacer-", "C-Clip", "Washer", "Rear Axle Hub", "1313"))
        if has(p, internal) and not any(k in names for k in exterior):
            return hull(m, 300)
        exterior_part = any(k in names for k in exterior) and not hw
        n = min(f, 10000) if exterior_part else min(f, max(60, int(5 * diag)))
        if n >= f:
            return m
        out = m
        for _ in range(2):
            out = decimate(out, n)
            if len(out.faces) <= 2 * n:
                return out
        return hull(m, max(n, 120))

    palette = {}

    def col_of(p):
        c = next((v for k, v in COLOUR_OVERRIDE.items() if k in p["path"]), None)
        c = np.array(c if c is not None else p["rgb"][:3], float)
        name = colour_name(c)
        palette[name] = [round(float(x), 3) for x in (*(np.round(c * 63) / 63), 1.0)]
        return name

    def export(ps, prefix, origin_b):
        by_col = {}
        for p in ps:
            m = simplified(p)
            if m is not None and len(m.faces):
                by_col.setdefault(col_of(p), []).append(m)
        out, nf = [], 0
        for col, ms in sorted(by_col.items()):
            m = trimesh.util.concatenate(ms)
            m = trimesh.Trimesh(F(m.vertices) - origin_b, m.faces, process=False)
            fname = f"{prefix}_{col}.stl"
            m.export(OUT_MESH / fname)
            out.append({"mesh": fname, "rgba": palette[col]})
            nf += len(m.faces)
        return out, nf

    body_vis, nb = export(chassis, "jorm_body", np.zeros(3))
    wpn_vis, nw = export(wpn, "jorm_weapon", axle_b)
    print(f"visual faces: body {nb}, weapon {nw}")

    # ---------------------------------------------------------------- wheels (rear driven through the gearbox, front belted)
    wheels_json = []
    for k in ("fl", "fr", "rl", "rr"):
        front = k[0] == "f"
        cb = F(wc[k])
        cb[2] = (F.front_b if front else F.rear_b)[2]
        vis, _ = export([p for p in parts if p["group"] == k], f"jorm_wheel_{k}", cb)
        if front:
            tyre = next(p for p in parts if p["group"] == k and pid_is(p, "S-J-D-005"))
            hw = float(tyre["mesh"].extents[0]) / 2e3
        else:
            ure = next(p for p in parts if p["group"] == k and "MOLD" in p["path"] and p["rgb"][0] < 0.1)
            hw = float(ure["mesh"].extents[0]) / 2e3
        w = {"name": k, "side": "l" if k[1] == "l" else "r", "driven": not front, "pos": cb.round(5).tolist(),
             "radius": round((FR if front else RR) * 1e-3, 5), "half_width": round(hw, 4),
             "mass": round(wheels[k][0] * 1e-3, 4), "visual_parts": vis}
        if not front:
            w["tread"] = "cleat"
        else:
            w["belt_ratio"] = round(REAR_T / FRONT_T, 4)
        wheels_json.append(w)

    # ---------------------------------------------------------------- collision hulls (body frame)
    WEDGE_CLEAR = 0.0015
    hulls = {"body": [], "wedge": [], "weapon": []}

    def save_hull(pts_b, name, kind, origin=np.zeros(3)):
        pts_b = np.array(pts_b, float)
        if kind == "wedge":
            pts_b[:, 2] = np.maximum(pts_b[:, 2], WEDGE_CLEAR)       # a flush wedge would carry the nose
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

    def side(p):
        return "l" if p["mesh"].bounds.mean(0)[0] < X_MID else "r"

    by_id = lambda *i: [p for p in parts if part_id(p) in i]
    for p in by_id("S-J-C-004"):
        slabs(p, 1, 5, "col_bucket", "body")
    for p in by_id("S-J-C-001"):
        slabs(p, 1, 6, "col_longup", "body")
    for p in by_id("S-J-C-002"):
        slabs(p, 1, 5, "col_shortup", "body")
    for p in by_id("S-J-C-003"):
        slabs(p, 1, 3, "col_chwall", "body")
    for p in by_id("S-J-C-006L", "S-J-C-006R"):
        slabs(p, 1, 6, f"col_guard_{side(p)}", "body")
    for p in by_id("S-J-C-007"):
        slabs(p, 1, 3, "col_botring", "body")
    for p in by_id("S-J-C-005"):
        slabs(p, 1, 3, "col_topplate", "body")
    for p in by_id("S-J-C-008L", "S-J-C-008R"):
        save_hull(F(pts_of(p, 8000)), f"col_ear_{side(p)}", "body")
    for p in [q for q in parts if "ANTITIPS" in q["path"]]:
        save_hull(F(pts_of(p, 8000)), f"col_antitip_{side(p)}", "body")
    for p in by_id("S-J-C-014L", "S-J-C-014R"):
        save_hull(F(pts_of(p, 8000)), f"col_buffer_{side(p)}", "body")
    for p in by_id("S-J-C-009"):
        slabs(p, 0, 5, "col_rearwedge", "wedge")
    for p in by_id("S-J-C-013L", "S-J-C-013R"):
        slabs(p, 0, 3, f"col_frontwall_{side(p)}", "wedge")
    for j, p in enumerate(by_id("S-J-C-012")):
        save_hull(F(pts_of(p, 8000)), f"col_fork_{side(p)}", "wedge")
    # weapon: one-tooth blade in 20 deg sectors about the axle (keeps the gap between tooth and body)
    P = pts_of(blade, 60000)
    ang = np.arctan2(P[:, 2] - AXLE_YZ[1], P[:, 1] - AXLE_YZ[0])
    NS = 18
    for j in range(NS):
        a0 = -np.pi + j * 2 * np.pi / NS
        sel = (ang >= a0 - 0.02) & (ang <= a0 + 2 * np.pi / NS + 0.02)
        save_hull(F(P[sel]), f"col_blade{j:02d}", "weapon", axle_b)
    tip_r = tip_r_mm * 1e-3

    # ---------------------------------------------------------------- spec
    body_pts = F(np.vstack([p["mesh"].vertices for p in chassis]))
    front_x = max(float(body_pts[:, 0].max()), float(axle_b[0] + tip_r))
    tm = [[0.0, 0.0]] + [[s, round(r / WPN_RPM_100, 3)] for s, r in RPM_TABLE]
    no_load = WPN_KV * BATT_V / WPN_RATIO
    loss = 100.0 * (1 - WPN_RPM_100 / no_load)
    spec = {
        "name": "Jörmungandr (CRC Sportsman, fork config)",
        "class": "12lb",
        "mesh_dir": "../../meshes/jormungandr",
        "visual_parts": body_vis,
        "team_markers": [F(np.array(p)).round(4).tolist() for p in TEAM_MARKERS_CAD],
        "team_marker_r": 0.012,
        "collision": {"body_hulls": hulls["body"], "wedge_hulls": hulls["wedge"], "body_boxes": []},
        "footprint": {"x": [round(float(body_pts[:, 0].min()), 4), round(front_x, 4)],
                      "half_width": round(float(np.abs(body_pts[:, 1]).max()), 4)},
        "mass_lb": TOTAL_LB,
        "mass_notes": "Fork config weighed 11.86 lb at competition (Sportsman Spring 2026 report 6.5; the BOM sums to "
                      "11.76 lb). BOM weights where consistent with the CAD volume, volume x density otherwise; battery, "
                      "ESCs, switch, receiver and wiring are not in the CAD and sit in the free bay right of the weapon "
                      f"motor (positions guessed). {max(extra, 0):.0f} g of unaccounted hardware is spread over the chassis.",
        "chassis_com_cad": com_b.round(5).tolist(),
        "chassis_inertia_full": [float(Ic_b[0, 0]), float(Ic_b[1, 1]), float(Ic_b[2, 2]),
                                 float(Ic_b[0, 1]), float(Ic_b[0, 2]), float(Ic_b[1, 2])],
        "chassis_mass_nominal": round(Mc * 1e-3, 4),
        "chassis_inertia_box": [0.25, 0.36, 0.09],
        "extra_masses": [],
        "wheels": wheels_json,
        "coupling": f"One drive motor per side: Repeat Ultra Mk2 {GEAR:.0f}:1 directly on the rear wheel shaft (r "
                    f"{RR:.1f} mm cleat tips); the front wheel is belted from the rear wheel {REAR_T}T -> {FRONT_T}T "
                    f"(coupled at {REAR_T}/{FRONT_T} = {REAR_T / FRONT_T:.3f}x). The belt can slip off without losing drive.",
        "drive": {"kv": 1090, "gear": GEAR, "R": 0.076, "eff": 0.85, "ilim": 35, "battV": BATT_V, "tireMu": 1.0,
                  "notes": "Same drive as Apollo/Benny: BadAss 2320-1090kv + Repeat Ultra Mk2 14:1 per side, Repeat AM32 "
                           "35 A ESC; R adds battery + wiring. GNB 6S 2800 mAh 100C (22.2 V nominal) modelled at 24 V. "
                           "Rear urethane + Ti-style cleat (4/8 short cleats), front urethane. Speccer: 14.9 mph no-load "
                           "at 22.2 V; robot-info page: 15 mph. tireMu is a guess."},
        "weapon": {"type": "vertical", "axle": axle_b.round(5).tolist(), "axis": [0, -1, 0],
                   "mass": round(Mw * 1e-3, 4),
                   "inertia": [[float(Iw_b[r, c]) for c in range(3)] for r in range(3)],
                   "tip_r": round(tip_r, 4), "teeth": 1, "half_width": round(float(blade["mesh"].extents[0]) / 2e3, 4),
                   "hulls": hulls["weapon"], "visual_parts": wpn_vis,
                   "kv": 880, "R": 0.034, "ilim": 120, "ratio": round(WPN_RATIO, 4), "drag": round(loss, 1),
                   "throttle_map": tm, "competition": 0.75,
                   "notes": "One-tooth asymmetric 1221 g steel blade (155.6 cc, 6.5 in dia, tip r 82.4 mm) + 6061 pulley "
                            "+ pulley screws + bearing outer races on a 5/8 in dead bolt. BadAss 3520-880kv (0.014 ohm) "
                            "belted off its can with a 1/4 in flat belt (pulley land r 30.4 mm / can r 21.75 mm = 1.40, "
                            "the speccer's '1.4 PR'); V-Good 120 A ESC. Throttle map and drag from the Spring 2026 "
                            "frequency analysis: 7,500 rpm at 40% ... 14,480 rpm at 100% (13,200 at 75%, the most the ESC "
                            "tolerated: it overheated after 9 spin-ups in 3 min). The team ran the weapon in 15% steps."},
    }
    (OUT_SPEC / "robot.json").write_text(json.dumps(spec, indent=1, ensure_ascii=False))
    json.dump({"mass_g": {p["path"]: round(p["mass_g"], 2) for p in parts if p["mass_g"] > 3},
               "groups": {p["path"]: p["group"] for p in parts}, "unaccounted_g": extra,
               "chassis_g": Mc, "weapon_g": Mw, "total_g": total, "front_load_share": front_share,
               "front_r_mm": FR, "rear_cleat_r_mm": RR},
              open(OUT_MESH / "jormungandr_derived.json", "w"), indent=1)
    print("wrote", OUT_SPEC / "robot.json")


if __name__ == "__main__":
    main(sys.argv[1])
