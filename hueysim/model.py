"""Builds the MuJoCo model (MJCF): an NHRL cage plus two robots from the robot registry.

Robots live in models/robots/<id>/robot.json (geometry, wheels, drive, weapon, mass).
Each of the two slots ("h" = our robot, "o" = opponent) can be any robot; its physical
numbers come from that slot's sliders, which default to the robot's spec.

Frames
------
World: origin at arena centre, +x east, +y north, +z up (metres).
Robot bodies: +x forward (weapon end), +y left, +z up; body origin on the floor.

Motors (drive and weapon) use the brushless/DC torque-speed line at the output shaft:

    torque = eff*G*Kt*(u*V - G*Kt*omega)/R,   clipped at eff*G*Kt*I_limit (ESC current limit)

On each side the driven wheel carries the motor; the other wheel(s) on that side are
locked to it by an equality constraint (belt/chain, optional wheel["belt_ratio"]), so mismatched
tire sizes scrub.
"""

from __future__ import annotations

import json

import numpy as np
import math
import os
import pathlib

LB = 0.45359237
FT = 0.3048
ROOT = pathlib.Path(__file__).resolve().parent.parent
ROBOT_DIR = ROOT / "models" / "robots"
TEX_DIR = ROOT / "models" / "textures"

# NHRL cages (wiki: 3 lb cages are 8'x8'; 30 lb cages, also used here for 12 lb, are 16'x16').
# corner_legs: wall-side length of the painted start triangles (m), ours = pink (top-left in the 2D view), theirs = teal,
# measured from the floor textures (3 lb: the teal corner really is smaller). Fixed spawns go inside them.
ARENAS = {
    "3lb": {"name": "NHRL 3 lb cage (8' x 8')", "half": 4 * FT, "wall_h": 0.6, "texture": "nhrl_floor_3lb.png",
            "corner_legs": {"h": 1.95 * FT, "o": 1.5 * FT}},
    "12lb": {"name": "NHRL 30 lb cage (16' x 16'), used for 12 lb", "half": 8 * FT, "wall_h": 1.2, "texture": "nhrl_floor_12lb.png",
             "corner_legs": {"h": 3.9 * FT, "o": 3.9 * FT}},
}

# per-slot physical parameters: slider key suffix -> (path in robot.json, default when missing)
SLOT_KEYS = {
    "Mass": ("mass_lb", 3.0), "BattV": ("drive.battV", 19.5), "DriveKv": ("drive.kv", 2100), "DriveGear": ("drive.gear", 27),
    "DriveR": ("drive.R", 0.22), "DriveEff": ("drive.eff", 0.85), "DriveIlim": ("drive.ilim", 8), "TireMu": ("drive.tireMu", 0.8),
    "WpnKv": ("weapon.kv", 1800), "WpnR": ("weapon.R", 0.045), "WpnIlim": ("weapon.ilim", 45), "WpnRatio": ("weapon.ratio", 1.0),
    "WpnDrag": ("weapon.drag", 10),
    "FlyKv": ("flywheel.kv", 1100), "FlyR": ("flywheel.R", 0.07), "FlyIlim": ("flywheel.ilim", 60),
    "FlyRatio": ("flywheel.ratio", 1.0), "FlyDrag": ("flywheel.drag", 10),
}


# ----------------------------------------------------------------------------- registry
def load_robots() -> dict:
    robots = {}
    for f in sorted(ROBOT_DIR.glob("*/robot.json")):
        spec = json.loads(f.read_text())
        spec["_dir"] = f.parent
        spec["_mesh_dir"] = (f.parent / spec["mesh_dir"]).resolve() if spec.get("mesh_dir") else f.parent
        spec.setdefault("id", f.parent.name)
        robots[spec["id"]] = spec
    return robots


ROBOTS = load_robots()


def spec_value(spec, path, default):
    cur = spec
    for part in path.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur


def slot_defaults(robot_id: str, slot: str) -> dict:
    spec = ROBOTS[robot_id]
    out = {f"{slot}{k}": spec_value(spec, path, d) for k, (path, d) in SLOT_KEYS.items()}
    if is_arm(spec):                  # the weapon slider is the servo position: start with the arms upright
        out.update(competition_throttles(robot_id, slot))
    return out


def competition_throttles(robot_id: str, slot: str) -> dict:
    """The weapon (and flywheel) power the team runs this robot at in matches, if known, as slot params."""
    spec, out = ROBOTS[robot_id], {}
    if has_weapon(spec) and "competition" in spec["weapon"]:
        out[f"{slot}Wpn"] = spec["weapon"]["competition"]
    if has_flywheel(spec) and "competition" in spec["flywheel"]:
        out[f"{slot}Fly"] = spec["flywheel"]["competition"]
    return out


def slot_phys(P: dict, slot: str) -> dict:
    return {k: P[f"{slot}{k}"] for k in SLOT_KEYS}


def has_weapon(spec) -> bool:
    return spec.get("weapon", {}).get("type", "none") != "none"


def is_arm(spec) -> bool:
    """A position-controlled weapon: a swinging arm (Mommy Issues) or a 4-bar lifter (Nardo). A motor turns a hinge
    between hard stops, and the weapon slider is the target position (not a spin speed)."""
    return spec.get("weapon", {}).get("type") in ("arm", "fourbar")


def is_walker(spec) -> bool:
    """A cam-driven walker (Nardo): treads on eccentric cams instead of wheels (robot.json "walker")."""
    return bool(spec.get("walker"))


def linkage(spec) -> list:
    """Extra bodies of a multi-body weapon (Nardo's coupler and rocker)."""
    return spec.get("weapon", {}).get("linkage", []) if has_weapon(spec) else []


def servo_prms(spec):
    """Arm servo as a DC gearmotor at the output: torque = T_stall * u - (T_stall / w_noload) * w, |torque| <= T_stall,
    u in -1..1 from the servo's position loop. Returns (gain, slope, limit, damping) like weapon_prms."""
    S = spec["weapon"]["servo"]
    T, w0 = S["stall_torque"], math.radians(60.0) / S["speed_s_per_60"]
    return T, T / w0, T, S.get("damping", 0.0)


def arm_target(spec, w):
    """Servo target angle (rad) for weapon setting w: 0 = forward stop (round under the robot), 1 = back stop."""
    W = spec["weapon"]
    w = min(1.0, max(0.0, w))
    if W.get("slider_deg"):                      # explicit: joint angle at slider 0 and at slider 1
        a, b = W["slider_deg"]
        return math.radians(a + w * (b - a))
    lo, hi = W["range"]
    return math.radians(hi + w * (lo - hi))


def has_flywheel(spec) -> bool:
    """A counter-rotating anti-gyro flywheel (Beater B. Barker): its own motor, ESC and throttle."""
    return bool(spec.get("flywheel"))


def footprint(spec):
    """(camera offset from body origin, half-length, half-width) of the top-down footprint."""
    fx = spec["footprint"]["x"]
    return (fx[0] + fx[1]) / 2, (fx[1] - fx[0]) / 2, spec["footprint"]["half_width"]


_OUTLINES: dict = {}


def outline(spec):
    """Top-down outline polygons (body frame, metres) of the collision geometry, for the 2D canvas."""
    if spec["id"] in _OUTLINES:
        return _OUTLINES[spec["id"]]
    import trimesh
    from scipy.spatial import ConvexHull
    out = {"body": [], "wedge": []}
    c = spec["collision"]
    for kind, names in (("body", c["body_hulls"]), ("wedge", c["wedge_hulls"])):
        for h in names:
            try:
                v = trimesh.load(spec["_mesh_dir"] / f"{h}.stl").vertices[:, :2]
                hull = ConvexHull(v)
                pts = v[hull.vertices]
                if len(pts) > 24:
                    pts = pts[np.linspace(0, len(pts) - 1, 24).astype(int)]
                out[kind].append(np.round(pts, 4).tolist())
            except Exception:
                pass
    for b in c.get("body_boxes", []):
        (sx, sy, _), (px, py, _) = b["size"], b["pos"]
        out["body"].append([[px - sx, py - sy], [px + sx, py - sy], [px + sx, py + sy], [px - sx, py + sy]])
    _OUTLINES[spec["id"]] = out
    return out


# ----------------------------------------------------------------------------- motors
def kt(kv: float) -> float:
    return 60.0 / (2 * math.pi * kv)


def motor_affine(V, kv, R, G, eff, i_lim):
    k = kt(kv)
    return eff * G * k * V / R, eff * G * G * k * k / R, eff * G * k * i_lim


def drive_prms(ph):
    return motor_affine(ph["BattV"], ph["DriveKv"], ph["DriveR"], ph["DriveGear"], ph["DriveEff"], ph["DriveIlim"])


def _spinner_prms(ph, pre):
    gain, slope, lim = motor_affine(ph["BattV"], ph[pre + "Kv"], ph[pre + "R"], ph[pre + "Ratio"], 1.0, ph[pre + "Ilim"])
    loss = ph[pre + "Drag"] / 100.0
    return gain, slope, lim, slope * loss / max(1e-6, 1 - loss)


def weapon_prms(ph, spec):
    if not has_weapon(spec):
        return 0.0, 0.0, 0.0, 1e-6
    if is_arm(spec):
        return servo_prms(spec)
    return _spinner_prms(ph, "Wpn")


def flywheel_prms(ph, spec):
    if not has_flywheel(spec):
        return 0.0, 0.0, 0.0, 1e-6
    return _spinner_prms(ph, "Fly")


def weapon_u(spec, throttle, part="weapon"):
    """Stick throttle -> motor drive fraction. Robots whose weapon speed was measured against stick
    position carry a weapon.throttle_map ([[stick, fraction of full speed], ...]); others are linear.
    part="flywheel" reads flywheel.throttle_map the same way."""
    tm = spec.get(part, {}).get("throttle_map")
    if not tm:
        return throttle
    xs, ys = zip(*tm)
    t = min(max(throttle, xs[0]), xs[-1])
    for i in range(1, len(xs)):
        if t <= xs[i]:
            f = (t - xs[i - 1]) / max(1e-9, xs[i] - xs[i - 1])
            return ys[i - 1] + f * (ys[i] - ys[i - 1])
    return ys[-1]


def weapon_steady_omega(ph, spec, throttle):
    """Steady weapon speed: motor torque min(gain*u - slope*w, ESC limit) balances drag*w. Arms don't spin up: 0."""
    if not has_weapon(spec) or is_arm(spec):
        return 0.0
    gain, slope, lim, drag = weapon_prms(ph, spec)
    return min(gain * weapon_u(spec, throttle) / (slope + drag), lim / max(drag, 1e-12))


def flywheel_steady_omega(ph, spec, throttle):
    if not has_flywheel(spec):
        return 0.0
    gain, slope, lim, drag = flywheel_prms(ph, spec)
    return min(gain * weapon_u(spec, throttle, "flywheel") / (slope + drag), lim / max(drag, 1e-12))


def _axial(sec):
    I, a = sec["inertia"], sec["axis"]
    return sum(a[i] * I[i][j] * a[j] for i in range(3) for j in range(3))


def weapon_inertia_axial(spec) -> float:
    return _axial(spec["weapon"]) if has_weapon(spec) else 1e-9


def weapon_armature(spec) -> float:
    """Joint armature: an arm's servo motor seen through its gears; spinners a token 1.5e-5."""
    return spec["weapon"]["servo"].get("armature", 0.0) if is_arm(spec) else 1.5e-5


def flywheel_inertia_axial(spec) -> float:
    return _axial(spec["flywheel"]) if has_flywheel(spec) else 1e-9


# ----------------------------------------------------------------------------- MJCF
def _mesh_name(spec, fname):
    return f"{spec['id']}__{pathlib.Path(fname).stem}"


def headless() -> bool:
    """Batch runs (bench/tune workers) set NHRL_HEADLESS=1: visual meshes are left out of the model.
    Physics is identical (visual geoms never collide, inertias are explicit), and each worker needs
    ~5x less memory (the painted CAD meshes are most of a model's size)."""
    return os.environ.get("NHRL_HEADLESS") == "1"


def _visual_files(obj):
    """Mesh files of a spec / wheel / weapon visual: painted parts if given, else the single mesh."""
    if headless():
        return []
    if obj.get("visual_parts"):
        return [v["mesh"] for v in obj["visual_parts"]]
    key = "visual_mesh" if "visual_mesh" in obj else "mesh"
    return [obj[key]] if obj.get(key) else []


def _visual_geoms(spec, obj, rgba, pos="0 0 0", name=None):
    """Visual geoms (no collision). Painted parts keep their own colours; a single mesh gets `rgba`."""
    if headless():
        return ""
    if obj.get("visual_parts"):
        return "".join(f'<geom type="mesh" mesh="{_mesh_name(spec, v["mesh"])}" pos="{pos}" contype="0" conaffinity="0" '
                       f'group="1" rgba="{" ".join(f"{c:.3f}" for c in v["rgba"])}"/>' for v in obj["visual_parts"])
    files = _visual_files(obj)
    if not files:
        return ""
    nm = f'name="{name}" ' if name else ""
    return f'<geom {nm}type="mesh" mesh="{_mesh_name(spec, files[0])}" pos="{pos}" contype="0" conaffinity="0" group="1" rgba="{rgba}"/>'


def _assets(spec):
    files = list(_visual_files(spec))
    for w in spec["wheels"]:
        files += _visual_files(w)
    c = spec["collision"]
    files += [h + ".stl" for h in c["body_hulls"] + c["wedge_hulls"]]
    if has_weapon(spec):
        files += [h + ".stl" for h in spec["weapon"].get("hulls", [])]
        files += _visual_files(spec["weapon"])
    if has_flywheel(spec):
        files += _visual_files(spec["flywheel"])
    for b in linkage(spec):
        files += [h + ".stl" for h in b.get("hulls", [])] + _visual_files(b)
    if is_walker(spec):
        for b in spec["walker"]["shafts"] + spec["walker"]["treads"]:
            files += _visual_files(b)
    return {(_mesh_name(spec, f), (spec["_mesh_dir"] / f).as_posix()) for f in files}


def _chassis_inertial(spec, ph):
    total = ph["Mass"] * LB
    wheel_m = sum(w["mass"] for w in spec["wheels"])
    if is_walker(spec):
        wheel_m += sum(b["mass"] for b in spec["walker"]["shafts"] + spec["walker"]["treads"])
    wpn_m = spec["weapon"]["mass"] if has_weapon(spec) else 0.001
    wpn_m += sum(b["mass"] for b in linkage(spec))
    wpn_m += spec["flywheel"]["mass"] if has_flywheel(spec) else 0.001
    m_ch = max(0.05, total - wheel_m - wpn_m)
    extras = spec.get("extra_masses", [])
    m_cad = max(0.01, m_ch - sum(e["mass"] for e in extras))
    c0 = spec["chassis_com_cad"]
    com = [(m_cad * c0[i] + sum(e["mass"] * e["pos"][i] for e in extras)) / m_ch for i in range(3)]
    if spec.get("chassis_inertia_full"):        # from the CAD (about the chassis COM), scaled with the mass slider
        k = m_ch / spec.get("chassis_mass_nominal", m_ch)
        return m_ch, com, tuple(k * x for x in spec["chassis_inertia_full"])
    lx, ly, lz = spec["chassis_inertia_box"]
    return m_ch, com, (m_ch * (ly * ly + lz * lz) / 12, m_ch * (lx * lx + lz * lz) / 12, m_ch * (lx * lx + ly * ly) / 12, 0.0, 0.0, 0.0)


TEAM_RGBA = {"h": "0.95 0.25 0.25 1", "o": "0.25 0.55 1.0 1"}    # ours red, theirs blue (as in the 2D view)


def _full(b):
    I = b["inertia"]
    return f"{I[0]:.6g} {I[1]:.6g} {I[2]:.6g} {I[3]:.6g} {I[4]:.6g} {I[5]:.6g}"


def _walker_xml(p, spec, tmu):
    """Cam-driven walker (Nardo). Per side: a driven rear shaft body (hinge about the lateral axis; the drive motor's
    reflected inertia is its armature) and a front shaft body locked to it 1:1 (visual + inertia). Each tread is a chassis
    child that can only translate (slide x / z), so it stays level, and a `connect` pins it to its eccentric on the rear
    shaft: the pin then circles the shaft axis, which makes the tread's foot walk. No closed kinematic loops, and the
    front shaft needs no constraint (the slide joints are its rails).  Returns (bodies, equalities, foot names, tread names)."""
    Wk = spec["walker"]
    bodies, eq, feet, trs = [], [], [], []
    drv = {s["side"]: s["name"] for s in Wk["shafts"] if s["driven"]}
    for s in Wk["shafts"]:
        arm = Wk.get("shaft_armature", 2.6e-3) if s["driven"] else 1e-5
        pos, com = s["pos"], s["com"]
        bodies.append(f"""
      <body name="{p}_{s['name']}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}">
        <joint name="{p}_{s['name']}_j" type="hinge" axis="0 1 0" damping="0.002" armature="{arm:.6g}"/>
        <inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{s['mass']}" fullinertia="{_full(s)}"/>
        {_visual_geoms(spec, s, "0.7 0.7 0.7 1")}
      </body>""")
        if not s["driven"]:     # unpowered front shaft turns with the rear one (the treads are a parallelogram)
            eq.append(f'<joint joint1="{p}_{s["name"]}_j" joint2="{p}_{drv[s["side"]]}_j" polycoef="0 1 0 0 0" solref="0.002 1"/>')
    for t in Wk["treads"]:
        pin, com = t["pin"], t["com"]
        nm = f"{p}_tr_{t['name']}"
        fg = []
        for i, f in enumerate(t["feet"]):
            fg.append(f'<geom name="{p}_f_{t["name"]}{i}" type="box" size="{f["size"][0]} {f["size"][1]} {f["size"][2]}" '
                      f'pos="{f["pos"][0]:.5f} {f["pos"][1]:.5f} {f["pos"][2]:.5f}" contype="1" conaffinity="0" group="3" rgba="0 0 0 0" '
                      f'friction="{tmu} 0.005 0.0001"/>')
            feet.append(f"{p}_f_{t['name']}{i}")
        trs.append(nm)
        bodies.append(f"""
      <body name="{nm}" pos="{pin[0]:.5f} {pin[1]:.5f} {pin[2]:.5f}">
        <joint name="{nm}_x" type="slide" axis="1 0 0"/>
        <joint name="{nm}_z" type="slide" axis="0 0 1"/>
        <inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{t['mass']}" fullinertia="{_full(t)}"/>
        {''.join(fg)}
        {_visual_geoms(spec, t, "0.9 0.9 0.9 1")}
      </body>""")
        eq.append(f'<connect body1="{nm}" body2="{p}_{t["shaft"]}" anchor="0 0 0" solref="0.002 1"/>')
    return bodies, eq, feet, trs


def _linkage_xml(p, spec, wmask):
    """Nardo's lifter: coupler (nested in the crank) and rocker (on the chassis), closed by a `connect`."""
    W = spec["weapon"]
    nested, sib, eq, excl = "", "", [], []
    for b in W["linkage"]:
        com = b["com"]
        geoms = "".join(f'<geom name="{p}_c_weapon_{h}" type="mesh" mesh="{_mesh_name(spec, h + ".stl")}" group="3" rgba="0 0 0 0" '
                        f'friction="0.4 0.005 0.0001" contype="{wmask}" conaffinity="{wmask}"/>' for h in b.get("hulls", []))
        geoms += _visual_geoms(spec, b, "0.8 0.8 0.8 1")
        pos = b["pos"]
        xml = f"""
      <body name="{p}_lift_{b['name']}" pos="{pos[0]:.5f} {pos[1]:.5f} {pos[2]:.5f}">
        <joint name="{p}_lift_{b['name']}_j" type="hinge" axis="0 1 0" damping="0.002"/>
        <inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{b['mass']}" fullinertia="{_full(b)}"/>
        {geoms}
      </body>"""
        if b["parent"] == "wpn":
            nested += xml
        else:
            sib += xml
    cl = W["closure"]
    a = cl["anchor"]
    eq.append(f'<connect body1="{p}_lift_{cl["body1"]}" body2="{p}_lift_{cl["body2"]}" anchor="{a[0]:.5f} {a[1]:.5f} {a[2]:.5f}" solref="0.002 1"/>')
    return nested, sib, eq


def _robot_xml(p, name, spec, ph, pos, yaw, rgba, wcol, P):
    m_ch, com, inert = _chassis_inertial(spec, ph)
    bmu, tmu = P["bodyMu"], ph["TireMu"]
    geoms, extra_eq, excl = [], [], []
    vis = _visual_geoms(spec, spec, rgba, name=f"{p}_vis")
    if vis:
        geoms.append(vis)
    for i, mp in enumerate(spec.get("team_markers", [])):   # painted robots: small team-coloured discs on top
        tilt = f'zaxis="{mp[3]} {mp[4]} {mp[5]}" ' if len(mp) == 6 else ""      # [x, y, z, surface normal]: lies on a sloped lid
        geoms.append(f'<geom name="{p}_marker{i}" type="cylinder" size="{spec.get("team_marker_r", 0.022)} 0.0015" pos="{mp[0]} {mp[1]} {mp[2]}" {tilt}'
                     f'contype="0" conaffinity="0" group="1" rgba="{TEAM_RGBA[p]}"/>')
    c = spec["collision"]
    for i, b in enumerate(c.get("body_boxes", [])):
        vis = b.get("visible", False)
        geoms.append(f'<geom name="{p}_c_body_box{i}" type="box" size="{b["size"][0]} {b["size"][1]} {b["size"][2]}" '
                     f'pos="{b["pos"][0]} {b["pos"][1]} {b["pos"][2]}" group="{1 if vis else 3}" rgba="{rgba if vis else "0 0 0 0"}" friction="{bmu} 0.005 0.0001"/>')
        if vis:   # direction arrow on top of plain box robots
            top = b["pos"][2] + b["size"][2] + 0.002
            geoms.append(f'<geom type="box" size="{b["size"][0] * 0.3} {b["size"][1] * 0.12} 0.002" pos="{b["size"][0] * 0.55} 0 {top}" '
                         f'contype="0" conaffinity="0" group="1" rgba="1 1 1 1"/>')
    for s in spec.get("sliders", []):     # floor sliders (Mommy Issues' domes): friction from tires.py ("sliderMu")
        geoms.append(f'<geom name="{p}_s_{s["name"]}" type="sphere" size="{s["radius"]}" pos="{s["pos"][0]} {s["pos"][1]} {s["pos"][2]}" '
                     f'group="3" rgba="0 0 0 0" friction="{bmu} 0.005 0.0001"/>')
    for kind, hulls in (("body", c["body_hulls"]), ("wedge", c["wedge_hulls"])):
        for h in hulls:
            geoms.append(f'<geom name="{p}_c_{kind}_{h}" type="mesh" mesh="{_mesh_name(spec, h + ".stl")}" group="3" rgba="0 0 0 0" '
                         f'friction="{bmu} 0.005 0.0001"/>')
    wheels = []
    for w in spec["wheels"]:
        r, hw, wm = w["radius"], w["half_width"], w["mass"]
        iax, itr = 0.5 * wm * r * r, wm * (3 * r * r + 4 * hw * hw) / 12
        o = w.get("mesh_offset", [0.0, 0.0, 0.0])
        vis = _visual_geoms(spec, w, "0.08 0.08 0.08 1", pos=f"{o[0]:.5f} {o[1]:.5f} {o[2]:.5f}")
        shown = "0.08 0.08 0.08 1" if not vis else "0 0 0 0"
        wheels.append(f"""
      <body name="{p}_{w['name']}" pos="{w['pos'][0]:.5f} {w['pos'][1]:.5f} {w['pos'][2]:.5f}">
        <joint name="{p}_{w['name']}_j" type="hinge" axis="0 1 0" damping="0.0005" armature="0.0003"/>
        <inertial pos="0 0 0" mass="{wm}" diaginertia="{itr:.3g} {iax:.3g} {itr:.3g}"/>
        <geom name="{p}_t_{w['name']}" type="cylinder" size="{r:.5f} {hw:.5f}" quat="0.70710678 0.70710678 0 0"
              friction="{tmu} 0.005 0.0001" contype="1" conaffinity="1" group="{1 if not vis else 3}" rgba="{shown}"/>
        {vis}
      </body>""")
    if has_weapon(spec):
        W = spec["weapon"]
        wg, ws, wl, wd = weapon_prms(ph, spec)
        I = W["inertia"]
        wfull = f"{I[0][0]:.6g} {I[1][1]:.6g} {I[2][2]:.6g} {I[0][1]:.6g} {I[0][2]:.6g} {I[1][2]:.6g}"
        wmask = 5 if P["wpnFloor"] or is_arm(spec) else 1    # bit 1: robots/walls, bit 4: floor (arms always meet the floor)
        wgeoms = "".join(f'<geom name="{p}_c_weapon_{h}" type="mesh" mesh="{_mesh_name(spec, h + ".stl")}" group="3" rgba="0 0 0 0" '
                         f'friction="0.4 0.005 0.0001" contype="{wmask}" conaffinity="{wmask}"/>' for h in W.get("hulls", []))
        wgeoms += _visual_geoms(spec, W, wcol)
        a = W["axis"]
        lim = ""
        if is_arm(spec) and W.get("range"):        # servo hard stops: the hands hit our chassis (top plate / underside)
            lo, hi = sorted(W["range"])
            lim = f' limited="true" range="{math.radians(lo):.5f} {math.radians(hi):.5f}"'
        wcom, nested, sib = W.get("com", [0, 0, 0]), "", ""
        if W["type"] == "fourbar":
            nested, sib, leq = _linkage_xml(p, spec, wmask)
            extra_eq += leq
            excl.append(f'<exclude body1="{p}_lift_c" body2="{name}"/>')
        weapon = f"""
      <body name="{p}_wpn" pos="{W['axle'][0]} {W['axle'][1]} {W['axle'][2]}">
        <joint name="{p}_wpn_j" type="hinge" axis="{a[0]} {a[1]} {a[2]}" armature="{weapon_armature(spec):.6g}" damping="{wd:.6g}"{lim}/>
        <inertial pos="{wcom[0]} {wcom[1]} {wcom[2]}" mass="{W['mass']}" fullinertia="{wfull}"/>
        {wgeoms}{nested}
      </body>{sib}"""
    else:
        weapon = f"""
      <body name="{p}_wpn" pos="0 0 0.02">
        <joint name="{p}_wpn_j" type="hinge" axis="0 -1 0" damping="1e-6"/>
        <inertial pos="0 0 0" mass="0.001" diaginertia="1e-9 1e-9 1e-9"/>
      </body>"""
    if has_flywheel(spec):      # counter-rotating anti-gyro mass on the same dead shaft, inside the weapon
        Fw = spec["flywheel"]
        _, _, _, fd = flywheel_prms(ph, spec)
        I = Fw["inertia"]
        ffull = f"{I[0][0]:.6g} {I[1][1]:.6g} {I[2][2]:.6g} {I[0][1]:.6g} {I[0][2]:.6g} {I[1][2]:.6g}"
        a = Fw["axis"]
        weapon += f"""
      <body name="{p}_fly" pos="{Fw['axle'][0]} {Fw['axle'][1]} {Fw['axle'][2]}">
        <joint name="{p}_fly_j" type="hinge" axis="{a[0]} {a[1]} {a[2]}" armature="1e-5" damping="{fd:.6g}"/>
        <inertial pos="0 0 0" mass="{Fw['mass']}" fullinertia="{ffull}"/>
        {_visual_geoms(spec, Fw, wcol)}
      </body>"""
    else:
        weapon += f"""
      <body name="{p}_fly" pos="0 0 0.02">
        <joint name="{p}_fly_j" type="hinge" axis="0 1 0" damping="1e-6"/>
        <inertial pos="0 0 0" mass="0.001" diaginertia="1e-9 1e-9 1e-9"/>
      </body>"""
    if is_walker(spec):
        wbodies, weq, _, _ = _walker_xml(p, spec, tmu)
        wheels += wbodies
        extra_eq += weq
    body = f"""
    <body name="{name}" pos="{pos[0]} {pos[1]} 0.001" euler="0 0 {yaw}">
      <freejoint name="{name}_root"/>
      <inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m_ch:.5f}" fullinertia="{' '.join(f'{x:.6g}' for x in inert)}"/>
      {''.join(geoms)}
      {''.join(wheels)}
      {weapon}
    </body>"""
    # belt/chain coupling: every non-driven wheel follows the driven wheel on its side
    eq = []
    driven = {w["side"]: w["name"] for w in spec["wheels"] if w.get("driven")}
    if is_walker(spec):
        driven = {sh["side"]: sh["name"] for sh in spec["walker"]["shafts"] if sh["driven"]}
    eq += extra_eq
    for w in spec["wheels"]:
        if not w.get("driven"):
            k = w.get("belt_ratio", 1.0)          # this wheel's speed / driven wheel's speed (pulley teeth)
            eq.append(f'<joint joint1="{p}_{w["name"]}_j" joint2="{p}_{driven[w["side"]]}_j" polycoef="0 {k:.6g} 0 0 0" solref="0.002 1"/>')
    dg, ds, dl = drive_prms(ph)
    wg, ws, wl, _ = weapon_prms(ph, spec)
    acts = [f'<general name="{p}_drive_{s}" joint="{p}_{driven[s]}_j" ctrllimited="true" ctrlrange="-1 1" gaintype="fixed" '
            f'gainprm="{dg:.6g}" biastype="affine" biasprm="0 0 {-ds:.6g}" forcelimited="true" forcerange="{-dl:.6g} {dl:.6g}"/>'
            for s in ("l", "r")]
    acts.append(f'<general name="{p}_weapon" joint="{p}_wpn_j" ctrllimited="true" ctrlrange="{"-1" if is_arm(spec) else "0"} 1" gaintype="fixed" '
                f'gainprm="{wg:.6g}" biastype="affine" biasprm="0 0 {-ws:.6g}" forcelimited="true" forcerange="{-max(wl, 1e-6):.6g} {max(wl, 1e-6):.6g}"/>')
    fg, fs, fl, _ = flywheel_prms(ph, spec)
    acts.append(f'<general name="{p}_flywheel" joint="{p}_fly_j" ctrllimited="true" ctrlrange="0 1" gaintype="fixed" '
                f'gainprm="{fg:.6g}" biastype="affine" biasprm="0 0 {-fs:.6g}" forcelimited="true" forcerange="{-max(fl, 1e-6):.6g} {max(fl, 1e-6):.6g}"/>')
    return body, eq, acts, excl


def build_xml(P: dict) -> str:
    ar = ARENAS[P["arena"]]
    A, T, WH = ar["half"], 0.0127, ar["wall_h"]
    hs, os_ = ROBOTS[P["hType"]], ROBOTS[P["oType"]]
    assets = sorted(_assets(hs) | _assets(os_))
    mesh_xml = "".join(f'<mesh name="{n}" file="{f}"/>' for n, f in assets)
    hb, he, ha, hx = _robot_xml("h", "huey", hs, slot_phys(P, "h"), (-A / 2, -A / 2), 0.785, "0.62 0.64 0.70 1", "0.85 0.2 0.2 1", P)
    ob, oe, oa, ox = _robot_xml("o", "opp", os_, slot_phys(P, "o"), (A / 2, A / 2), -2.356, "0.30 0.52 0.85 1", "0.95 0.75 0.2 1", P)
    bmu = P["bodyMu"]
    walls = "".join(
        f'<geom name="wall_{n}" type="box" size="{sx} {sy} {WH / 2}" pos="{px} {py} {WH / 2}" material="wall_mat" '
        f'friction="{bmu} 0.005 0.0001" priority="1" contype="1" conaffinity="1"/>'
        for n, sx, sy, px, py in (("n", A + 2 * T, T, 0, A + T), ("s", A + 2 * T, T, 0, -A - T), ("e", T, A, A + T, 0), ("w", T, A, -A - T, 0)))
    # The real cages are closed boxes (lexan walls + roof): an invisible roof keeps thrown robots inside.
    walls += (f'<geom name="roof" type="box" size="{A} {A} {T}" pos="0 0 {WH + T}" group="3" rgba="0 0 0 0" '
              f'friction="{bmu} 0.005 0.0001" priority="1" contype="1" conaffinity="1"/>')
    eqs = "".join(he + oe)
    # tires meet the floor through normal-only pairs; tires.py adds their friction (no MuJoCo sliding chatter)
    pairs = "".join(f'<pair geom1="floor" geom2="{p}_t_{w["name"]}" condim="1"/>' for p, sp in (("h", hs), ("o", os_)) for w in sp["wheels"])
    pairs += "".join(f'<pair geom1="floor" geom2="{p}_s_{s["name"]}" condim="1"/>' for p, sp in (("h", hs), ("o", os_)) for s in sp.get("sliders", []))
    pairs += "".join(f'<pair geom1="floor" geom2="{p}_f_{t["name"]}{i}" condim="1" solref="0.003 1" solimp="0.95 0.99 0.001"/>' for p, sp in (("h", hs), ("o", os_))
                     if is_walker(sp) for t in sp["walker"]["treads"] for i in range(len(t["feet"])))
    pairs += "".join(hx + ox)
    return f"""<mujoco model="nhrl_{P['arena']}_{P['hType']}_vs_{P['oType']}">
  <compiler angle="radian"/>
  <option timestep="{P['dtFar'] / 1000:.6g}" integrator="implicit" gravity="0 0 -9.81"/>
  <size memory="128M"/>
  <visual>
    <global offwidth="1280" offheight="960"/>
    <headlight ambient="0.4 0.4 0.4" diffuse="0.6 0.6 0.6" specular="0.1 0.1 0.1"/>
    <map znear="0.005"/>
  </visual>
  <asset>
    <texture name="floor_tex" type="2d" file="{(TEX_DIR / ar['texture']).as_posix()}"/>
    <material name="floor_mat" texture="floor_tex" texrepeat="1 1" reflectance="0.02"/>
    <material name="wall_mat" rgba="0.75 0.8 0.85 0.12"/>
    {mesh_xml}
  </asset>
  <default>
    <geom condim="3" solref="0.003 1" solimp="0.95 0.99 0.001" contype="5" conaffinity="5"/>
  </default>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true" diffuse="0.8 0.8 0.8"/>
    <geom name="floor" type="plane" size="{A} {A} 0.05" material="floor_mat" friction="0.05 0.005 0.0001" contype="4" conaffinity="4"/>
    {walls}
    {hb}
    {ob}
  </worldbody>
  <contact>{pairs}</contact>
  {'<equality>' + eqs + '</equality>' if eqs else ''}
  <actuator>
    {''.join(ha + oa)}
  </actuator>
</mujoco>
"""
