"""Characterise a robot in the sim: wheel loads, weapon rpm/spin-up, top speed, turning vs weapon power.

    python tools/dev/characterize_robot.py apollo        # any id from models/robots/
    python tools/dev/characterize_robot.py apollo detail # + trace of a hard reverse from top speed

Use it after importing or changing a robot, and compare against real measurements.
"""
import sys, math, numpy as np, mujoco
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
from hueysim.sim import Sim
from hueysim import model as M
from hueysim import tires as T
rid = sys.argv[1] if len(sys.argv) > 1 else 'apollo'
arena = '12lb' if M.ROBOTS[rid]['class'] == '12lb' else '3lb'
s = Sim({"arena": arena, "hType": rid, "oType": "box3", "opp": "still", "autoCal": False, "spunUp": False}, seed=1)
m, d = s.model, s.data
A = M.ARENAS[arena]['half']
FLY = M.has_flywheel(s.hspec)
ARM = M.is_arm(s.hspec)        # swinging arm (Mommy Issues): idle = the panel's hold loop, else a fixed throttle
arm_u = None
def place(x, y, th=0.0, wpn=0.0, fly=0.0):
    mujoco.mj_resetData(m, d)
    d.qpos[s.h_qadr:s.h_qadr+7] = [x, y, 0.002, math.cos(th/2), 0, 0, math.sin(th/2)]
    d.qpos[s.o_qadr:s.o_qadr+7] = [A-0.3, A-0.3, 0.002, 1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    d.qvel[s.h_wdof] = M.weapon_steady_omega(M.slot_phys(s.P, 'h'), s.hspec, wpn)
    d.qvel[s.fdof['h']] = M.flywheel_steady_omega(M.slot_phys(s.P, 'h'), s.hspec, fly)
    d.ctrl[:] = 0; d.ctrl[s.act['h_weapon']] = M.weapon_u(s.hspec, wpn)
    d.ctrl[s.act['h_flywheel']] = M.weapon_u(s.hspec, fly, 'flywheel') if FLY else 0.0
def run(secs, l=0.0, r=0.0, dt=0.0002, rec=None):
    m.opt.timestep = dt
    d.ctrl[s.act['h_drive_l']], d.ctrl[s.act['h_drive_r']] = l, r
    out = []
    n = int(round(secs/dt))
    for k in range(n):
        if ARM:
            d.ctrl[s.act['h_weapon']] = s.arm_hold_u('h', d) if arm_u is None else arm_u
        T.step(m, d, s.tires)
        if rec and k % 20 == 0: out.append(rec())
    return out
def state():
    R = d.xmat[s.hid].reshape(3, 3); v = d.qvel[s.h_vadr:s.h_vadr+3]
    w = R.T @ d.qvel[s.h_vadr+3:s.h_vadr+6]
    return dict(t=d.time, v=float(v[0]*R[0,0]+v[1]*R[1,0]), yaw=float((R @ w)[2]) if False else float(d.qvel[s.h_vadr+5]),
                roll=math.degrees(math.atan2(R[2,1], R[2,2])), pitch=math.degrees(math.asin(-R[2,0])),
                z=float(d.xpos[s.hid][2]), wpn=abs(float(d.qvel[s.h_wdof])))
# --- static wheel loads
place(0, 0); run(0.5)
tire = {g: m.geom(g).name for g in range(m.ngeom) if (m.geom(g).name or '').startswith('h_t_')}
F = {n: 0.0 for n in tire.values()}; other = 0.0
f6 = np.zeros(6)
for i in range(d.ncon):
    c = d.contact[i]; g = {c.geom1, c.geom2}
    if m.geom('floor').id not in g: continue
    mujoco.mj_contactForce(m, d, i, f6)
    gg = (g - {m.geom('floor').id}).pop()
    if not (m.geom(gg).name or '').startswith('h_'): continue      # opponent
    if gg in tire: F[tire[gg]] += f6[0]
    else: other += f6[0]
tot = sum(F.values()) + other
print(f"[{rid}] mass {sum(m.body_mass[b] for b in range(m.nbody) if m.body_rootid[b]==s.hid):.3f} kg; floor load: " + ", ".join(f"{k[4:]} {v/tot*100:.0f}%" for k, v in F.items()) + f", other {other/tot*100:.0f}%")
# --- arm weapons: hold, swing speed / time, floor push, self-righting (then straight + spin with the arm held)
if ARM:
    W = s.hspec['weapon']; wq = s.wqadr['h']; rng = W.get('range', [-180, 180])
    ang = lambda: math.degrees(float(d.qpos[wq]))
    def arm_state():
        x = state(); x['arm'] = ang(); x['aw'] = float(d.qvel[s.h_wdof]); return x
    place(0, 0); run(0.6)
    print(f"  arm held at {ang():+.2f} deg with throttle {s.arm_hold_u('h', d):+.4f} (armHold cap {s.P['armHold']:.2f}); "
          f"armature {m.dof_armature[s.h_wdof]:.2e} kg m^2, range {rng[0]:.0f}..{rng[1]:.0f} deg")
    for u in (0.25, 0.5, 1.0, -1.0):
        place(0, 0); run(0.3)
        arm_u = u
        tr = run(0.6, rec=arm_state, dt=0.0001)
        arm_u = None
        tgt = 90.0 if u > 0 else rng[0] * 0.95
        hit = next((x for x in tr if (x['arm'] >= tgt if u > 0 else x['arm'] <= tgt)), None)
        stop = tr[-1]['arm']
        msg = (f"90 deg in {hit['t'] - tr[0]['t']:.3f} s at {abs(hit['aw']):.1f} rad/s (sign tip {abs(hit['aw']) * W['tip_r']:.1f} m/s, "
               f"KE {0.5 * (M.weapon_inertia_axial(s.hspec) + m.dof_armature[s.h_wdof]) * hit['aw'] ** 2:.2f} J incl. rotor)" if hit and u > 0 else
               f"back stop in {hit['t'] - tr[0]['t']:.3f} s" if hit else "never got there")
        print(f"  arm throttle {u:+.0%}: {msg}; ends at {stop:.0f} deg; robot pitch {min(x['pitch'] for x in tr):.1f}..{max(x['pitch'] for x in tr):.1f} deg, "
              f"max lift {max(x['z'] for x in tr) * 1000:.0f} mm{'  FLIPPED' if any(abs(x['roll']) > 90 or abs(x['pitch']) > 80 for x in tr) else ''}")
    for u in (1.0, -1.0, 0.5, -0.5):          # self-righting from upside down
        mujoco.mj_resetData(m, d)
        d.qpos[s.h_qadr:s.h_qadr + 7] = [0, 0, 0.075, 0, 1, 0, 0]
        d.qpos[s.o_qadr:s.o_qadr + 7] = [A - 0.3, A - 0.3, 0.002, 1, 0, 0, 0]
        mujoco.mj_forward(m, d); d.ctrl[:] = 0
        arm_u = 0.0; run(0.8)
        arm_u = u; tr = run(1.5, rec=arm_state)
        arm_u = 0.0; tr += run(1.0, rec=arm_state)
        arm_u = None
        R = d.xmat[s.hid].reshape(3, 3)
        print(f"  self-right from inverted, arm throttle {u:+.0%}: {'RIGHTED' if R[2, 2] > 0.5 else 'still inverted' if R[2, 2] < -0.5 else 'on its side/end'} "
              f"(body up·z {R[2, 2]:+.2f}, arm {ang():.0f} deg)")
# --- weapon steady speed and spin-up
rpm = 60/(2*math.pi)
for u in (() if ARM else (0.5, 0.6, 0.8, 1.0)):
    place(0, 0); d.ctrl[s.act['h_weapon']] = M.weapon_u(s.hspec, u)
    tr = run(4.0, rec=lambda: (d.time, abs(float(d.qvel[s.h_wdof]))))
    wss = tr[-1][1]; t90 = next(t for t, w in tr if w > 0.9*wss)
    print(f"  weapon stick {u:.0%}: {wss*rpm:,.0f} rpm (tip {wss*s.hspec['weapon']['tip_r']*2.237:.0f} mph), 0->90% in {t90:.2f} s, "
          f"L={wss*M.weapon_inertia_axial(s.hspec):.2f} N m s")
for stick in (() if ARM else (0.5, 0.6, 0.7, 0.8)):
    print(f"  stick {stick:.0%} -> drive {M.weapon_u(s.hspec, stick):.3f} -> {M.weapon_steady_omega(M.slot_phys(s.P,'h'), s.hspec, stick)*rpm:,.0f} rpm")
# --- flywheel steady speed, spin-up and share of the weapon's angular momentum it cancels
if FLY:
    Iw, If = M.weapon_inertia_axial(s.hspec), M.flywheel_inertia_axial(s.hspec)
    for u in (0.5, 0.75, 1.0):
        place(0, 0); d.ctrl[s.act['h_flywheel']] = M.weapon_u(s.hspec, u, 'flywheel')
        tr = run(4.0, rec=lambda: (d.time, abs(float(d.qvel[s.fdof['h']]))))
        wss = tr[-1][1]; t90 = next(t for t, w in tr if w > 0.9*wss)
        print(f"  flywheel stick {u:.0%}: {wss*rpm:,.0f} rpm, 0->90% in {t90:.2f} s, L={wss*If:.2f} N m s")
    for wu in (0.6, 0.8, 1.0):
        ww = M.weapon_steady_omega(M.slot_phys(s.P, 'h'), s.hspec, wu)
        print(f"  weapon {wu:.0%} ({ww*rpm:,.0f} rpm): cancels " + ", ".join(
            f"{If*M.flywheel_steady_omega(M.slot_phys(s.P, 'h'), s.hspec, fu)/(Iw*ww):.1%} at fly {fu:.0%}" for fu in (0.5, 0.75, 1.0)))
# --- straight line (stop before the far wall)
for u in ((0.0,) if ARM else (0.0, 0.82)):
    place(-A+0.3, 0, 0.0, u)
    tr = []
    while d.qpos[s.h_qadr] < A - 1.2 and d.time < 3:
        tr += run(0.02, 1, 1, rec=state)
    vmax = max(x['v'] for x in tr); t63 = next(x['t'] for x in tr if x['v'] > 0.63*vmax)
    pmin = min(x['pitch'] for x in tr); pmax = max(x['pitch'] for x in tr)
    print(f"  straight, weapon {u:.0%}: top {vmax/0.3048:.1f} ft/s ({vmax*2.237:.1f} mph), 63% in {t63:.2f} s, pitch {pmin:.1f}..{pmax:.1f} deg")
    # hard stop from speed: full reverse
    tr = run(0.6, -1, -1, rec=state)
    print(f"     full-reverse from speed: pitch range {min(x['pitch'] for x in tr):.1f}..{max(x['pitch'] for x in tr):.1f} deg, max lift {max(x['z'] for x in tr)*1000:.0f} mm")
# --- turning in place vs weapon power
for u in ((0.0,) if ARM else (0.0, 0.3, 0.6, 0.82, 1.0)):
  for fly in ((0.0, 0.75) if FLY and u > 0 else (0.0,)):
    for turn in (1.0, 0.3):
        place(0, 0, 0, u, fly)
        tr = run(2.5, -turn, turn, rec=state)
        late = [x for x in tr if x['t'] > 1.0]
        w = np.mean([abs(x['yaw']) for x in late]); rmax = max(abs(x['roll']) for x in late); pm = max(abs(x['pitch']) for x in late)
        flip = any(abs(x['roll']) > 90 or abs(x['pitch']) > 60 for x in tr)
        print(f"  spin turn={turn:.1f} weapon {u:.0%}{f' fly {fly:.0%}' if FLY else ''}: {math.degrees(w):.0f} deg/s, max |roll| {rmax:.1f}, max |pitch| {pm:.1f}{'  FLIPPED' if flip else ''}")
if len(sys.argv) > 2:
    place(-A+0.3, 0, 0.0, 0.82)
    while d.qpos[s.h_qadr] < A - 1.2: run(0.02, 1, 1)
    tr = run(0.8, -1, -1, rec=state)
    for x in tr[::12]:
        print(f"   t {x['t']:.2f} v {x['v']:.2f} yaw {math.degrees(x['yaw']):6.0f} roll {x['roll']:6.1f} pitch {x['pitch']:6.1f} z {x['z']*1000:5.1f}mm wpn {x['wpn']*60/6.283:6.0f}")
