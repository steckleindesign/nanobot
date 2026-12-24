"""Leg gripper VARIANT "scoop and finger" for the bus-servo leg in mech/chassis_concept (2026-12-22). FOR REVIEW ONLY.

Idea: a dustpan and a finger, for flat and tiny things. The baseline leg gripper cannot take thin objects (its finger
passes 1.5 mm above the floor). Here the fixed jaw is a thin springy sheet-metal BLADE that lies flat on the floor,
and the moving jaw is one WIPER finger that turns about an axis square to the blade, like a windscreen wiper, so
its soft lip stays on the floor and on the blade over the whole sweep. It sweeps things sideways over the blade's
leading edge, pushes them against an end wall and stays there as a gate.

How the blade gets to the floor: by tilting the shin, nothing folds. The blade is fixed to the shin at THETA degrees,
on a plane that touches the ball of the rubber foot tip. With the shin upright the blade slopes up and outward, clear
of the floor. Tuck the foot THETA degrees inward under the body and the whole blade lands flat, together with the
foot tip. Lift the leg and bring the shin upright again and the tray slopes THETA degrees down towards its end wall,
so what is on it slides to the wall and stays.

Parts (2 printed, the standard round foot tip is kept):
  holder  slides up the shin rail (M3 lock + nut). Carries the micro servo by its two ears (2 x M2 + nuts), the end
          wall the blade is screwed to (2 x M2 + nuts) and a low curved rim round the back of the tray.
  finger  clamps the servo's stock horn. A straight wiper with a hooked tip and a rubber lip.
  blade   NOT printed: 0.25 mm stainless spring sheet, one 90 degree fold (the flange on the end wall).
  lip     NOT printed: 1.2 mm rubber strip on the wiper's face, reaching the floor.

ASSUMED, not checked: that a 0.25 mm edge pressed on the floor lets a coin ride up it; that the wiper's push does not
spin the object out of the sweep (only a frictionless 2-D push of a disc is computed); stiffness of the thin rim and
of the holder; lead routing; hip swing with the tool on. The holder is handed: drawn for a left leg with the mouth
towards -y; a right leg takes the mirror image. The leg itself is a concept with assumed servo sizes.

Frames: leg frame of chassis_concept.py (x outward, y along the body, z up). "Blade frame": s along the blade away
from the foot, y as in the leg, n square to the blade; origin where the foot's ball touches the floor in the pick-up
pose, so n = 0 is the floor then. Wiper angle: 0 = lying along the leading edge (gate just shut), positive = further
in towards the end wall, negative = swung out in front of the mouth. The mouth faces -y.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python gripper_scoop_finger.py [spp] [check]
  -> gripper_scoop_finger.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, xc, yc, zc, lc, XA, ZA, FLOOR, COL, RZ0, RZ1
TMP = lc.TMP

# ---- micro servo, MG92B as measured (MG90S is the same size class); same numbers as the baseline gripper ----
mL, mW, mH = 22.5, 12.0, 25.0        # length, width, bottom to the flat case top
mEO, mET, mED = 4.25, 2.0, 2.5       # ear overhang past each end, ear thickness, ear below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear hole spacing
SERVO_G = 13.4
# ---- layout ----
THETA = 35.0                         # the blade's angle to the shin = how far the foot is tucked in to lay it on the floor
RB = 8.5                             # ball radius of the baseline rubber tip (chassis_concept.boot)
PS, PY = 26.5, -22.0                 # wiper pivot (the servo shaft) in the blade frame
NS = 11.0                            # the servo's shaft face above the blade plane; the servo stands on its head
RT = 42.0                            # tray radius: inner face of the rim, from the pivot
WOFF = 7.5                           # the end wall's tray face is this far inboard of the pivot
BT = 0.25                            # blade thickness. ASSUMED material: 301 stainless spring sheet, half hard
RAKE = 1.0                           # the free blade droops this much (fold made at 91 deg), so its far end touches down first
YE = -1.5                            # leading edge, in y from the pivot: the shut gate (wiper at 0) stands 1.5 mm behind it
WT, WALL_H = 4.0, 9.5                # end wall
CHK, CHK_H = 2.5, 8.0                # rim round the tray
FL_H = 8.0                           # blade flange height
NCUT = 10.4                          # nothing of the holder is lower than this over the tray
RW = 40.6                            # wiper tip radius
T_BACK, T_ARM, T_LIP, T_HOOK = -3.7, -1.2, 0.0, 7.5   # wiper, measured forward (closing direction) from the radial line:
                                     # back of the arm, its front face, the lip's face (on the radial line), tip of the hook
FING_H = 6.5                         # top of the wiper above the blade plane
OPEN, STOW = -88.0, 82.0             # wiper angles: wide open, parked for walking
HUB_R, HOOK = 6.5, 2.5               # wiper hub radius; radial depth of the hooked tip
BX = 16.2                            # outer face of the rail clamp from the shin axis (as the baseline gripper)
BY0 = PY + mW / 2 + 3.5              # the rail clamp is widened on the servo's side
E_STEEL, RHO_STEEL = 193000.0, 7.9   # MPa, g/cm3
QUARTER = (24.3, 1.75)
PILL = (12.0, 6.0)
BRICK = (16.0, 32.0, 9.6)
EARBUD = (31.0, 22.0, 24.0)

th = math.radians(THETA)
CT, ST = math.cos(th), math.sin(th)
TX, TZ = XA + RB * ST, FLOOR + RB - RB * CT          # blade frame origin in the leg frame (shin upright)
SW = PS - WOFF - BT                                  # printed end wall's tray-side face; the blade's flange lies on it

def to_shin(wp):                     # blade frame (s, y, n) -> leg frame with the shin upright
    return wp.rotate((0, 0, 0), (0, 1, 0), -THETA).translate((TX, 0, TZ))

def b_of(x, z):                      # leg frame (shin upright) -> blade frame (s, n)
    dx, dz = x - TX, z - TZ
    return dx * CT + dz * ST, -dx * ST + dz * CT

def h_of(s, n):                      # height above the floor of a blade-frame point when the shin is upright
    return TZ - FLOOR + s * ST + n * CT

# ---------------------------------------------------------------- parts, blade frame unless noted
def servo_b():
    s0, s1 = PS - (mL - mOFF), PS + mOFF
    s = box(s0, s1, PY - mW / 2, PY + mW / 2, NS, NS + mH)
    s = s.union(box(s0 - mEO, s1 + mEO, PY - mW / 2, PY + mW / 2, NS + mED, NS + mED + mET))
    return s.union(zc(PS, PY, 5.9, NS - 4.0, NS)).union(zc(PS, PY, 2.4, NS - 9.0, NS))

def holder():
    """One printed part. Returned in the leg frame."""
    s0, s1 = PS - (mL - mOFF), PS + mOFF
    tab0, tab1 = NS, NS + mED                                              # the ears rest on two tabs, above the servo's round boss
    outer = zc(PS, PY, RT + CHK, 0, 30)
    wall = box(SW - WT, SW, PY + YE, PY + RT + CHK, 0.3, WALL_H).intersect(outer)
    rim = (zc(PS, PY, RT + CHK, 0.6, CHK_H).cut(zc(PS, PY, RT, 0, 30))
           .intersect(box(SW - WT, PS + RT + CHK + 1, PY + RIM_Y, PY + RT + CHK + 1, 0, 30)))
    tabs = box(s0 - mEO - 1.0, s0 - 0.3, PY - mW / 2, PY + mW / 2 + 0.5, tab0, tab1).union(
        box(s1 + 0.3, s1 + mEO + 1.0, PY - mW / 2, PY + mW / 2 + 0.5, tab0, tab1))
    c1, c2 = b_of(XA - 2.0, RZ1 - 0.5), b_of(XA + BX, RZ1 - 0.5)           # wing plate: joins tabs, end wall and rail clamp
    pts = [(s0 - mEO - 1.0, tab0), (s0 - mEO - 1.0, tab1), c1, c2, (s1 + mEO + 1.0, tab1), (s1 + mEO + 1.0, tab0),
           (SW, tab0), (SW, WALL_H - 1.0), (SW - WT, WALL_H - 1.0), (SW - WT, tab0)]
    y0, y1 = PY + mW / 2 + 0.3, BY0 + 0.5
    wing = cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))
    gusset = box(SW - WT, SW, BY0, 10.0, WALL_H - 1.5, 12.5)               # end wall up into the rail clamp
    part = wall.union(rim).union(tabs).union(wing).union(gusset)
    for sh in (PS + mOFF - mL / 2 - mHOLE / 2, PS + mOFF - mL / 2 + mHOLE / 2):      # servo ears: M2, nut under the tab
        part = part.cut(zc(sh, PY, 1.15, tab0 - 1, tab1 + 1))
    for yh in FLANGE_Y:                                                    # blade flange: M2 from the tray side, nut dropped into the wall
        part = part.cut(xc(PY + yh, 5.0, 1.15, SW - WT - 1, SW + 1)).cut(box(SW - 2.9, SW - 1.1, PY + yh - 2.1, PY + yh + 2.1, 2.9, WALL_H + 1))
    part = to_shin(part)
    clamp = rbox(XA + COL + 0.2, XA + BX, BY0, 10.0, RZ0, RZ1, 1.5)        # on the shin rail, as the baseline gripper's base
    clamp = clamp.cut(to_shin(box(SW, PS + RT + 20, PY - 20, PY + RT + 20, -20, NCUT)))   # keep the tray's headroom
    part = part.union(clamp)
    zl = (RZ0 + RZ1) / 2
    part = part.cut(cc.slot_x(XA + COL, 0, RZ0 - 1, RZ1 + 1))
    part = part.cut(box(XA - COL - 0.3, XA + COL + 0.2, -COL - 0.3, COL + 0.3, FLOOR, cc.CZ1 + 0.5))   # the shin's square leg
    part = part.cut(zc(XA, 0, RB + 0.4, FLOOR, FLOOR + 17.4))                                         # the rubber tip
    part = part.cut(yc(XA + 9.3, zl, 1.7, 4, 11)).cut(box(XA + 7.5, XA + 11.1, 6.0, 8.6, zl - 2.9, RZ1 + 1))   # side lock: M3 + nut
    return part

FLANGE_Y = (4.0, 35.0)
RIM_Y = 1.0                          # the rim starts this far behind the pivot line

def flange_b():
    fl = box(SW, SW + BT, PY + YE, PY + math.sqrt(RT ** 2 - WOFF ** 2) - 0.3, 0, FL_H)
    for yh in FLANGE_Y:
        fl = fl.cut(xc(PY + yh, 5.0, 1.15, SW - 1, SW + 1))
    return fl

def blade_b(rake=RAKE):
    flat = zc(PS, PY, RT + 2.0, 0, BT).intersect(box(SW, PS + RT + 3, PY + YE, PY + RT + 3, -1, 1))
    if rake:
        flat = flat.rotate((SW, 0, 0), (SW, 1, 0), rake)
    return flat.union(flange_b())

def hub_b():
    return zc(PS, PY, HUB_R, NS - 9.5, NS - 4.5)

def finger_b(phi):
    f = hub_b()
    f = f.union(box(PS + 3.0, PS + RW, PY + T_BACK, PY + T_ARM, 0.8, FING_H))
    f = f.union(box(PS + RW - HOOK, PS + RW, PY + T_ARM, PY + T_HOOK, 0.8, FING_H))
    f = f.cut(zc(PS, PY, 2.6, 0, NS))
    return f.rotate((PS, PY, 0), (PS, PY, 1), phi)

def lip_b(phi):                      # rubber strip on the wiper's face; its lower edge is at floor level
    return box(PS + 8.0, PS + RW - HOOK, PY + T_ARM, PY + T_LIP, 0.0, FING_H).rotate((PS, PY, 0), (PS, PY, 1), phi)

def coin_b(cs, cy, z0):
    return zc(cs, cy, QUARTER[0] / 2, z0, z0 + QUARTER[1])

def pill_b(cs, cy, z0, along="y"):
    r, h = PILL[1] / 2, PILL[0] / 2 - PILL[1] / 2
    if along == "y":
        p = yc(cs, z0 + r, r, cy - h, cy + h)
        ends = ((cs, cy - h), (cs, cy + h))
    else:
        p = xc(cy, z0 + r, r, cs - h, cs + h)
        ends = ((cs - h, cy), (cs + h, cy))
    for es, ey in ends:
        p = p.union(cq.Workplane("XY").sphere(r).translate((es, ey, z0 + r)))
    return p

def block_b(s0, y0, ds, dy, h, z0, r=0.0):
    return rbox(s0, s0 + ds, y0, y0 + dy, z0, z0 + h, r) if r else box(s0, s0 + ds, y0, y0 + dy, z0, z0 + h)

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def gap(a, b):
    try:
        return a.val().distance(b.val())
    except Exception:
        return float("nan")

# ---------------------------------------------------------------- leg poses
def pose(tuck, foot_up=0.0):
    """Shin tucked `tuck` deg (foot inward), foot tip `foot_up` above the floor, hip fixed -> link angle, ankle x, ankle z."""
    za = FLOOR + foot_up + RB + (cc.TIB - RB) * math.cos(math.radians(tuck))
    a2 = math.asin((za - cc.KZ) / cc.FEM)
    return math.degrees(a2), cc.COXA + cc.FEM * math.cos(a2), za

def rot_y(deg, px, pz, tx=0.0, tz=0.0):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    R = np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])
    A_, B_ = np.eye(4), np.eye(4)
    A_[:3, 3] = (-px, 0, -pz)
    B_[:3, 3] = (px + tx, 0, pz + tz)
    return B_ @ R @ A_

def pose_mats(tuck, foot_up=0.0):
    a2, xa, za = pose(tuck, foot_up)
    return rot_y(tuck, XA, ZA, xa - XA, za - ZA), rot_y(-(a2 - cc.A), cc.COXA, cc.KZ)

def shin_posed(sol, tuck, foot_up=0.0):
    a2, xa, za = pose(tuck, foot_up)
    return sol.rotate((XA, 0, ZA), (XA, 1, ZA), tuck).translate((xa - XA, 0, za - ZA))

def link_posed(tuck, foot_up=0.0):
    a2, xa, za = pose(tuck, foot_up)
    return cc.link().rotate((cc.COXA, 0, cc.KZ), (cc.COXA, 1, cc.KZ), -(a2 - cc.A))

def mesh(sol):
    vs, ts = sol.val().tessellate(0.03, 0.15)
    return np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)

def low(V, M=None):                  # lowest vertex above the floor
    if M is not None:
        V = (np.c_[V, np.ones(len(V))] @ M.T)[:, :3]
    return V[:, 2].min() - FLOOR

# ---------------------------------------------------------------- object placement on the tray
def place(make, obstacles, s_steps=10, y_steps=12):
    """Stand an object on the blade behind the shut gate: as near the end wall and the mouth as it clears, then slide it
    to the back. make(s0, y0) builds it with its inboard, mouth-side corner there. Returns (s0, y0) or None, and what it hit."""
    hit_names = []
    hits = lambda o: next(([n] for n, ob in obstacles if vol(o, ob) > 0.05), [])       # the first thing it meets
    for k in range(s_steps):
        s0 = PS - WOFF + 0.2 + 2.0 * k
        for j in range(y_steps):
            y0 = PY + T_LIP + 0.2 + 1.5 * j
            h = hits(make(s0, y0))
            if h:
                hit_names += [n for n in h if n not in hit_names]
                continue
            while y0 < PY + RT and not hits(make(s0, y0 + 0.5)):
                y0 += 0.5
            return (s0, y0), hit_names
    return None, hit_names

def close_on(targets, start=0.0, stop=95.0):
    """Turn the wiper in from `start` until it meets a target; the angle one step before contact."""
    a = start
    while a < stop:
        f, l = finger_b(a + 1), lip_b(a + 1)
        if any(vol(f, t) > 0.05 or vol(l, t) > 0.05 for t in targets):
            return a
        a += 1
    return a

# ---------------------------------------------------------------- 2-D checks in front of the mouth, pivot at the origin
def gather_window(shape, step=0.5):
    """Where may an object lie on the floor so that the open wiper, set down from above, has it inside its sweep?
    Inside = in front of the leading edge, on the closing side of the open wiper's lip, within the hook, clear of the hub.
    shape = ("disc", r) or ("rect", a, b). Returns the valid centre positions (any turn of the object counts)."""
    uo = np.array([math.cos(math.radians(OPEN)), math.sin(math.radians(OPEN))])
    to = np.array([-uo[1], uo[0]])
    g = np.arange(-RT - 5, RT + 5 + step, step)
    C = np.array(np.meshgrid(g, g)).reshape(2, -1).T
    if shape[0] == "disc":
        r, d = shape[1], np.linalg.norm(C, axis=1)
        ok = (C[:, 1] <= YE - 0.3 - r) & (C @ to >= T_LIP + r) & (d <= RW - HOOK - r) & (d >= HUB_R + 0.3 + r)
        return C[ok]
    ha, hb = shape[1] / 2, shape[2] / 2
    ok = np.zeros(len(C), bool)
    for psi in range(0, 180, 5):
        ca, sa = math.cos(math.radians(psi)), math.sin(math.radians(psi))
        ex, ey = np.array([ca, sa]), np.array([-sa, ca])
        good = np.ones(len(C), bool)
        for sx in (-1, 1):
            for sy in (-1, 1):
                P = C + sx * ha * ex + sy * hb * ey
                good &= (P[:, 1] <= YE - 0.3) & (P @ to >= T_LIP) & (np.linalg.norm(P, axis=1) <= RW - HOOK)
        q = np.c_[np.abs(C @ ex) - ha, np.abs(C @ ey) - hb].clip(min=0)    # the hub's centre to the rectangle
        ok |= good & (np.linalg.norm(q, axis=1) >= HUB_R + 0.3)
    return C[ok]

def push_disc(c0, r, steps=0.25):
    """Crude 2-D check of the wiper pushing a disc that lies on the floor: the wiper's face has no friction (the disc only
    moves square to it), the hook stops it at the tip, the end wall and the rim stop it on the tray. Says nothing about
    climbing the blade's edge. Returns the track [(wiper angle, x, y)], the angle at which the disc is trapped, and
    whether it is then wholly over the blade."""
    c = np.array(c0, float)
    track, a = [(OPEN, c[0], c[1])], OPEN
    while a < 90.0:
        a += steps
        u = np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
        t = np.array([-u[1], u[0]])
        n = c.copy()
        d = n @ t - T_LIP
        if d < r and -r < n @ u < RW + r:
            n = n + (r - d) * t
        if n @ u + r > RW - HOOK and n @ t < T_HOOK + r:                   # the hook
            n = n - (n @ u + r - (RW - HOOK)) * u
        on_tray = n[1] > YE
        if on_tray and n[0] < -WOFF + r:                                   # end wall
            n[0] = -WOFF + r
        if n[1] > RIM_Y and np.linalg.norm(n) > RT - r:                    # rim
            n = n * (RT - r) / np.linalg.norm(n)
        if n @ t - T_LIP < r - 0.05:                                       # still inside the wiper: nowhere left to go
            return np.array(track), a - steps, c[1] - r >= YE
        c = n
        track.append((a, c[0], c[1]))
    return np.array(track), 90.0, c[1] - r >= YE

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    print(f"blade at {THETA:.0f} deg to the shin, on a plane touching the foot's ball; pivot at s {PS:.1f}, y {PY:.1f}; tray radius {RT:.0f}")
    # ------------------------------------------------------------ solids, leg frame with the shin upright
    hold = holder()
    fixed = dict(s_holder=hold, s_servo=to_shin(servo_b()), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(), foot=cc.servo_side(cc.XA, cc.ZA))
    blade_flat, blade_free = to_shin(blade_b(0.0)), to_shin(blade_b(RAKE))
    F = lambda a: to_shin(finger_b(a))
    Lp = lambda a: to_shin(lip_b(a))
    # ------------------------------------------------------------ wiper range
    a_empty = close_on([flange_b()], 60.0)                                  # empty: the hook meets the blade's flange
    print(f"wiper: open {OPEN:.0f} deg, gate shut 0, hook on the end wall at {a_empty:.0f}, parked at {STOW:.0f}; servo travel used {STOW - OPEN:.0f} deg "
          f"({a_empty - OPEN:.0f} to the wall; an MG90S gives about 180)")
    # ------------------------------------------------------------ the four objects, each alone on the tray
    obst = [(n, s) for n, s in (("the tool's holder", hold), ("the tool's servo", fixed["s_servo"]), ("wiper hub", to_shin(hub_b())), ("shin", fixed["shin"]),
                                ("rail", fixed["rail_shin"]), ("rubber tip", fixed["boot"]), ("blade flange", blade_flat))]
    trials = [("quarter, flat", lambda s0, y0: coin_b(s0 + QUARTER[0] / 2, y0 + QUARTER[0] / 2, BT), ("disc", QUARTER[0] / 2), None),
              ("pill, lying", lambda s0, y0: pill_b(s0 + PILL[1] / 2, y0 + PILL[0] / 2, BT, "y"), ("rect", PILL[1], PILL[0]), None),
              ("2 x 4 brick flat, long side on the wall", lambda s0, y0: block_b(s0, y0, BRICK[0], BRICK[1], BRICK[2], BT), ("rect", BRICK[0], BRICK[1]), (BRICK[0], BRICK[2])),
              ("2 x 4 brick flat, long side on the wiper", lambda s0, y0: block_b(s0, y0, BRICK[1], BRICK[0], BRICK[2], BT), ("rect", BRICK[0], BRICK[1]), (BRICK[1], BRICK[2]))]
    for a_, b_, c_ in ((0, 1, 2), (0, 2, 1), (1, 2, 0)):
        ds, dy, hh = EARBUD[a_], EARBUD[b_], EARBUD[c_]
        for ds, dy in ((ds, dy), (dy, ds)):
            trials.append((f"earbud capsule, {ds:.0f} out x {dy:.0f} deep x {hh:.0f} tall",
                           lambda s0, y0, ds=ds, dy=dy, hh=hh: block_b(s0, y0, ds, dy, hh, BT, 0.3 * min(ds, dy)), ("rect", ds, dy), (ds, hh)))
    print("the sample objects. 'tray' = stands on the blade behind the shut gate (3-D, each alone); 'gather' = lies wholly inside the open wiper's sweep "
          "on the floor (2-D; for the quarter also: a frictionless push ends on the blade), with the play in where the tool may be set down:")
    held, gath, play = {}, {}, {}
    for name, mk, shape, tip in trials:
        pos, hit = place(lambda s0, y0, mk=mk: to_shin(mk(s0, y0)), obst)
        Cv = gather_window(shape)
        if shape[0] == "disc" and len(Cv):                                  # for the coin: keep only where the 2-D push ends on the blade
            Cv = Cv[[push_disc(c, shape[1])[2] for c in Cv]]
        gath[name] = Cv
        play[name] = math.sqrt(len(Cv) * 0.25) / 2
        gtxt = f"gather yes, play about +-{play[name]:.1f} mm" if len(Cv) else "gather NO, too big for the sweep"
        if pos is None:
            print(f"  {name:46s} tray NO, it meets {', '.join(hit)}; {gtxt}")
            continue
        a = close_on([mk(*pos)], 0.0, a_empty)
        held[name] = (pos, a)
        note = f" ({pos[0] - (PS - WOFF):.0f} mm off the end wall: {', '.join(hit)} in the way)" if pos[0] - (PS - WOFF) > 1.0 else ""
        ttxt = f"; as a plain block it tips over at {math.degrees(math.atan(tip[0] / tip[1])):.0f} deg of tray slope (slope is {THETA:.0f} with the shin upright)" if tip else ""
        print(f"  {name:46s} tray yes, gate closes to {a:.0f} deg{note}; {gtxt}{ttxt}")
    # ------------------------------------------------------------ coin and pill together, for the pictures
    (cs0, cy0), _ = place(lambda s0, y0: to_shin(coin_b(s0 + QUARTER[0] / 2, y0 + QUARTER[0] / 2, BT)), obst)
    coin_h_b = coin_b(cs0 + QUARTER[0] / 2, cy0 + QUARTER[0] / 2, BT)
    (ps0, py0), _ = place(lambda s0, y0: to_shin(pill_b(s0 + PILL[1] / 2, y0 + PILL[0] / 2, BT, "y")), obst + [("coin", to_shin(coin_h_b))])
    pill_h_b = pill_b(ps0 + PILL[1] / 2, py0 + PILL[0] / 2, BT, "y")
    a_hold = close_on([coin_h_b, pill_h_b], 0.0, a_empty)
    print(f"quarter and pill together: gate closes to {a_hold:.0f} deg; quarter centre {cs0 + QUARTER[0] / 2 - PS:.1f}, {cy0 + QUARTER[0] / 2 - PY:.1f} from the pivot")
    # on the floor in front of the mouth, wiper open (blade frame, n = 0 is the floor in the pick-up pose)
    Cq = gath["quarter, flat"]
    cq_ = Cq.mean(0) if len(Cq) else np.array([18.0, -16.0])
    cf = (PS + cq_[0], PY + cq_[1])
    Cp = gather_window(("rect", PILL[0] + 0.5, PILL[1] + 0.5))               # pill drawn lying along the leading edge
    Cp = Cp[np.linalg.norm(Cp - cq_, axis=1) > QUARTER[0] / 2 + PILL[0] / 2 + 1.0] if len(Cp) else Cp
    Cp = Cp[np.abs(Cp[:, 1] - (YE - 0.3 - PILL[1] / 2 - 1.5)) < 1.0] if len(Cp) else Cp
    pp_ = Cp[np.argmax(Cp[:, 0])] - np.array([1.0, 0.0]) if len(Cp) else np.array([30.0, -3.5])
    pf = (PS + pp_[0], PY + pp_[1])
    coin_f_b, pill_f_b = coin_b(cf[0], cf[1], 0.0), pill_b(pf[0], pf[1], 0.0, "s")
    in_sector = all(vol(o, p) < 0.01 for o in (coin_f_b, pill_f_b) for p in (finger_b(OPEN), lip_b(OPEN), blade_b(0.0))) and vol(coin_f_b, pill_f_b) < 0.01
    track, a_trap, on_blade = push_disc(cq_, QUARTER[0] / 2)
    on = track[track[:, 2] - QUARTER[0] / 2 >= YE]
    print(f"gather sector in front of the leading edge: {-OPEN:.0f} deg, lip {T_LIP} mm ahead of the radial line, {RW - HOOK:.1f} mm to the hook; mouth (hub to rim) {RT - HUB_R:.1f} mm; "
          f"quarter and pill as drawn are inside it and clear of wiper, blade and each other: {in_sector}")
    print(f"  2-D push of the quarter by a frictionless wiper from its drawn place: wholly over the leading edge at wiper {on[0][0] if len(on) else float('nan'):.0f} deg, "
          f"ends {track[-1][1]:.1f}, {track[-1][2]:.1f} from the pivot, trapped at {a_trap:.0f} deg, on the blade: {on_blade}")
    # ------------------------------------------------------------ all solids
    s = dict(fixed, s_blade_flat=blade_flat, s_blade_free=blade_free, coin_held=to_shin(coin_h_b), pill_held=to_shin(pill_h_b),
             coin_floor=to_shin(coin_f_b), pill_floor=to_shin(pill_f_b))
    poses = dict(stow=STOW, open=OPEN, hold=a_hold)
    for k, a in poses.items():
        s[f"s_finger_{k}"], s[f"s_lip_{k}"] = F(a), Lp(a)
    # ------------------------------------------------------------ clashes inside the tool and with the shin
    bad = []
    hard = ("s_holder", "s_servo", "s_blade_flat", "s_blade_free", "shin", "rail_shin", "boot", "foot")
    for i, a in enumerate(hard):
        for b in hard[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}, {"shin", "foot"}, {"s_blade_flat", "s_blade_free"}):
                continue
            if vol(s[a], s[b]) > 0.3:
                bad.append((a, b, round(vol(s[a], s[b]), 1)))
    for ang in range(int(OPEN), int(a_empty) + 1, 3):
        f, l = F(ang), Lp(ang)
        for b in hard:
            if vol(f, s[b]) > 0.3:
                bad.append((f"finger at {ang}", b, round(vol(f, s[b]), 1)))
            if b not in ("s_blade_flat", "s_blade_free") and vol(l, s[b]) > 0.3:
                bad.append((f"lip at {ang}", b, round(vol(l, s[b]), 1)))
    print("clashes, tool and shin:", bad if bad else f"none; wiper checked every 3 deg from {OPEN:.0f} to {a_empty:.0f}")
    # ------------------------------------------------------------ the leg in the pick-up pose and lifted
    LIFT = 25.0
    legfix = dict(hip=cc.servo_hip(), knee=cc.servo_side(cc.COXA, cc.KZ), coxa=cc.coxa())
    legfix["horn_hip"], legfix["horn_knee"], horn_foot = cc.horns()
    tool_open = ("s_holder", "s_servo", "s_blade_flat", "s_finger_open", "s_lip_open")
    for label, tuck, up in (("standing, shin upright", 0.0, 0.0), (f"pick-up, shin tucked {THETA:.0f}", THETA, 0.0), (f"lifted {LIFT:.0f}, shin upright", 0.0, LIFT)):
        a2, xa, za = pose(tuck, up)
        moved = {n: shin_posed(s[n], tuck, up) for n in ("shin", "foot", "boot") + tool_open + ("s_finger_stow",)}
        lk = link_posed(tuck, up)
        hits = [(a, b) for a, sa in moved.items() for b, sb in legfix.items() if vol(sa, sb) > 0.3]
        hits += [(a, "link") for a, sa in moved.items() if a.startswith("s_") and vol(sa, lk) > 0.3]
        d, da, db = min((gap(moved[a], legfix[b]), a, b) for a in ("shin", "s_holder", "s_servo") for b in ("coxa", "knee"))
        print(f"leg pose '{label}': link {a2:+.1f} deg, ankle x {xa:.1f}, {za - FLOOR:.1f} above the floor, foot tip x {xa - (cc.TIB - RB) * math.sin(math.radians(tuck)):.1f}; "
              f"clashes with hip bracket, knee servo, link: {hits if hits else 'none'}; nearest gap {d:.1f} mm ({da} to {db})")
    a2p, xap, zap = pose(THETA)
    print(f"to put the blade down: tuck the foot {(cc.TIB - RB) * ST:.1f} mm inward ({THETA:.0f} deg at the ankle) and lower the ankle {ZA - zap:.1f} mm; "
          f"foot tip and blade land together. Tray then {xap - (cc.TIB - RB) * ST + PS - WOFF:.0f} to {xap - (cc.TIB - RB) * ST + PS + RT:.0f} mm out from the hip axis")
    # ------------------------------------------------------------ numbers
    V = {n: mesh(sol) for n, sol in s.items()}
    stowed = ("s_holder", "s_servo", "s_blade_free", "s_finger_stow", "s_lip_stow")
    print("lowest point of the tool above the floor, foot on the floor, wiper parked (shin tilt: + = foot tucked inward):")
    for tuck in (-20, -10, 0, 10, 20, 30, THETA):
        M, _ = pose_mats(tuck)
        lows = {n: low(V[n][0], M) for n in stowed}
        k = min(lows, key=lows.get)
        print(f"  shin {tuck:+4.0f} deg: {lows[k]:5.1f} mm ({k[2:]})" + ("   <- free blade droops below the foot's plane by its rake; pressed flat it is 0.0" if tuck == THETA else ""))
    Mp, _ = pose_mats(THETA)
    print(f"  in the pick-up pose with the blade pressed flat: blade {low(V['s_blade_flat'][0], Mp):.2f}, holder {low(V['s_holder'][0], Mp):.2f}, "
          f"wiper lip {low(V['s_lip_open'][0], Mp):.2f}, wiper {low(V['s_finger_open'][0], Mp):.2f}, servo {low(V['s_servo'][0], Mp):.2f} mm above the floor")
    asm = s["s_holder"].union(s["s_servo"]).union(s["s_blade_free"]).union(s["s_finger_stow"]).union(s["s_lip_stow"])
    bb = asm.val().BoundingBox()
    print(f"tool folded (wiper parked on the tray): {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm; reaches {bb.xmax - (XA + COL):.0f} mm out from the shin's face, "
          f"{-bb.ymin:.0f} mm to the mouth side and {bb.ymax:.0f} mm to the other side of the shin's centre; top {bb.zmax - FLOOR:.0f} mm above the floor")
    bo = s["s_holder"].union(s["s_servo"]).union(s["s_blade_flat"]).union(s["s_finger_open"]).val().BoundingBox()
    print(f"with the wiper wide open it is {bo.ylen:.0f} mm along y")
    vh, vf = s["s_holder"].val().Volume() / 1000, s["s_finger_stow"].val().Volume() / 1000
    vb, vl = s["s_blade_flat"].val().Volume() / 1000, s["s_lip_stow"].val().Volume() / 1000
    g_print = (vh + vf) * 1.01
    grams = g_print + vb * RHO_STEEL + vl * 1.2 + SERVO_G + 3.0
    print(f"holder {vh * 1.01:.1f} g, finger {vf * 1.01:.1f} g nylon (2 printed parts, {g_print:.1f} g); blade {vb * RHO_STEEL:.1f} g steel; lip {vl * 1.2:.1f} g; "
          f"servo {SERVO_G} g; about {grams:.0f} g with 3 g of screws. 1 servo.")
    Lc, wid = RT + WOFF, 38.0
    k_tip = 3 * E_STEEL * (wid * BT ** 3 / 12) / Lc ** 3
    droop = Lc * math.sin(math.radians(RAKE))
    print(f"blade: {BT} mm 301 stainless spring sheet (ASSUMED half hard, so the one fold does not crack), leading edge {RT - 6.5:.1f} mm long and {BT} mm thick, "
          f"stoned to a bevel on top; free length {Lc:.1f} mm from the fold: {k_tip:.2f} N/mm at the far end, droop {droop:.2f} mm, "
          f"about {k_tip * droop:.2f} N to press it flat, {3 * E_STEEL * BT * droop / (2 * Lc ** 2):.0f} MPa at the fold")
    print(f"  thinnest object it should take: about 1 mm (ASSUMED, four times the edge; NOT tested). Hard part of the wiper passes {0.8:.1f} mm above the floor, "
          f"the rubber lip touches it; a quarter is {QUARTER[1]} mm thick")
    print(f"tray: quarter disc of {RT:.0f} mm radius plus a {WOFF:.1f} mm strip inboard of the pivot, {RT + WOFF:.1f} mm along the leading edge side, "
          f"{RT - T_LIP:.1f} mm deep behind the shut gate; headroom {NCUT - BT:.1f} mm under the rail clamp, open above elsewhere; end wall {WALL_H:.1f}, rim {CHK_H:.1f}, wiper {FING_H:.1f} mm high")
    print(f"tray slope down towards the end wall: {THETA:.0f} deg with the shin upright, {THETA:.0f} minus the tuck otherwise, so it only goes level in the pick-up pose itself")
    if "check" in sys.argv:
        raise SystemExit
    # ------------------------------------------------------------ files
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, sol in (("holder", s["s_holder"]), ("finger", finger_b(0.0)), ("blade_sheet_not_printed", blade_b(0.0))):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"scoop_finger_{n}.step"))
    legsol = dict(legfix, link=cc.link(), horn_foot=horn_foot)
    files = {}
    for name, sol in list(s.items()) + list(legsol.items()):
        Vn, Fn = V[name] if name in V else mesh(sol)
        files[name] = os.path.join(TMP, f"sf_{name}.ply")
        lc.write_flat(files[name], Vn, Fn)
    RED, STEEL = "#c8372d", "#8f99a6"
    COL_ = dict(cc.COLOURS, s_servo="#2f5fc0", s_holder="#f2c230", s_blade_flat=STEEL, s_blade_free=STEEL, coin_held=RED, pill_held=RED, coin_floor=RED, pill_floor=RED)
    for k in poses:
        COL_[f"s_finger_{k}"], COL_[f"s_lip_{k}"] = "#e9e4d8", "#141416"
    lc.ROUGH.update(s_blade_flat=0.2, s_blade_free=0.2, coin_held=0.2, pill_held=0.2, coin_floor=0.2, pill_floor=0.2, **{f"s_lip_{k}": 0.5 for k in poses})

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

    def world(M, sb, yb, nb):        # blade-frame point -> picture coordinates for a pose
        p = np.array([TX + sb * CT - nb * ST, yb, TZ + sb * ST + nb * CT, 1.0])
        return tuple((M @ p)[:3])

    def leg(tuck, up, tool):
        Ms, Ml = pose_mats(tuck, up)
        items = [(n, None) for n in ("hip", "horn_hip", "coxa", "knee", "horn_knee")] + [("link", Ml)]
        return items + [(n, Ms) for n in ("foot", "horn_foot", "shin", "rail_shin", "boot") + tuple(tool)], Ms

    it1, M1 = leg(0.0, 0.0, stowed)
    t = (62, -8, -10)
    p1 = lc.shot("sf_1.png", files, it1, cam=at(t, (0.30, -0.78, 0.55), 540), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    it2, M2 = leg(THETA, 0.0, tool_open + ("coin_floor", "pill_floor"))
    t = world(M2, PS + 13, PY + 0, 12)
    p2 = lc.shot("sf_2.png", files, it2, cam=at(t, (0.50, -0.62, 0.60), 390), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    it3, M3 = leg(0.0, LIFT, ("s_holder", "s_servo", "s_blade_free", "s_finger_hold", "s_lip_hold", "coin_held", "pill_held"))
    t = world(M3, PS + 12, PY + 14, 4)
    p3 = lc.shot("sf_3.png", files, it3, cam=at(t, (0.34, -0.30, 0.89), 400), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    nv, sv = np.array([-ST, 0, CT]), np.array([CT, 0, ST])
    off = lambda a, b, c: tuple(a * sv + np.array([0, b, 0]) + c * nv + np.array([44.0, -4.0, -30.0]))
    apart = [(n, None) for n in ("foot", "horn_foot", "shin", "rail_shin", "boot")] + [("s_holder", off(0, 0, 0)), ("s_servo", off(0, 0, 34)),
             ("s_finger_open", off(4, -22, -2)), ("s_lip_open", off(4, -22, -2 - 9)), ("s_blade_free", off(34, 4, -20))]
    t = (XA + 50, -20, FLOOR + 10)
    p4 = lc.shot("sf_4.png", files, apart, cam=at(t, (0.42, -0.68, 0.60), 540), target=t, fov=24, colours=COL_, floor=FLOOR - 62, spp=spp)
    low0 = min(low(V[n][0]) for n in stowed)
    lc.sheet(os.path.join(HERE, "gripper_scoop_finger.png"), "Variant: scoop and finger. A dustpan blade that lies on the floor and one wiper finger",
             [f"A {BT} mm spring-steel blade is fixed to the shin at {THETA:.0f} deg. Tuck the foot {(cc.TIB - RB) * ST:.0f} mm under the body and it lies flat on the floor; one micro servo wipes things onto it. About {grams:.0f} g.",
              f"Shin upright: {low0:.0f} mm above the floor, {bb.xmax - (XA + COL):.0f} mm out from the shin. Takes a quarter (set down within +-{play['quarter, flat']:.1f} mm) and a pill (+-{play['pill, lying']:.0f} mm); a 2 x 4 brick and an earbud-size capsule are too big for the sweep. Not tested."],
             [(p1, "On the leg, wiper parked on the tray\nNothing folds: with the shin upright the blade slopes up and away from the floor."),
              (p2, f"Blade on the floor, wiper open\nShin tucked {THETA:.0f} deg. The wiper turns flat over floor and blade and pushes the coin and pill over the edge."),
              (p3, f"Leg lifted, wiper closed to {a_hold:.0f} deg\nThe tray now slopes {THETA:.0f} deg down to its end wall; the wiper is the gate, the rim closes the back."),
              (p4, "Pulled apart\nMicro servo, holder that slides up the shin rail, wiper with rubber lip, folded blade.")],
             [("holder", COL_["s_holder"]), ("micro servo", COL_["s_servo"]), ("wiper finger", COL_["s_finger_stow"]), ("rubber: lip, foot tip", COL_["s_lip_stow"]),
              ("spring-steel blade", STEEL), ("foot piece", COL_["shin"]), ("sample objects", RED)], cols=2)
    print("sheet written")
