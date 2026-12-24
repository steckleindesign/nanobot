"""Round-4 design "r4_side_holsters" (2026-12-23): A TOOL BELT ON THE CHASSIS SIDES, basket alone on the lid. CONCEPT FOR
REVIEW ONLY, nothing is fitted or ordered.

The idea: the quick-change foot of round 3 (../stack_leg_toolfoot), with its spare tools hanging in holsters on the tub's
side walls between the front and rear hips. The front leg swings its hip back to 160 deg and changes tools by itself.

Why it can push straight enough now. A leg with three joints can keep its shin's direction only if the ankle undoes what the
knee does; every point of the shin then moves on a circle with the THIGH's length as radius. The circle runs along the
socket's axis only where the shin is square to the thigh, so both holster loops are drawn for that pose (their tilt equals the
thigh angle). What is left over 15 mm is a 2.0 mm sideways bow, the same every time, always towards the hip, without any
turn. So the plug is made to that bow: its outer face is curved on the thigh's radius, and so is the socket's outer wall.
Seated, the plug fits with 0.15 mm all round; on the way out the gap only grows. Thigh and shin joints stay as stock.

Swap, all hip, knee and ankle, no hand and no extra servo:
  hang up   leg at 146 deg, tool's groove level with the loop; the hip slides it 14 deg sideways into the two rails. The last
            5 mm push the socket's release pad up a ramp onto the CAM: the latch is open. Shin up along the arc, tool stays.
  fetch     bare socket down the arc onto the plug; the cam opens the latch as the leg pushes in. The hip slides out, the
            pad leaves the cam, the tooth snaps into the plug's notch, and only then is the tool out of the rails.
Drop and fetch differ only by the way out (up = leave the tool, sideways = take it). A cam that worked on the push-in alone
could not tell the two apart, so the sideways slide was added to the task's idea.

Printed parts: tub (stock + 4 holes), deck (stock), hip bracket and thigh (stock), shin (round 3, new cavity), walking tool,
gripper body + finger (baseline servo, finger, palm), brush holder, hook, holster (left and mirrored right), basket.

ASSUMED: everything the stock design and round 3 assume (servo dimensions and holes); board mass from ../r4_common.py;
printed PA12; the holster magnet, brush pad, hook end, pogo parts and leads are PLACEHOLDERS. Frames and angles as stock.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_side_holsters.py [spp] [check]
  -> r4_side_holsters.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "stack_leg_toolfoot"))
import r4_common as r4
import stack_leg_toolfoot as tf3     # round-3 quick-change foot; importing builds nothing
sk, cc, lc, lg = tf3.sk, tf3.cc, tf3.lc, tf3.lg
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, Rz, Tr, M_thigh, M_shin, mv, tf, vol, bb, boxed, hits, sweep, extent, XK, KZ, FEM,
                                 PY1, XH, YH, XE, XO, NX, YW, YG, ZF0, DZ0, DZ1, BZ, B2Z, SPLAY, LEGS, ROBOT_KG, RATED, NYLON, OFF, L, W, HY, RAIL_D)
TMP, SLUG, PRE = lc.TMP, "r4_side_holsters", "rsh"
MZ, LE, PLUG, CL, SQ, PTOP = tf3.MZ, tf3.LE, tf3.PLUG, tf3.CL, tf3.SQ, tf3.PTOP

# ---- what changes against stack_leg_toolfoot ----
COL_T, NECK_T, FLG_T = 2.5, 4.0, 2.0                 # tool head from the socket down: collar, groove for the holster rails, flange
STACK = COL_T + NECK_T + FLG_T
NK = 5.5                                             # half width of the square neck in the groove
TIB = -MZ + STACK + 17.0                             # ankle axis -> floor with the walking tip
PROUD = 1.6                                          # release pad proud of the sleeve
A0, PSI0 = 0.0, 90.0                                 # drawn stance: thigh level, shin plumb
tf3.COLLAR, tf3.TIB, tf3.PROUD, tf3.A0, tf3.PSI0 = STACK, TIB, PROUD, A0, PSI0
tf3.GR = dict(SX0=19.0, XP=25.0, ZP=-TIB + 30.0)
FLOOR = KZ - TIB
XA0 = XK + FEM
G0, G1 = MZ - COL_T - NECK_T, MZ - COL_T             # groove, bottom and top
CAMX = -SQ - 0.15                                    # cam face: 0.15 off the sleeve, so the pad goes in PROUD - 0.15
GAP = 0.3                                            # rail to neck, each side

def relief(h):                       # how far the socket has moved towards the hip when it is h above its seat
    return FEM - math.sqrt(FEM * FEM - h * h) if h > 0 else 0.0

# ---------------------------------------------------------------- the curved plug and socket
def curved(g, z1, lead=0.0):
    """Keyed square from the mouth up, its outer (+x) face following the arc of the thigh; g = growth per side."""
    pts = tf3.plug_outline(g)
    w, z = None, MZ - 0.5
    hs = [-0.5] + list(np.linspace(0, z1 - MZ, 9))
    for i, h in enumerate(hs):
        r = relief(h)
        p = [(x - (r if x > 0 else 0.0), y) for x, y in pts]
        p = [(float(a), float(b)) for a, b in p]
        w = (cq.Workplane("XY").workplane(offset=MZ + h) if w is None else w.workplane(offset=h - hs[i - 1])).polyline(p).close()
    return w.loft(ruled=True)

def plug(powered=False):
    p = curved(0.0, PTOP)
    # lead-in: 1.2 x 3 mm slopes on the three straight sides of the tip, 0.8 on the curved one
    t, c, k = PTOP, 1.2, 3.0
    p = p.cut(tf3.wedge_y([(-5.1, t - k), (-5 + c, t + 0.01), (-5.1, t + 0.01)], -6, 6))
    xt = 5 - relief(LE)
    p = p.cut(tf3.wedge_y([(xt + 0.6, t - k), (xt - 0.8, t + 0.01), (xt + 0.6, t + 0.01)], -6, 6))
    for s in (1, -1):
        p = p.cut(cq.Workplane("YZ").polyline([(s * 5.1, t - k), (s * (5 - c), t + 0.01), (s * 5.1, t + 0.01)]).close().extrude(14).translate((-7, 0, 0)))
    x0, x1, hw, z0, z1 = tf3.NOTCH
    p = p.cut(box(x0, x1, -hw, hw, z0, z1))
    if powered:
        p = p.cut(box(-1.7, 1.7, -3.4, 3.4, PTOP - 1.2, PTOP + 1)).cut(box(-0.9, 0.9, -2.2, 2.2, MZ - STACK - 1, PTOP))
    return p

def head(below=True):                # collar, neck and flange: what the holster holds
    h = rbox(-SQ, 10.0, -SQ, SQ, G1, MZ, 2.0).union(rbox(-NK, NK, -NK, NK, G0 - 0.1, G1 + 0.1, 1.0))
    h = h.union(rbox(-SQ, SQ, -SQ, SQ, MZ - STACK, G0, 2.0))
    r0, r1, d = tf3.RING
    return h.cut(zc(0, 0, r1, MZ - d, MZ + 1).cut(zc(0, 0, r0, MZ - d - 1, MZ + 2)))

tf3.plug, tf3.collar = plug, head    # the round-3 tool functions now build on this plug and head

def t_grip():                        # gripper body: arm at collar height, so the outer holster rail passes under it
    sx0, xp, zp = tf3.GR["SX0"], tf3.GR["XP"], tf3.GR["ZP"]
    ye = lg.mH / 2 - lg.mED - lg.mET - 0.3
    g = plug(True).union(head()).union(box(9.0, sx0 - 0.3, -SQ, ye, G1, MZ))
    g = g.union(tf3.wedge_y([(10.6, MZ - 0.1), (sx0 - 0.4, MZ - 0.1), (sx0 - 0.4, MZ + 7.0)], -8.5, -6.0))      # ribs over the arm
    g = g.union(tf3.wedge_y([(10.6, MZ - 0.1), (sx0 - 0.4, MZ - 0.1), (sx0 - 0.4, MZ + 7.0)], ye - 2.5, ye))
    g = g.union(zc(0, 0, 5.5, -TIB + 6.0, MZ - STACK + 0.1))
    ztop = zp + lg.mL - lg.mOFF + lg.mEO + 1.0
    zlow = zp - lg.mOFF - lg.mEO - 1.0
    g = g.union(box(16.2, sx0 - 0.3, -SQ, ye, zlow, ztop))
    zc_ = zp - lg.mOFF + lg.mL / 2
    for z0, z1, zh in ((zlow, zp - lg.mOFF - 0.3, zc_ - lg.mHOLE / 2), (zp + lg.mL - lg.mOFF + 0.3, ztop, zc_ + lg.mHOLE / 2)):
        g = g.union(box(16.2, sx0 + lg.mW, 2.5, ye, z0, z1)).cut(yc(xp, zh, 1.15, 1.5, ye + 1))
    return g.cut(box(-0.9, 0.9, -2.2, 2.2, MZ - STACK - 1, MZ))

def pads():
    return box(-1.6, 1.6, -3.2, 3.2, PTOP - 1.2, PTOP - 0.1)

def shin():
    s = tf3.shin()
    fill = tf3.prism_z(tf3.plug_outline(CL + 0.05), MZ, MZ + LE - 0.01).intersect(box(0, 9, -9, 9, MZ, MZ + LE)).cut(curved(CL, MZ + LE))
    s = s.union(fill)
    s = s.cut(tf3.wedge_y([(-SQ - PROUD - 0.1, MZ - 0.1), (-SQ + 0.1, MZ - 0.1), (-SQ - PROUD - 0.1, MZ + 1.6)], -3, 3))   # pad rides onto the cam from above
    m = cq.Workplane("XY").workplane(offset=MZ - 0.01).rect(12.3, 12.3).workplane(offset=1.0).rect(10.3, 10.3).loft()       # 1 mm chamfer round the mouth
    return s.cut(m.cut(box(-9, -5.1, -2.6, 2.6, MZ - 1, MZ + 2)))

def tongue_zone():                   # the moving part of the latch, taken out for the rigid fit check
    return box(-SQ - 3, -3.0, -3.2, 3.2, MZ - 1, MZ + LE)

# ---------------------------------------------------------------- kinematics
def seat(alpha):                     # docked: shin square to the thigh
    return M_shin(alpha, 90.0)

def dock_pose(alpha, d):             # socket d mm above its seat along the plug, shin direction held
    a = alpha + math.degrees(math.asin(d / FEM))
    return a, 90.0 + (a - alpha)

def leg_M(theta, alpha, psi):
    return sk.leg_mats(theta, alpha, psi)

def ik(foot, lean_bias=1):
    """Front-left-type leg: angles that put the walking tip at a chassis point (mirror the point first)."""
    dx, dy = foot[0] - XH, foot[1] - YH
    th = math.degrees(math.atan2(dy, dx))
    u, v = math.hypot(dx, dy) - XK, foot[2] - KZ
    D = math.hypot(u, v)
    c_ = (FEM ** 2 + TIB ** 2 - D ** 2) / (2 * FEM * TIB)
    if abs(c_) > 1:
        return None
    psi = 180.0 - math.degrees(math.acos(c_))
    k = math.degrees(math.acos((FEM ** 2 + D ** 2 - TIB ** 2) / (2 * FEM * D)))
    return th, math.degrees(math.atan2(v, u)) + k, psi

# ---------------------------------------------------------------- side holsters ("tool belt"), one print per side
TH_D = 160.0                         # hip angle at the holster (the hip's clear range ends about 165)
LOOPS = dict(A=16.0, B=53.0)         # thigh angle when seated in the low loop (small tools) and the high loop (any tool)
TIP = 9.0                            # the rails stick out this far past the neck's centre, towards the leg's way in
BP0, BP1 = 9.2, 12.7                 # back plate, y in the docked leg's frame

def revolve_leg(pts, t0, t1):        # outline in the leg's plane (r, z) turned about the hip axis from t0 to t1 degrees
    s = cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in pts]).close().revolve(t1 - t0, (0, 0, 0), (0, 1, 0))
    if s.val().Center().y < 0:
        s = s.mirror("XZ")
    return s.rotate((0, 0, 0), (0, 0, 1), t0)

def in_plane(alpha, pts):            # shin-frame (x, z) at y = 0 -> the leg's plane
    M = seat(alpha)
    return [tuple((M @ np.array([x, 0, z, 1.0]))[[0, 2]]) for x, z in pts]

XI0, XI1, XO1 = -14.4, -10.8, 14.6   # inner rail body; outer rail's far face
def rail_in(h=5.0):
    return [(XI0, G0 - 3.0), (XI1, G0 - 3.0), (XI1, G0 + 0.3), (-NK - GAP, G0 + 0.3), (-NK - GAP, G1 - 0.3), (XI1, G1 - 0.3), (XI1, MZ + h), (XI0, MZ + h)]
def rail_out():
    return [(NK + GAP, G0 + 0.3), (NK + GAP, G1 - 0.3), (XO1, G1 - 0.3), (XO1, G0 - 3.0), (10.8, G0 - 3.0), (10.8, G0 + 0.3)]

def loop(alpha):
    """One holster loop in the docked leg's frame: two rails in the tool's groove, back stop, latch cam."""
    r0 = (seat(alpha) @ np.array([0, 0, G0, 1.0]))[0]
    a0, a1 = -math.degrees(TIP / r0), math.degrees((BP0 + 1.5) / r0)
    s = revolve_leg(in_plane(alpha, rail_in()), a0, a1).union(revolve_leg(in_plane(alpha, rail_out()), a0, a1))
    M = seat(alpha)
    s = s.union(tf(box(-NK - 1.5, NK + 1.5, NK + 0.3, BP0 + 0.5, G0 + 0.3, G1 - 0.3), M))                  # back stop against the neck
    cam = tf3.wedge_y([(XI1 - 0.5, MZ + 0.3), (CAMX, MZ + 0.3), (CAMX - 0.05, MZ + 2.8), (XI1 + 0.4, MZ + 4.6), (XI1 - 0.5, MZ + 4.6)], -7.5, 3.0)
    cam = cam.cut(cq.Workplane("XY").polyline([(CAMX + 0.01, -2.4), (XI1 + 0.4, -7.6), (CAMX + 3, -7.6), (CAMX + 3, -2.4)]).close().extrude(20).translate((0, 0, MZ - 5)))
    return s.union(tf(cam, M))

def magnet(alpha):                   # bought, PLACEHOLDER: 6 x 2 mm magnet in the back stop, pulls the neck's steel disc home
    return tf(yc(0, (G0 + G1) / 2, 1.6, NK + 0.3, BP0 + 2.0), seat(alpha))

def holster():
    """Left side, chassis frame: both loops on one upright plate in the leg's plane, two shelves to the tub's side wall."""
    H = Tr(XH, YH, 0) @ Rz(TH_D)
    s = loop(LOOPS["A"]).union(loop(LOOPS["B"]))
    P = [np.array(in_plane(LOOPS[k], [(XI0, G0 - 3.0), (XI0, MZ + (5.0 if k == "A" else 2.0)), (XO1, G1 - 0.3), (XO1, G0 - 3.0)])) for k in "AB"]
    from scipy.spatial import ConvexHull
    Q = np.vstack(P)
    plate = tf3.wedge_y([tuple(Q[i]) for i in ConvexHull(Q).vertices], BP0, BP1)
    for d in (0, 5, 10):                                                    # room for the shin's fork when the leg is at the low loop
        plate = plate.cut(tf(box(-9, 9, 0, 24, -40, -15), M_shin(*dock_pose(LOOPS["A"], d))))
    s = tf(s.union(plate), H)
    # shelves
    c = lambda r: (H @ np.array([r, BP1 - 0.5, 0, 1.0]))[:2]
    for z, ra, rb, xa, xb in ((Q[:, 1].min() + 0.6, 71.0, 88.0, -4.5 - 1.0, -34.0), (24.0, 80.0, 97.0, -5.5, -34.0)):
        pa, pb = c(ra), c(rb)
        s = s.union(tf3.prism_z([pa, pb, (xb, YW + 0.2), (xa, YW + 0.2)], z, z + 3.0))
    z0 = Q[:, 1].min() + 0.6
    w = box(-36.0, -5.0, YW + 0.2, YW + 3.2, z0, 31.0).cut(rbox(-32.0, -9.0, YW - 1, YW + 5, z0 + 6.0, 21.0, 3.0, "|Y"))   # wall plate, open at the connector window
    for x in WSCREW:                                                       # two M3 at the top, nut pocket on the outside
        w = w.cut(yc(x, 27.5, 1.7, YW - 1, YW + 5)).cut(cq.Workplane("XZ").polygon(6, 6.6).extrude(-2.2).translate((x, YW + 1.2, 27.5)))
    for x in (-30.0, -14.0):                                               # two hooks over the lower edge of the tub's connector window
        w = w.union(box(x, x + 5, YW - 4.4, YW + 1.0, 3.3, 5.8)).union(box(x, x + 5, YW - 4.4, YW - 2.7, 1.4, 5.8)).union(box(x, x + 5, YW + 0.2, YW + 3.2, z0, 7.0))
    return s.union(w)

WSCREW = (-33.0, -9.0)
def tub():                           # stock tub plus two 3.4 mm holes per side wall for the holsters
    t = sk.tub()
    for x in WSCREW:
        t = t.cut(yc(x, 27.5, 1.7, YW - 4, YW + 1)).cut(yc(x, 27.5, 1.7, -YW - 1, -YW + 4))
    return t

# ---------------------------------------------------------------- basket
BXL, BYL, BITE, WALL = 57.0, 32.5, 36.0, 1.6
BZ0, BZR = DZ1 + 0.1, 74.0           # floor's underside, rim
def basket_plan(g):                  # outline shrunk by g
    s = box(-BXL + g, BXL - g, -BYL + g, BYL - g, 0, 1)
    for sx in (1, -1):
        for sy in (1, -1):
            s = s.cut(zc(sx * XH, sy * YH, BITE + g, -1, 2))
            a, off = math.radians(180.0 - TH_D), PY1 + 3.2 + g             # room for the thigh when the leg is at the holster
            H = np.array([XH, YH]) + off * np.array([-math.sin(a), -math.cos(a)])
            e = np.array([-math.cos(a), math.sin(a)])
            q = [H - 30 * e, H + 90 * e, H + 90 * e + [60, 60], H - 30 * e + [60, 60]]
            s = s.cut(tf3.prism_z([(sx * p[0], sy * p[1]) for p in q], -1, 2))
    try:
        return s.edges("|Z").fillet(3.4 - g)
    except Exception:
        return s.edges("|Z").fillet(1.0)

def slab(g, z0, z1):
    f = basket_plan(g).faces("<Z").val()
    return cq.Workplane(obj=cq.Solid.extrudeLinear(f.outerWire(), [], cq.Vector(0, 0, z1 - z0)).moved(cq.Location(cq.Vector(0, 0, z0))))

def basket():
    b = slab(0, BZ0, BZR).cut(slab(WALL, BZ0 + 1.6, BZR + 1))
    b = b.union(slab(-1.2, BZR - 3.0, BZR).cut(slab(WALL, BZR - 4, BZR + 1)))                                 # rolled rim
    for x in np.arange(-22.5, 22.6, 9.0):                                                                   # slats: 4 mm slots, no brick gets out
        b = b.cut(rbox(x - 2, x + 2, -60, 60, BZ0 + 8, BZR - 8, 1.9, "|Y"))
    b = b.cut(rbox(-70, 70, -2, 2, BZ0 + 8, BZR - 8, 1.9, "|X"))
    return b.union(rbox(-39.6, 39.6, -21.6, 21.6, DZ0 + 0.6, BZ0 + 0.1, 4.6).cut(rbox(-37.6, 37.6, -19.6, 19.6, DZ0, BZ0 + 0.05, 3.0)))   # ring that drops into the lid window

def basket_ml():
    return slab(WALL, BZ0 + 1.6, BZR).val().Volume() / 1000.0

# ---------------------------------------------------------------- assembly
HOLD, OPENF = 0.0, 35.0              # finger angle on a brick (found in build), and how much further it opens to drop
W4, BARE = ("t_walk", "boot", "ring"), ("shin", "rail_shin", "pogo", "lead")
GRIPB = ("t_grip", "g_servo", "g_palm", "pads", "ring")
TOOLSET = dict(walk=W4, grip=GRIPB + ("g_finger", "g_fpad"), grip_hold=GRIPB + ("f_hold", "p_hold"), grip_open=GRIPB + ("f_open", "p_open"),
               pad=("t_pad", "pad", "ring"), hook=("t_hook", "ring"), bare=())
CHASSIS = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "holster", "magA", "magB", "holster_R", "magA_R", "magB_R", "basket")
PARK = {("front left", "A"): "pad", ("front right", "B"): "hook"}       # what hangs in the holsters when the robot walks with the gripper fitted front left
SGN = {n: np.diag([sx, sy, 1.0, 1.0]) for n, sx, sy in LEGS}
RUBBER = ("boot", "g_palm", "g_fpad", "p_hold", "p_open", "ring")
COLOURS = dict(tf3.COLOURS, holster="#74b356", holster_R="#74b356", magA="#c4c7cb", magB="#c4c7cb", magA_R="#c4c7cb", magB_R="#c4c7cb", basket="#f3efe4", f_hold="#e9e4d8", f_open="#e9e4d8",
               p_hold="#141416", p_open="#141416", brick_r="#cc1a12", brick_y="#f2b70f", brick_b="#1240bf", brick_held="#cc1a12", tub="#cfcbc2")
lc.ROUGH.update(brick_r=0.2, brick_y=0.2, brick_b=0.2, brick_held=0.2, p_hold=0.5, p_open=0.5, magA=0.15, magB=0.15)

def held_brick():                    # shin frame: LEGO 2x4 lying on the floor against the gripper's flat palm
    return r4.brick().rotate((0, 0, 0), (0, 0, 1), 90).translate((lg.PALM_X - cc.XA + 8.1, 0, -TIB))

def finger_on(obj, a=75):
    while a > -60 and vol(tf3.g_fpad(a - 1), obj) < 0.05 and vol(tf3.g_finger(a - 1), obj) < 0.05:
        a -= 1
    return a

def mesh(name, sol, files, info, pts):
    from scipy.spatial import ConvexHull
    vs, ts = sol.val().tessellate(0.03, 0.15)
    V = np.array([[v.x, v.y, v.z] for v in vs])
    files[name] = os.path.join(TMP, f"{PRE}_{name}.ply")
    lc.write_flat(files[name], V, np.array(ts))
    c_ = sol.val().Center()
    info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([c_.x, c_.y, c_.z, 1.0]))
    pts[name] = V[ConvexHull(V).vertices]

def build():
    held = held_brick()
    hold = finger_on(held)
    hol, H = holster(), Tr(XH, YH, 0) @ Rz(TH_D)
    mA, mB = (tf(magnet(LOOPS[k]), H) for k in "AB")
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=tf3.rail_shin(), pogo=tf3.pogo(), lead=tf3.lead(), t_walk=tf3.t_walk(), boot=tf3.boot(), ring=tf3.ring(),
             t_hook=tf3.t_hook(), t_pad=tf3.t_pad(), pad=tf3.pad(), t_grip=t_grip(), pads=pads(), g_servo=tf3.g_servo(), g_finger=tf3.g_finger(lg.STOW), g_fpad=tf3.g_fpad(lg.STOW),
             f_hold=tf3.g_finger(hold), p_hold=tf3.g_fpad(hold), f_open=tf3.g_finger(hold + OPENF), p_open=tf3.g_fpad(hold + OPENF), g_palm=tf3.g_palm(), brick_held=held,
             tub=tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(), basket=basket(),
             holster=hol, magA=mA, magB=mB, holster_R=hol.mirror("XZ"), magA_R=mA.mirror("XZ"), magB_R=mB.mirror("XZ"),
             shin_rigid=shin().cut(tongue_zone()), brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick())
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        mesh(n, sol, files, info, pts)
    return s, files, info, pts, hold

def leg_parts(pose, tool, extra=()):
    m = leg_M(*pose)
    out = [(n, m["fixed"]) for n in ("hip", "horn_hip")] + [(n, m["coxa"]) for n in ("coxa", "knee", "horn_knee")] + [(n, m["thigh"]) for n in ("link", "foot", "horn_foot")]
    return out + [(n, m["shin"]) for n in BARE + TOOLSET[tool] + tuple(extra)]

def scene(poses, tools, park=PARK, body=CHASSIS, extra=()):
    """Everything in the chassis frame. poses, tools: per leg name."""
    it = [(n, np.eye(4)) for n in body]
    for n in SGN:
        it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], tools[n], extra if n == "front left" else ())]
    for (leg, k), t in park.items():
        it += [(p, SGN[leg] @ leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for p in TOOLSET[t]]
    return it

STAND = {n: (SPLAY, A0, PSI0) for n in SGN}
FEET = {n: (SGN[n] @ leg_M(SPLAY, A0, PSI0)["shin"] @ np.array([0, 0, -TIB, 1.0]))[:3] for n in SGN}
def shifted(sx, sy):                 # leg poses with the feet left on the floor and the body moved by (sx, sy)
    out = {}
    for n in SGN:
        p = FEET[n] - np.array([sx, sy, 0.0])
        out[n] = ik((SGN[n] @ np.append(p, 1.0))[:3])
    return out

def grams(n, info):
    if n in ("hip", "knee", "foot"):
        return r4.SERVO_G
    if n == "g_servo":
        return r4.MICRO_G
    if n in ("board", "board2"):
        return r4.BOARDS_G / 2
    if n.startswith("brick"):
        return r4.MASS["brick"]
    if n.startswith("horn") or n in ("pads", "pogo", "lead", "ring", "pillars") or n.startswith("mag"):
        return 1.0 if n == "pillars" else 0.4
    return info[n][0] / 1000 * (1.15 if n in RUBBER else 0.1 if n == "pad" else NYLON)

def mass_com(items, info):
    return r4.com([(grams(n, info), (M @ info[n][3])[:3]) for n, M in items])

def solids(items, s):
    d = {}
    for i, (n, M) in enumerate(items):
        k = n if n not in d else f"{n}#{i}"
        d[k] = tf(s[n], M) if np.linalg.det(M[:3, :3]) > 0 else tf(s[n].mirror("XZ"), M @ np.diag([1.0, -1.0, 1.0, 1.0]))
    return boxed(d)

LEGG = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"))
def moving_hits(s, pose, tool, others, extra=()):
    """Front left leg in `pose` with `tool`, against `others` and its own non-neighbouring parts."""
    it = leg_parts(pose, tool, extra)
    g = {k: solids([x for x in it if x[0] in v], s) for k, v in LEGG.items()}
    g["shin"] = solids([("shin_rigid" if x[0] == "shin" else x[0], x[1]) for x in it if x[0] not in sum(LEGG.values(), ())], s)
    out = []
    for a, b in (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin")):
        out += hits(g[a], g[b])
    for k in ("coxa", "thigh", "shin"):
        out += hits(g[k], others)
    return out

def between(a, b, n):
    return [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in np.linspace(0, 1, n + 2)[1:-1]]

# ---------------------------------------------------------------- the two moves
SHIFT = (-22.0, -22.0)               # body shift towards the rear right leg for everything the front left leg does
DROP = (30.0, 104.0, -76.0)          # over the basket: shin level, palm facing down
def pick_path():
    b = shifted(*SHIFT)["front left"]
    f = (30.0, 0.0, 90.0)
    way = [("on the floor", f)] + [("lifting", p) for p in between(f, (30.0, 45.0, 90.0), 1)] + [("lifted", (30.0, 45.0, 90.0))]
    way += [("swinging out and up", p) for p in between((30.0, 45.0, 90.0), (30.0, 104.0, 0.0), 2)] + [("shin straight up", (30.0, 104.0, 0.0))]
    way += [("over the top", p) for p in between((30.0, 104.0, 0.0), DROP, 2)] + [("over the basket", DROP)]
    return b, way

def swap_path():
    """[(label, pose, tool on the leg, parked tools)] for: hang the gripper in the high loop, fetch the brush from the low loop."""
    aA, aB = LOOPS["A"], LOOPS["B"]
    P0 = {("front left", "A"): "pad", ("front right", "B"): "hook"}
    P1 = dict(P0); P1[("front left", "B")] = "grip"
    P2 = {("front left", "B"): "grip", ("front right", "B"): "hook"}
    st = shifted(*SHIFT)["front left"]
    out = TH_D - 14.0
    w = [("lift the foot", (st[0], 30.0, 90.0), "grip", P0)]
    w += [("swing back", p, "grip", P0) for p in between((st[0], 30.0, 90.0), (out, aB, 90.0), 3)]
    w += [("slide in", (t, aB, 90.0), "grip", P0) for t in np.arange(out, TH_D + 0.1, 2.0)]
    w += [("lift off", (TH_D,) + dock_pose(aB, d), "bare", P1) for d in range(0, 16)]
    w += [("cross over", p, "bare", P1) for p in ((TH_D,) + dock_pose(aB, 22), (TH_D, 66.0, 118.0), (TH_D, 54.0, 118.0))]
    w += [("push on", (TH_D,) + dock_pose(aA, d), "bare", P1) for d in (24, 20) + tuple(range(15, -1, -1))]
    w += [("slide out", (t, aA, 90.0), "pad", P2) for t in np.arange(TH_D, out - 0.1, -2.0)]
    w += [("swing forward", p, "pad", P2) for p in between((out, aA, 90.0), (st[0], 25.0, 90.0), 3)] + [("ready", (st[0], 25.0, 90.0), "pad", P2)]
    return w

# ---------------------------------------------------------------- analysis (cached between a check and a render of the same geometry)
def others_for(poses, park, s):
    it = [(n, np.eye(4)) for n in CHASSIS]
    for n in SGN:
        if n != "front left":
            it += [(p, SGN[n] @ M) for p, M in leg_parts(poses[n], "walk")]
    for (leg, k), t in park.items():
        it += [(p, SGN[leg] @ leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for p in TOOLSET[t]]
    return solids(it, s)

def fit_table(s, tool="t_walk", alpha=16.0):
    """Socket against a parked plug, 1 mm steps from the seat, run with solids: insertion() of r4_common (mm to go, sideways,
    tilt, twist), overlap of the rigid socket with the plug, and how far the socket may be off before it touches."""
    T0 = np.linalg.inv(seat(alpha))
    path = [M_shin(*dock_pose(alpha, d)) for d in range(0, 16)]
    rows = r4.insertion(path, seat(alpha))
    out = []
    for r, P in zip(rows, path):
        M = T0 @ P
        t = lambda dx, dy: vol(tf(s["shin_rigid"], Tr(dx, dy, 0) @ M), s[tool])
        def lim(ux, uy):
            k = 0.0
            while k < 2.95 and t(ux * (k + 0.05), uy * (k + 0.05)) < 0.02:
                k += 0.05
            return round(k, 2)
        out.append([round(float(v), 3) for v in r] + [round(t(0, 0), 3), lim(1, 0), lim(-1, 0), min(lim(0, 1), lim(0, -1))])
    return out

def fold(s, body, pts, info, krange, arange):
    """Smallest plan rectangle resting on the belly, legs alike, each in its own quarter (grid 5 x 6 x 6 deg, solid check)."""
    P = {g: np.vstack([pts[n] for n in tf3.GROUPS[g]]) for g in ("coxa", "thigh", "shin")}
    th = np.radians(np.arange(-5.0, 166.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    hx = max(max(abs(info[n][1][0]), abs(info[n][2][0])) for n in CHASSIS)
    hy = max(max(abs(info[n][1][1]), abs(info[n][2][1])) for n in CHASSIS)
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.1, 6.0):
        for ps in np.arange(arange[0], arange[1] + 0.1, 6.0):
            Q = np.vstack([P["coxa"], mv(M_thigh(al), P["thigh"]), mv(M_shin(al, ps), P["shin"])])
            if Q[:, 2].min() < ZF0:
                continue
            X, Y = XH + ct * Q[:, 0] - st * Q[:, 1], YH + st * Q[:, 0] + ct * Q[:, 1]
            for i in np.nonzero((X.min(1) >= 1) & (Y.min(1) >= 1))[0]:
                ln, wd = 2 * max(hx, X[i].max()), 2 * max(hy, Y[i].max())
                cands.append((round(ln * wd, -2), float(max(Q[:, 2].max(), BZR) - ZF0), len(cands), float(np.degrees(th[i])), float(al), float(ps), float(ln), float(wd)))
    cands.sort()
    for n, c_ in enumerate(cands[:500]):
        if not tf3.pose_hits(s, body, c_[3], c_[4], c_[5]):
            return dict(length=c_[6], width=c_[7], h=c_[1], theta=c_[3], alpha=c_[4], psi=c_[5], tried=n + 1)
    return None

def analyse(s, info, pts):
    R = dict(fit=fit_table(s))
    sh = shifted(*SHIFT)
    feet = [FEET[n][:2] - np.array(SHIFT) for n in SGN if n != "front left"]
    def margin(pose, tool, park, extra=()):
        t = dict.fromkeys(SGN, "walk"); t["front left"] = tool
        c_ = mass_com(scene(dict(sh, **{"front left": pose}), t, park, extra=extra), info)[1]
        return r4.balance_margin(c_, feet), c_
    # standing legs with the body shifted
    bad = []
    for n in ("front right", "rear left", "rear right"):
        me = solids([(p, SGN[n] @ M) for p, M in leg_parts(sh[n], "walk") if p not in ("hip", "horn_hip")], s)
        rest = [(k, np.eye(4)) for k in CHASSIS] + [(p, SGN["front right"] @ leg_M(TH_D, LOOPS["B"], 90.0)["shin"]) for p in TOOLSET["hook"]]
        rest += [(p, leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for k, t in (("A", "pad"), ("B", "grip")) for p in TOOLSET[t]]
        bad += hits(me, solids(rest, s))
    R["shift_bad"] = bad
    O = others_for(sh, PARK, s)
    R["pick"] = []
    for lab, p in pick_path()[1]:
        m, c_ = margin(p, "grip_hold", PARK, ("brick_held",))
        R["pick"].append([lab, list(map(float, p)), moving_hits(s, p, "grip_hold", O, ("brick_held",)), float(m)])
    R["open_bad"] = moving_hits(s, DROP, "grip_open", O)
    M = leg_M(*DROP)["shin"]
    ins = slab(WALL, 0, 1).val()
    cs = mv(M, np.array([(x, y, z) for x in (10.2, 26.0) for y in (-15.9, 15.9) for z in (-TIB, -TIB + 11.4)]))
    R["over"] = [bool(all(ins.isInside(cq.Vector(float(a), float(b), 0.5), 0.01) for a, b, _ in cs)), float(cs[:, 2].min() - BZR), [float(v) for v in (M[:3, :3] @ np.array([1.0, 0, 0]))]]
    R["swap"], last = [], None
    for lab, p, t, pk in swap_path():
        if pk is not last:
            O, last = others_for(sh, pk, s), pk
        R["swap"].append([lab, [float(v) for v in p], t, moving_hits(s, p, t, O), float(margin(p, t, pk)[0])])
    R["m0"] = float(r4.balance_margin(mass_com(scene(dict(STAND, **{"front left": pick_path()[1][0][1]}), dict(dict.fromkeys(SGN, "walk"), **{"front left": "grip_hold"}), PARK, extra=("brick_held",)), info)[1],
                                     [FEET[n][:2] for n in SGN if n != "front left"]))
    # the other small tools in the low loop, every tool in the high loop
    R["loops"] = {}
    st = {n: STAND[n] for n in SGN}
    base = solids([(k, np.eye(4)) for k in CHASSIS] + [(p, SGN["rear left"] @ M_) for p, M_ in leg_parts(st["rear left"], "walk")], s)
    for k in "AB":
        for t in ("walk", "pad", "hook", "grip"):
            T = solids([(p, leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for p in TOOLSET[t]], s)
            R["loops"][k + " " + t] = [hits(T, base), float(min(v[1][2] for v in T.values()) - FLOOR), float(max(v[2][1] for v in T.values())), float(max(v[2][2] for v in T.values()) - FLOOR)]
    # drop the gripper, wrong place on purpose: is the low loop usable for it with a tool in the high loop? (reported, not needed)
    # ranges and stances, with the belt fitted and carrying brush (low) and gripper (high)
    tf3.BODY = CHASSIS
    full = solids([(k, np.eye(4)) for k in CHASSIS] + [(p, leg_M(TH_D, LOOPS[k], 90.0)["shin"]) for k, t in (("A", "pad"), ("B", "grip")) for p in TOOLSET[t]], s)
    empty = solids([(k, np.eye(4)) for k in CHASSIS], s)
    g0 = {n: v for g in tf3.leg_placed(s, SPLAY, A0, PSI0).values() for n, v in g.items()}
    ot = boxed(dict({f"front right {n}": v[0].mirror("XZ") for n, v in g0.items()}, **{f"rear left {n}": v[0].mirror("YZ") for n, v in g0.items()}))
    R["hip"] = sweep(lambda t: tf3.pose_hits(s, full, t, A0, PSI0, ot), SPLAY)
    rear = lambda t: hits(boxed({f"rear {n}": tf(sol, M_).mirror("YZ") for g, M_ in leg_M(t, A0, PSI0).items() if g != "fixed" for n, sol in ((k, s[k]) for k in tf3.GROUPS[g])}), full)
    R["hip_rear"] = sweep(rear, SPLAY)
    R["knee"] = sweep(lambda x: tf3.pose_hits(s, empty, SPLAY, x, 90.0), A0)
    R["ankle"] = sweep(lambda x: tf3.pose_hits(s, empty, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
    kr, ar = R["knee"][:2], R["ankle"][:2]
    R["crouch"] = tf3.stance_search(s, empty, pts, info, kr, ar, "crouch")
    R["tall"] = tf3.stance_search(s, empty, pts, info, kr, ar, "tall")
    R["fold"] = fold(s, empty, pts, info, kr, ar)
    R["lid"] = tf3.lid_space(s, R["hip"][:2])
    # what else the gripper closes on, object on the floor against the palm
    R["obj"] = {}
    for n, sol, dx in (("small brick", r4.small_brick(), 7.9), ("cap", r4.cap(), 15.0), ("wrapper", r4.wrapper().rotate((0, 0, 0), (0, 0, 1), 90), 17.5)):
        o = sol.translate((lg.PALM_X - cc.XA + dx + 0.2, 0, -TIB))
        a = finger_on(o, 110)
        fv = tf3.g_fpad(a).val().BoundingBox()
        R["obj"][n] = [float(a), float(fv.zmin + TIB)]
    ga, gbad = tf3.gripper_check(s)
    R["gripper"] = [float(ga), gbad]
    return R

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, PTS, HOLD = build()
    g_of = lambda *n: sum(info[k][0] / 1000 * NYLON for k in n)
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- main")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "rsh_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        R = dict(analyse(s, info, PTS), key=key)
        json.dump(R, open(cache, "w"), default=float)
    U = Tr(0, 0, -FLOOR)
    stand = scene(STAND, dict.fromkeys(SGN, "walk"), park={})
    lo, hi = extent(PTS, [(n, U @ M) for n, M in stand])
    blo, bhi = extent(PTS, [(n, U) for n in CHASSIS])
    legtop = max(info[n][2][2] for n in tf3.GROUPS["coxa"]) - FLOOR
    st = tf3.STOCK
    leg_g = g_of("coxa", "link", "shin", "rail_shin", "t_walk")
    bk = r4.basket_numbers(0, 0, 0, basket_ml())
    m_empty = mass_com(stand, info)[0]
    FIT = dict(dict.fromkeys(SGN, "walk"), **{"front left": "grip"})
    m_full = mass_com(scene(STAND, FIT), info)[0]
    a45 = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a45), YH + XA0 * math.sin(a45)
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, walking tips, empty holsters, basket on; without the basket {legtop:.1f} high")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {bhi[1]-blo[1]:.0f} x {bhi[2]-blo[2]:.1f} mm with holsters and basket; tub is stock plus four 3.4 mm holes, lid is stock ({st['chassis'][0]} x {st['chassis'][1]} x {st['chassis'][2]})")
    print(f"stance: {2*fx:.0f} x {2*fy:.0f} mm")
    print(f"belly: {ZF0-FLOOR:.1f} mm")
    print(f"body top: {bhi[2]:.1f} mm (basket rim); lid {DZ1-FLOOR:.1f}")
    print(f"leg top: {legtop:.1f} mm")
    print(f"leg height: {legtop:.1f} mm")
    cr, tl, fo = R["crouch"], R["tall"], R["fold"]
    print(f"lowest crouch: {cr['h']:.1f} mm with the basket ({cr['h']-(BZR-KZ-W/2):.1f} with it lifted off); thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, knee torque {tl['tq']:.1f}")
    tot_p = g_of("tub", "rail_nose", "deck", "basket") + 2 * g_of("holster") + 4 * leg_g
    print(f"printed: {tot_p:.0f} g in {5 + 16} pieces walking (tub, deck, basket {g_of('basket'):.0f} g, 2 holsters {g_of('holster'):.0f} g each, 4 per leg); spare tools: gripper body {g_of('t_grip'):.1f} + finger {g_of('g_finger'):.1f}, brush holder {g_of('t_pad'):.1f}, hook {g_of('t_hook'):.1f} g")
    print(f"per leg: {leg_g:.0f} g printed in 4 pieces, 33 screws, 0 pin joints; bought: O-ring per tool, pogo pair and lead for a powered tool")
    h0, h1, a_, b_ = R["hip"]
    print(f"hip swing: front leg {SPLAY-h0:.0f} forward, {h1-SPLAY:.0f} backward at walking height with brush and gripper parked (stops: {', '.join(a_)}; {', '.join(b_)}); lifted, it reaches {TH_D:.0f} deg = {TH_D-SPLAY:.0f} backward. "
          f"Rear leg towards the belt {R['hip_rear'][1]-SPLAY:.0f} (stops: {', '.join(R['hip_rear'][3])})")
    print(f"knee range: {R['knee'][0]:+.0f} to {R['knee'][1]:+.0f} deg")
    print(f"ankle range: {R['ankle'][0]:+.0f} to {R['ankle'][1]:+.0f} deg")
    print(f"knee torque: {tf3.torque(A0, PSI0):.1f} kg.cm of {RATED:.0f} (1.1 kg, trot); {tf3.torque(A0, PSI0)*m_full/1000/ROBOT_KG:.1f} at the estimated {m_full:.0f} g")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, holsters empty, basket on (hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f})" if fo else "folded: NO clear pose found in the first 500 candidates")
    stz = max(tf3.foot_xz(al, ps)[1] for al in np.arange(R["knee"][0], R["knee"][1], 2.0) for ps in np.arange(R["ankle"][0], R["ankle"][1], 2.0)) - FLOOR
    print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis; highest touch {stz:.0f} mm above the floor (geometry)")
    pay = (RATED / 2 * 10000 - tf3.own_moment(s, info, 0.0, 0.0, BARE + W4)) / (FEM + TIB)
    payg = (RATED / 2 * 10000 - tf3.own_moment(s, info, 0.0, 0.0, BARE + ("t_grip", "g_servo", "g_finger", "g_palm"))) / (FEM + TIB)
    print(f"payload: {pay:.0f} g at the tip, leg level, knee at half rating; {payg:.0f} g with the gripper")
    print(f"tool mount: socket at the shin's end, 15 mm keyed plug curved on the thigh's radius, spring latch, no screws, one tool per leg; plus the 22 mm rail on the shin and the nose rail")
    x0, x1, b = R["lid"]
    print(f"lid space: {x1-x0:.0f} x {2*b:.0f} mm clear of the hip stacks and level legs; the basket covers it but for its cut corners; rim {BZR-KZ-W/2:+.1f} mm against the leg top. Nothing else stands on the lid")
    bi = slab(WALL, 0, 1).val().BoundingBox()
    print(f"basket: inside {bi.xlen:.0f} x {bi.ylen:.0f} x {BZR-BZ0-1.6:.0f} mm at its widest (corners cut for the hips), {bk['ml']} ml, {bk['bricks']} bricks loose (volume x 0.45 / 5.73 ml), emptied by hand: lifts out of the lid window; rim {BZR-FLOOR:.0f} mm above the floor")
    ph = [r for r in R["pick"] if r[2]]
    print(f"pick to basket: front left leg with the gripper; {len(R['pick'])} poses from floor to basket + finger open over it, clashes: {ph or R['open_bad'] or 'none'}; brick wholly over the opening: {R['over'][0]}, its lowest corner {R['over'][1]:.0f} mm above the rim, palm normal z {R['over'][2][2]:.2f}; "
          f"body shift {-SHIFT[0]:.0f} mm back and {-SHIFT[1]:.0f} mm right ({math.hypot(*SHIFT):.0f} along the diagonal), margin {min(r[3] for r in R['pick']):.1f} to {max(r[3] for r in R['pick']):.1f} mm (without the shift {R['m0']:.1f}); shifted standing legs clash: {R['shift_bad'] or 'none'}")
    print(f"    finger closes on: brick at {HOLD:.0f} deg; " + "; ".join(f"{k} at {v[0]:.0f} deg, pad's lower edge {v[1]:.0f} mm above the floor" for k, v in R["obj"].items()) + " (contact only, grip force NOT checked)")
    sb = [r for r in R["swap"] if r[3]]
    print(f"tool swap: by itself; {len(R['swap'])} poses (gripper into the high loop, brush out of the low loop), clashes: {sb or 'none'}; balance margin {min(r[4] for r in R['swap']):.1f} to {max(r[4] for r in R['swap']):.1f} mm on three feet, same body shift")
    ps_ = [np.array(r[1]) for r in R["swap"]]
    travel = sum(float(np.abs(b_ - a_).max()) for a_, b_ in zip(ps_, ps_[1:]))
    print(f"    steps: lean back, swing back, slide in, lift off, cross, push on, slide out, swing forward, stand. Time about {travel/100 + 4*0.3 + 2*0.8:.0f} s (ESTIMATE: {travel:.0f} deg of joint travel at 100 deg/s, 4 settling pauses of 0.3 s, 2 body shifts of 0.8 s)")
    print("    insertion, seated pose first: mm to go | sideways mm | tilt | twist | overlap mm3 | free play outwards, towards the hip, along the slide (mm)")
    for r in R["fit"]:
        print("    " + " | ".join(f"{v:5.2f}" for v in r))
    print(f"    a straight plug with 0.15 mm play would jam from {next(r[0] for r in R['fit'] if r[1] > 0.3):.0f} mm on; this one follows the arc. Drift over 15 mm by thigh length: " + ", ".join(f"{f} mm -> {f-math.sqrt(f*f-225):.2f}" for f in (56, 66, 76)))
    e14 = R["fit"][14]
    print(f"    lead-in measured on the solids 14 mm out: {e14[6]:.2f} mm towards the hip, {e14[7]:.2f} along the slide, {e14[5]:.1f}+ outwards; {e14[6]:.2f} mm is {math.degrees(e14[6]/88):.1f} deg at one joint 88 mm away (servo play NOT measured)")
    for f in (60.0, 75.0, 82.3, 90.0, 97.0, 105.0):                         # the same arc in every holster position: only this angle and the thigh length matter
        b_ = [abs(FEM * (math.sin(math.radians(90 - f)) * math.sin(x) - math.cos(math.radians(90 - f)) * (1 - math.cos(x)))) for x in np.linspace(0, 15.0 / FEM, 60)]
        print(f"    search: shin at {f:.0f} deg to the thigh in the seat: at most {max(b_):.2f} mm off the plug's line over the last 15 mm, leaves the seat {abs(90-f):.0f} deg off the plug's axis")
    print("    chosen 90: 82 deg has the smaller bow but leaves the seat at a slant, which a close-fitting plug cannot take; at 90 the seat stays tight and the bow is cut into one wall of the plug. The hip angle and holster place do not change the bow, so they were chosen for clearance")
    press = PROUD - 0.15
    print(f"    latch: tooth {PLUG/2 + tf3.TOOTH[1][0]:.2f} mm into the plug, cam presses the pad {press:.2f} mm: {press - (PLUG/2 + tf3.TOOTH[1][0]):.2f} mm to spare; tongue strain {100*1.5*tf3.TT*press/LE**2:.1f} % (nylon only)")
    for k, v in R["loops"].items():
        print(f"    parked in loop {k}: clash {v[0] or 'none'}, lowest {v[1]:.0f} mm above the floor, {v[2]:.0f} mm from the centre line, top {v[3]:.0f} mm above the floor")
    print(f"tools carried: 4 at the front legs (gripper and walking tip fitted, brush in the left low loop, hook in the right high loop) + 2 rear walking tips; two loops a side, one kept empty for the tool coming off")
    print(f"servos: 12 Hiwonder bus servos + 1 MG90S-size micro servo in the gripper, on its own 3-wire lead through the socket's pogo pins to a PWM output of the board")
    print(f"mass: {m_empty:.0f} g with empty basket and holsters, {m_full:.0f} g with gripper, brush and hook; servos {12*r4.SERVO_G:.0f}, boards {r4.BOARDS_G:.0f} (ASSUMED), prints as above; screws, leads and battery NOT included")
    print(f"gripper: yes, as a socket tool (closes empty at {R['gripper'][0]:.0f} deg, {'no clashes' if not R['gripper'][1] else R['gripper'][1]})")
    print(f"against stock: standing {hi[2]:.0f} against {st['standing'][2]} high, crouch {cr['h']:.0f} against {st['crouch']}, belly {ZF0-FLOOR:.1f} against {st['belly']}, tallest belly {tl['belly']:.0f} against {st['tall']}, hip back {h1-SPLAY:.0f} against {st['hip'][1]} at walking height, "
          f"printed {tot_p:.0f} g against {st['grams']}, leg {leg_g:.0f} against {st['leg_g']}, knee torque {tf3.torque(A0, PSI0):.1f} against {st['torque']}")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- export and pictures
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "shin", "t_walk", "t_grip", "g_finger", "t_pad", "t_hook", "holster", "holster_R", "basket"):
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image, ImageDraw
    COLS = ("brick_r", "brick_y", "brick_b")

    def pile(n, seed=5):                                                    # bricks lying in layers in the basket, no two through each other
        rng, inner, got = np.random.default_rng(seed), slab(WALL + 0.8, 0, 1).val(), []
        def corners(x, y, a, g=0.4):
            c_, s_ = math.cos(a), math.sin(a)
            return np.array([(x + c_ * u - s_ * v, y + s_ * u + c_ * v) for u, v in ((-15.9 - g, -7.9 - g), (15.9 + g, -7.9 - g), (15.9 + g, 7.9 + g), (-15.9 - g, 7.9 + g))])
        def apart(P, Q):
            for A_ in (P, Q):
                for i in range(2):
                    e = A_[i + 1] - A_[i]
                    p, q = P @ e, Q @ e
                    if p.max() < q.min() or q.max() < p.min():
                        return True
            return False
        for layer in range(4):
            here = []
            for _ in range(1500):
                x, y, a = rng.uniform(-45, 45), rng.uniform(-24, 24), rng.uniform(0, math.pi)
                P = corners(x, y, a)
                if all(inner.isInside(cq.Vector(float(u), float(v), 0.5), 0.01) for u, v in P) and all(apart(P, Q) for Q in here):
                    here.append(P)
                    got.append((COLS[len(got) % 3], Tr(x, y, BZ0 + 1.8 + 11.7 * layer) @ Rz(math.degrees(a))))
                    if len(got) == n:
                        return got
        return got

    def floor_bricks(pts_):
        return [(COLS[i % 3], Tr(x, y, 0.0) @ Rz(a)) for i, (x, y, a) in enumerate(pts_)]

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    def shot(name, items, t, d, dist, size, **k):
        return lc.shot(f"{PRE}_{name}.png", files, items, cam=at(t, d, dist), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=size, **k)
    def tag(path, text, xy=(14, 12)):
        im = Image.open(path).convert("RGB")
        d = ImageDraw.Draw(im)
        f = lc.font(21, True)
        w = d.textlength(text, font=f)
        d.rounded_rectangle((xy[0], xy[1], xy[0] + w + 18, xy[1] + 34), 6, fill="#ffffff", outline="#333")
        d.text((xy[0] + 9, xy[1] + 5), text, fill="#161616", font=f)
        return im
    load = [(n, U @ M) for n, M in pile(bk["bricks"])]
    walk = dict.fromkeys(SGN, "walk")
    put = lambda poses, tools, park=PARK, extra=(), dx=0.0, dy=0.0: [(n, Tr(dx, dy, 0) @ U @ M) for n, M in scene(poses, tools, park, extra=extra)]
    mvd = lambda its, dx, dy, dz=0.0: [(n, Tr(dx, dy, dz) @ M) for n, M in its]
    # 1 hero
    r1 = shot("r1", put(STAND, dict(walk, **{"front left": "grip"})) + load + floor_bricks([(185, 40, 30), (150, 150, 100), (215, 45, 75), (95, 172, 15)]), (28, 26, 42), (0.62, 0.72, 0.60), 1030, (1040, 780))
    # 2 pick: on the floor | over the basket. Feet stay, the body has moved; blue triangle = the three standing feet
    sh = shifted(*SHIFT)
    tri = [FEET[n][:2] for n in ("front right", "rear left", "rear right")]
    mesh("tri", tf3.prism_z(tri, 0.05, 0.6), files, info, PTS)
    COLOURS["tri"] = "#9cc7ee"
    way = pick_path()[1]
    fl, ov = dict(sh, **{"front left": way[0][1]}), dict(sh, **{"front left": DROP})
    tri_i = [("tri", np.eye(4))]
    near = floor_bricks([(205, 60, 100), (196, 18, 75)])
    hold_t, open_t = dict(walk, **{"front left": "grip_hold"}), dict(walk, **{"front left": "grip_open"})
    few = [(n, U @ M) for n, M in pile(8)]
    size2 = (1040, 389)
    la = put(fl, hold_t, extra=("brick_held",), dx=SHIFT[0], dy=SHIFT[1]) + mvd(few, *SHIFT) + tri_i
    p2a = shot("r2a", la, (18, 14, 48), (0.22, 1.0, 0.66), 1270, size2)
    fall = Tr(0, 0, -20) @ leg_M(*DROP)["shin"]
    lb = put(ov, open_t, dx=SHIFT[0], dy=SHIFT[1]) + mvd(few, *SHIFT) + tri_i + near + [("brick_held", Tr(*SHIFT, 0) @ U @ fall)]
    p2b = shot("r2b", lb, (18, 14, 66), (0.22, 1.0, 0.66), 1270, size2)
    jaw = tuple((Tr(*SHIFT, 0) @ U @ leg_M(*way[0][1])["shin"] @ np.array([15.0, 0, -TIB + 20, 1.0]))[:3])
    p2z = shot("r2z", [x for x in la if x[0] != "tri"], jaw, (0.42, -0.90, 0.30), 260, (300, 250))
    im = Image.new("RGB", (1040, 780), "#ffffff")
    im.paste(tag(p2a, "1  close on the brick"), (0, 0)); im.paste(tag(p2b, "2  let go over the basket"), (0, 391))
    ImageDraw.Draw(im).rectangle((10, 124, 317, 381), fill="#333"); im.paste(Image.open(p2z).convert("RGB"), (14, 128))
    im.paste(tag(p2z, "brick in the jaw"), (14, 128))
    r2 = os.path.join(TMP, "rsh_r2.png"); im.save(r2)
    # 3 swap: hang the gripper up | push onto the brush | walk off with it
    aA, aB = LOOPS["A"], LOOPS["B"]
    P1 = {("front left", "B"): "grip", ("front left", "A"): "pad", ("front right", "B"): "hook"}
    P2 = {k: v for k, v in P1.items() if k != ("front left", "A")}
    k1 = put(dict(sh, **{"front left": (TH_D - 12.0, aB, 90.0)}), dict(walk, **{"front left": "grip"})) + few
    k2 = put(dict(sh, **{"front left": (TH_D,) + dock_pose(aA, 15)}), dict(walk, **{"front left": "bare"}), park=P1) + few
    k3 = put(dict(sh, **{"front left": (TH_D - 40.0, aA + 4, 90.0)}), dict(walk, **{"front left": "pad"}), park=P2) + few
    k1b = put(dict(sh, **{"front left": (TH_D,) + dock_pose(aB, 22)}), dict(walk, **{"front left": "bare"}), park=P1) + few
    im = Image.new("RGB", (1040, 780), "#ffffff")
    for i, (k, lab) in enumerate(((k1, "1  slide the gripper in"), (k1b, "2  lift off, it stays"), (k2, "3  push onto the brush"), (k3, "4  walk off with it"))):
        q = shot(f"r3{i}", k, (0, 60, 66), (0.22, 1.0, 0.42), 700, (519, 389))
        im.paste(tag(q, lab), (521 * (i % 2), 391 * (i // 2)))
    r3 = os.path.join(TMP, "rsh_r3.png"); im.save(r3)
    # 4 pulled apart
    m = leg_M(SPLAY, A0, PSI0)
    ap = [(n, U) for n in ("tub", "rail_nose", "deck", "board", "board2", "pillars")] + [("basket", U @ Tr(0, 0, 62))] + mvd(load, 0, 0, 62)
    ap += [(n, U @ Tr(-6, 62, 0)) for n in ("holster", "magA", "magB")] + [(n, U @ Tr(-6, 74, 0) @ leg_M(TH_D - 34.0, aA, 90.0)["shin"]) for n in TOOLSET["pad"]]
    ap += [(n, U @ Tr(-60, 96, -6) @ leg_M(TH_D, aB, 90.0)["shin"]) for n in TOOLSET["grip"]] + [(n, U) for n in ("holster_R", "magA_R", "magB_R")]
    for n in SGN:
        ap += [(p, U @ SGN[n] @ m["fixed"]) for p in ("hip", "horn_hip")]
    e = lambda g, d, z: U @ Tr(d * 0.707, d * 0.707, z) @ m[g]
    ap += [("coxa", e("coxa", 34, 0)), ("knee", e("coxa", 34, 36)), ("horn_knee", e("coxa", 34, 36)), ("link", e("thigh", 74, 26)), ("foot", e("thigh", 74, 62)), ("horn_foot", e("thigh", 74, 62)),
           ("shin", e("shin", 112, 40)), ("rail_shin", e("shin", 112, 40)), ("pogo", e("shin", 112, 40)), ("t_walk", e("shin", 112, 12)), ("ring", e("shin", 112, 18)), ("boot", e("shin", 112, 0))]
    r4p = shot("r4", ap, (32, 56, 66), (0.42, 1.0, 0.55), 1080, (1040, 780))
    mg = min(r[3] for r in R["pick"])
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Tool belt: the front leg swings back to its own holster and changes tools by itself",
             [f"Standing {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm, belly {ZF0-FLOOR:.0f}, about {m_full:.0f} g with tools (no battery). Basket {bk['ml']} ml = {bk['bricks']} loose 2x4 bricks. 12 bus servos + 1 micro servo. Two holster loops per side, 4 front tools carried.",
              f"The socket meets the plug on a {R['fit'][15][1]:.1f} mm bow over 15 mm with no turn; the plug is curved to match. All drawn poses clash-checked; body shifts {math.hypot(*SHIFT):.0f} mm, {mg:.0f} mm balance margin. Nothing printed yet."],
             [(r1, "Gripper on, brush in the left holster, basket full\nOnly the basket stands on the lid. Hook in the right holster (hidden)."),
              (r2, "Pick to basket with one leg\nThe body leans back over the other three feet (blue triangle); the shin goes over the top, palm facing down."),
              (r3, "Tool swap, no hand needed\nA cam in the green holster holds the latch open; sliding sideways out of the rails locks the tool on."),
              (r4p, "Pulled apart: basket, chassis, left holster with gripper and brush, front left leg\nHip servo flat, knee servo on its side on it, foot servo in the thigh. Brush and hook ends: placeholders.")],
             [("tub, lid", COLOURS["tub"]), ("basket", COLOURS["basket"]), ("holsters", COLOURS["holster"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("tools", COLOURS["t_walk"]), ("tool rails", COLOURS["rail_nose"]), ("rubber", COLOURS["boot"]), ("bus servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"]), ("boards", COLOURS["board"])], cols=2)
    print("sheet written")
