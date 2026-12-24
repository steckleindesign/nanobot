"""Round-3 variant "stack_leg_arm" (2026-12-23): THE ARM LEG, FOUR JOINTS. CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The two FRONT legs are the stock stacked-knee leg (sprawl_stacked_knee.py: hip, knee on the hip, foot servo lying in
the thigh) plus a FOURTH joint, a wrist. The two rear legs are the stock leg, unchanged. 14 servos in total.

Which wrist: a ROLL about the shin's own axis (picked), not a pitch at the tool mount. Why:
  - knee and ankle are both pitch joints already; roll is the one turn the leg does not have (the hip's yaw is used up
    for position). With the shin near vertical over the floor, roll IS yaw: the jaw lines up with a long object lying
    at any angle, and the jaw can face inward to the centre line in front of the nose, which the foot cannot reach.
  - the foot tip sits ON the roll axis, so the whole lower shin (tool rails, rubber tip, baseline gripper with its
    palm tip) turns as one piece. The baseline gripper needs no change.
  - the walking load goes from the turning post into the fixed shin through a printed plain bearing (thrust face +
    sleeve); the wrist servo only sees torque about the shin axis, and a tip on the axis gives almost none.
  - two tool rails back to back on the post: the wrist is also a tool changer.
  What roll does NOT do: keep a scoop level. Only the ankle does that, on one arc (printed in `check`).
  What a PITCH wrist would have cost instead: a tool plate hanging beside the shin (wider leg, tool weight off axis and
  always loading the servo), and a new fixed jaw because the foot tip could no longer be the gripper's palm. It would
  have kept the stock 80 mm shin and put no bearing in the walking load path.

Wrist servo: Feetech SCS0009 / Waveshare SC09 size. ASSUMED, not measured: 23.2 x 12 x 25.5 mm case, 13 g, 2.3 kg.cm,
300 deg of travel, shaft 6 mm from one end, ears / boss / shaft as the measured MG90S. NOT CHECKED: that it can share
the Hiwonder leg bus (different maker, different packet format, 6 V class part). If it cannot, it needs its own lead.
Walking, the wrist sits at rho 0: the shin leans out, so rail A (the post's +x face) looks up and out and the gripper rides
on top; rail B looks at the floor (a brush there sweeps as the leg walks).

New printed parts on a front leg (the hip bracket and the thigh are the stock ones):
  shin_a  fixed shin: the stock fork on the foot servo's two discs, two cheek plates with the wrist servo standing
          between them shaft down, a floor with the thrust face, and a sleeve (the printed bearing ring).
  post    turning lower shin: journal with a pocket for the servo's stock horn (the horn is trapped, 0.2 mm end
          float, so pushing on the foot never pushes on the shaft), a groove for two M3 keeper screws, the 14 mm
          square stick with TWO standard tool rails back to back, and the pin for the push-on rubber tip.
The in-line wrist makes the shin 23 mm longer (ankle to floor 103 instead of 80). Drawn stance for the front legs:
thigh level, shin leaning out about 31 deg, so the front leg is no taller than stock but its foot stands wider.

Frames and angles are the stock script's. New angle rho: wrist roll, 0 = rail A facing outward (where the stock rail is),
positive = anticlockwise seen from above with the shin vertical. Depths below are measured down the shin from the ankle axis.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python stack_leg_arm.py [spp] [check]
  -> stack_leg_arm.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee"))
import sprawl_stacked_knee as sk     # the stock design: chassis, hip bracket, thigh, stock shin, frames, clash helpers. Builds nothing
import leg_gripper_concept as lg     # the baseline leg gripper (sk put its folder on the path)
cc, lc = sk.cc, sk.lc
from chassis_concept import box, rbox, zc, yc, xc, dovetail_x, slot_x, RAIL_D, RAIL_F
from sprawl_stacked_knee import (XK, KZ, FEM, TIB, A0, PSI0, FLOOR, XH, YH, XE, XO, NX, YW, YG, ZF0, DZ0, DZ1, HC, W, L, OFF, c, COL, NECK, PY0, PY1,
                                 SPLAY, ROBOT_KG, RATED, NYLON, Rz, Tr, M_thigh, M_shin, mv, tf, boxed, hits, vol)
TMP = lc.TMP
SLUG = "stack_leg_arm"

# ---- wrist servo, SC09 / SCS0009 size: ALL ASSUMED ----
wL, wW, wH = 23.2, 12.0, 25.5        # case: along y, along x, along the shaft
wOFF = 6.0                           # shaft from the nearer end
wEO, wET, wED = 4.25, 2.0, 2.5       # ears: overhang past each end, thickness, distance from the output face (as the MG90S)
wBOSS, wBR, wSH = 4.0, 5.9, 5.0      # boss round the shaft: height, radius; shaft beyond the boss
W_G, W_KGCM, W_TRAVEL = 13.0, 2.3, 300.0
# ---- fixed shin (depths below the ankle axis) ----
D0 = 18.0                            # far face of the wrist servo: just under the foot servo's 16.5 mm sweep
DF0 = D0 + wH                        # output face of the servo = top of the floor
DTH = DF0 + wBOSS                    # underside of the floor = THRUST FACE for the post
SLV = 15.0                           # sleeve length
DS1 = DTH + SLV                      # bottom of the sleeve
JR, BORE, SR = 12.0, 12.2, 15.2      # journal, bore, sleeve outer radius (the baseline gripper's spine turns at 16.2)
CK0, PLZ = 19.5, 27.0                # cheeks start here (lower than the stock bar: keeps the ankle range); fork plates end here
CXI, CX = wW / 2 + c, wW / 2 + c + 2.5               # cheek plates, inner and outer face
EY0, EY1 = -(wOFF + wEO + 0.3), wL - wOFF + wEO + 0.3   # the cage along y (to the ear tips)
KY, DKZ = 12.2, DTH + 9.5            # keeper screws: two M3 along x at y = +-KY, at this depth
DHP = DTH + 5.8                      # bottom of the horn pocket in the post
# ---- turning post ----
TIBA = DS1 + 1.0 + 22.0 + 17.5       # ankle axis -> floor on an arm leg: sleeve, gap, 22 mm rail, 17.5 mm tip zone as stock
RZ0A, RZ1A = -TIBA + 17.5, -TIBA + 39.5              # both rails, shin frame
PLATE = -TIBA + 28.5                 # "tool plate" point for the workspace numbers: middle of the rails, on the axis
GRASP = (lg.PALM_X - cc.XA + 0.2 + lg.BRICK[0] / 2, -TIBA + lg.BRICK[2] / 2)   # centre of a brick held in the baseline gripper: off the axis, shin z
# ---- drawn stance of the front legs: thigh level, tip on the stock floor ----
AF = 0.0
PSIF = AF - math.degrees(math.asin((FLOOR + 8.5 - KZ - FEM * math.sin(math.radians(AF))) / (TIBA - 8.5)))
RHO_WALK = 0.0                       # gripper carried on the upper side of the leaning shin: with the shin leaning out, the post's +x face (rail A) looks up and out
# ---- lid tray (PLACEHOLDER), sized to the `lid space` printed by check ----
TRAY_HL, TRAY_HW, TRAY_H = 38.0, 20.0, 10.0          # half length, half width, rim height: inside the 82 x 43 mm lid space
OBJ_G = 50.0                         # the object for the wrist torque number
MU_NYLON, MU_FLOOR = 0.25, 0.8       # ASSUMED friction: nylon on nylon, rubber tip on the floor
STOCK = dict(overall=(279, 229, 102), stance=(229, 179), legtop=102.1, crouch=79.1, tall=51.3, folded=(185, 133, 128), printed=(309, 14), per_leg=(48, 3),
             hip=(51, 115), knee=(-36, 112), ankle=(-119, 119), torque=3.0, reach=FEM + TIB + XK)      # from BRIEF_ROUND3.md

# ---------------------------------------------------------------- parts of the arm leg
def shin_a():                        # shin frame: ankle axis at the origin, stick along -z
    s = None
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        p = yc(0, 0, 11.0, y0, y1).union(box(-NECK, NECK, y0, y1, -CK0, 0)).union(box(-CX, CX, y0, y1, -PLZ, -CK0))
        s = p if s is None else s.union(p)
    pts = [(-PY1, -CK0), (PY1, -CK0), (PY1, -PLZ), (EY1, -36.0), (EY1, -DTH), (-SR, -DTH), (-SR, -40.0), (-PY1, -PLZ)]
    for x0, x1 in ((CXI, CX), (-CX, -CXI)):                                # two cheek plates, the wrist servo stands between them
        s = s.union(cq.Workplane("YZ").polyline(pts).close().extrude(x1 - x0).translate((x0, 0, 0)))
    s = s.union(box(-CX, CX, EY0, EY1, -DTH, -DF0)).union(zc(0, 0, SR, -DTH, -DF0))                   # floor; its underside is the thrust face
    s = s.union(box(-CX, CX, EY0, -wOFF - c, -DF0, -(DF0 - wED))).union(box(-CX, CX, wL - wOFF + c, EY1, -DF0, -(DF0 - wED)))   # seats under the ears
    s = s.union(zc(0, 0, SR, -DS1, -DTH)).cut(zc(0, 0, BORE, -DS1 - 1, -DTH))                         # sleeve = printed bearing ring
    s = s.cut(zc(0, 0, wBR + 0.4, -DTH - 1, -DF0 + 1))                                                # the servo's boss passes through the floor
    s = sk.disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)
    for sy in (1.0, -1.0):                                                 # keeper screws: clearance hole along x, nut slot open to the side
        y0, y1 = sorted((sy * (KY - 2.9), sy * (SR + 1)))
        s = s.cut(xc(sy * KY, -DKZ, 1.7, -SR - 1, SR + 1)).cut(box(5.0, 7.6, y0, y1, -DKZ - 2.9, -DKZ + 2.9))
    for y in (-wOFF - wEO / 2 - 0.4, wL - wOFF + wEO / 2 + 0.4):           # ASSUMED ear holes: M2 from above, nut in a slot from the side
        s = s.cut(zc(0, y, 1.15, -DTH + 1.0, -(DF0 - wED) + 1)).cut(box(-CX - 1, 2.2, y - 2.1, y + 2.1, -DF0 - 2.0, -DF0 - 0.2))
    return s

def wservo():                        # shin frame: upside down, shaft on the shin axis pointing at the foot. PLACEHOLDER shape
    s = box(-wW / 2, wW / 2, -wOFF, wL - wOFF, -DF0, -D0)
    s = s.union(box(-wW / 2, wW / 2, -wOFF - wEO, wL - wOFF + wEO, -(DF0 - wED), -(DF0 - wED - wET)))
    return s.union(zc(0, 0, wBR, -DTH, -DF0)).union(zc(0, 0, 2.4, -DTH - wSH, -DTH))

def keepers():                       # shin frame: two M3 x 16 countersunk, each runs through the post's groove
    return xc(KY, -DKZ, 1.5, -8.0, 8.0).union(xc(-KY, -DKZ, 1.5, -8.0, 8.0))

def whorn():                         # post frame: the servo's own two-arm horn. PLACEHOLDER shape
    h = zc(0, 0, 3.6, -DTH - 5.3, -DTH - 0.4).union(box(-10.5, 10.5, -2.6, 2.6, -DTH - 5.3, -DTH - 3.5))
    return h.cut(zc(0, 0, 2.5, -DTH - 6, -DTH))

def post():                          # post frame = shin frame turned by rho about z
    p = zc(0, 0, JR, -DS1 - 0.5, -DTH - 0.2)                               # journal; its top face runs on the thrust face
    p = p.union(box(-COL, COL, -COL, COL, -TIBA + 16.0, -DS1 - 0.5)).union(zc(0, 0, 5.5, -TIBA + 6.0, -TIBA + 16.0))
    p = p.cut(cq.Workplane("XZ").moveTo(KY, -DKZ).circle(1.8).revolve(360, (0, 0, 0), (0, 1, 0)))    # groove for the keeper screws
    p = p.cut(zc(0, 0, 4.2, -DHP, -DTH)).cut(box(-11.5, 11.5, -3.1, 3.1, -DHP, -DTH))                 # pocket for the horn
    zl = (RZ0A + RZ1A) / 2                                                 # tool locks: one M3 per rail, nuts slide in from the two sides
    p = p.cut(xc(0, zl, 1.7, -COL - 1, COL + 1))
    return p.cut(box(1.5, 4.2, -2.9, COL + 1, zl - 2.9, zl + 2.9)).cut(box(-4.2, -1.5, -COL - 1, 2.9, zl - 2.9, zl + 2.9))

def rail(sgn):                       # post frame: A (sgn +1) where the stock rail is, B (sgn -1) on the opposite face
    zl = (RZ0A + RZ1A) / 2
    return dovetail_x(sgn * COL, 0, RZ0A, RZ1A, sgn).cut(xc(0, zl, 1.7, -COL - RAIL_D - 1, COL + RAIL_D + 1))

def to_post(sol):                    # a baseline solid built round the baseline foot -> post frame
    return sol.translate((-cc.XA, 0, -TIBA - cc.FLOOR))

def brush():                         # EXAMPLE tool, PLACEHOLDER: block on rail A
    return rbox(COL + 0.2, COL + 9.0, -10, 10, RZ0A, RZ1A, 1.5).cut(slot_x(COL, 0, RZ0A - 1, RZ1A + 1))

def bristles():
    return box(COL + 9.0, COL + 19.0, -9, 9, RZ0A + 1.5, RZ1A - 1.5)

def tray():                          # EXAMPLE, PLACEHOLDER: open tray on the lid, chassis frame
    return (rbox(-TRAY_HL, TRAY_HL, -TRAY_HW, TRAY_HW, DZ1, DZ1 + TRAY_H, 4.0)
            .cut(rbox(-TRAY_HL + 1.6, TRAY_HL - 1.6, -TRAY_HW + 1.6, TRAY_HW - 1.6, DZ1 + 1.6, DZ1 + TRAY_H + 1, 2.5)))

# ---------------------------------------------------------------- assembly
GROUPS_A = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"), shin=("shin_a", "wservo", "keepers"),
                post=("post", "rail_a", "rail_b", "whorn", "boot_a"))
ORDER = ("fixed", "coxa", "thigh", "shin", "post")
PAIRS_A = tuple((a, b) for i, a in enumerate(ORDER) for b in ORDER[i + 1:])
BODY = sk.BODY
PRINTED = (("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("shin_a", 2), ("post", 2))
I4, FLIP = np.eye(4), Rz(180.0)
grip = lambda k: (("g_base", I4), ("g_servo", I4), (f"g_finger_{k}", I4), (f"g_pad_{k}", I4), ("g_palm", I4))
GRIP_HELD = grip("hold") + (("brick", I4),)
BRUSH_B = (("brush", FLIP), ("bristles", FLIP))
STEEL = sk.STEEL
COLOURS = dict(sk.COLOURS, shin_a=sk.COLOURS["shin"], post="#e2679f", rail_a="#f2c230", rail_b="#f2c230", boot_a="#141416", wservo="#2f5fc0", whorn="#c4c7cb",
               keepers=STEEL, g_servo="#2f5fc0", g_base="#f2c230", g_palm="#141416", brick="#c8372d", brush="#7fb2e5", bristles="#3b3f46", tray="#7fb2e5")
for _k in ("stow", "open", "hold"):
    COLOURS[f"g_finger_{_k}"], COLOURS[f"g_pad_{_k}"] = "#e9e4d8", "#141416"
lc.ROUGH.update(boot_a=0.5, g_palm=0.5, brick=0.18, whorn=0.15, keepers=0.15, bristles=0.6)

def arm_mats(theta, alpha, psi, rho=0.0):
    m = sk.leg_mats(theta, alpha, psi)
    m["post"] = m["shin"] @ Rz(rho)
    return m

def arm_items(P, sy, pose, tools=()):
    S, m = P @ np.diag([1.0, sy, 1.0, 1.0]), arm_mats(*pose)
    palm = any(n == "g_palm" for n, _ in tools)
    items = [(n, S @ m[g]) for g in ORDER for n in GROUPS_A[g] if not (palm and n == "boot_a")]
    return items + [(n, S @ m["post"] @ M) for n, M in tools]

def rear_items(P, sy, pose, hook=False):
    S, m = P @ np.diag([-1.0, sy, 1.0, 1.0]), sk.leg_mats(*pose)
    return [(n, S @ m[g]) for g, names in sk.GROUPS.items() for n in names] + ([("hook", S @ m["shin"])] if hook else [])

def robot_items(fl=None, fr=None, rear=(SPLAY, A0, PSI0), dx=0.0, dz=-FLOOR, tl=(), tr=(), hook=False, extra=()):
    P = Tr(dx, 0, dz)
    fl = fl or (SPLAY, AF, PSIF, 0.0)
    fr = fr or (SPLAY, AF, PSIF, 0.0)
    return ([(n, P) for n in BODY + tuple(extra)] + arm_items(P, 1.0, fl, tl) + arm_items(P, -1.0, fr, tr)
            + rear_items(P, 1.0, rear, hook) + rear_items(P, -1.0, rear))

def build():
    s, files, info, pts = sk.build()                                       # every stock solid, as the stock script makes it
    brick = lg.brick(lg.PALM_X + 0.2)
    ang = dict(stow=lg.STOW, open=lg.OPEN, hold=float(lg.close_on(brick, 60)))
    mine = dict(shin_a=shin_a(), wservo=wservo(), keepers=keepers(), post=post(), rail_a=rail(1.0), rail_b=rail(-1.0), whorn=whorn(), boot_a=to_post(cc.boot()),
                g_base=to_post(lg.base()), g_servo=to_post(lg.servo()), g_palm=to_post(lg.palm()), brick=to_post(brick), brush=brush(), bristles=bristles(), tray=tray())
    for k, a in ang.items():
        mine[f"g_finger_{k}"], mine[f"g_pad_{k}"] = to_post(lg.finger(a)), to_post(lg.pad(a))
    for name, sol in mine.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"sla_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]
    s.update(mine)
    return s, files, info, pts, ang

# ---------------------------------------------------------------- clash checks for the arm leg
def arm_placed(s, pose, tools=()):
    m = arm_mats(*pose)
    palm = any(n == "g_palm" for n, _ in tools)
    out = {}
    for g in ORDER:
        d = {n: tf(s[n], m[g]) for n in GROUPS_A[g] if not (palm and n == "boot_a")}
        if g == "post":
            d.update({n: tf(s[n], m[g] @ M) for n, M in tools})
        out[g] = boxed(d)
    return out

def arm_hits(s, body, pose, others=None, tools=(), only=None):
    """What the front left arm leg touches at pose (theta, alpha, psi, rho): its own groups pair by pair, the chassis, `others`."""
    g = arm_placed(s, pose, tools)
    out = []
    for a, b in (only or PAIRS_A):
        out += hits(g[a], g[b])
    if only is None:
        for a in ORDER[1:]:
            out += hits(g[a], body)
            if others:
                out += hits(g[a], others)
    return out

def stance_others(s, floor=False):
    """The other legs standing in the drawn pose (front right arm leg, rear left stock leg), optionally the floor."""
    fa = {n: v for g in arm_placed(s, (SPLAY, AF, PSIF, 0.0)).values() for n, v in g.items()}
    fs = {n: v for g in sk.leg_placed(s, SPLAY, A0, PSI0).values() for n, v in g.items()}
    d = {f"front right {n}": v[0].mirror("XZ") for n, v in fa.items()}
    d.update({f"rear left {n}": v[0].mirror("YZ") for n, v in fs.items()})
    if floor:
        d["floor"] = box(-500, 500, -500, 500, FLOOR - 30.0, FLOOR - 0.3)
    return boxed(d)

def first_clear(cands, test, tries=40):
    for n, r in enumerate(cands[:tries]):
        if not test(r):
            return dict(r, tried=n + 1)
    return None

# ---------------------------------------------------------------- kinematics of the arm leg (leg frame: r outward, z up)
def shin_dir(alpha, psi):            # direction the stick points, as an angle above the outward level
    return math.radians(alpha - psi)

def psi_on_floor(alpha, floor, tib=TIBA):
    """Ankle angle that puts the rubber tip (8.5 mm ball) on a floor at leg-frame height `floor`, shin leaning outward. None if it cannot."""
    sv = (floor + 8.5 - KZ - FEM * math.sin(math.radians(alpha))) / (tib - 8.5)
    return None if abs(sv) > 1 else alpha - math.degrees(math.asin(sv))

def ball(alpha, psi, tib=TIBA):      # centre of the tip's ball
    d = shin_dir(alpha, psi)
    a = math.radians(alpha)
    return XK + FEM * math.cos(a) + (tib - 8.5) * math.cos(d), KZ + FEM * math.sin(a) + (tib - 8.5) * math.sin(d)

def arm_stance(pts, krange, arange, floor):
    """Every pose (0.5 deg in the knee) that stands the arm leg's tip on `floor` with 5 mm under the thigh and 1.5 mm under the shin's hard parts."""
    Pt = np.vstack([pts[n] for n in GROUPS_A["thigh"]])
    Ps = np.vstack([pts[n] for n in ("shin_a", "wservo", "post", "rail_a", "rail_b")])
    out = []
    for al in np.arange(krange[0], krange[1] + 0.01, 0.5):
        ps = psi_on_floor(al, floor)
        if ps is None or not (arange[0] <= ps <= arange[1]):
            continue
        zt, zs = mv(M_thigh(al), Pt)[:, 2], mv(M_shin(al, ps), Ps)[:, 2]
        if zt.min() < floor + 5.0 or zs.min() < floor + 1.5:
            continue
        fx = ball(al, ps)[0]
        if fx <= XK:
            continue
        out.append(dict(alpha=float(al), psi=float(ps), floor=float(floor), top=float(max(zt.max(), zs.max())), reach=float(fx),
                        tq=float(ROBOT_KG / 2 * (fx - XK) / 10.0), lean=float(90.0 + al - ps)))
    return out

def step_height(al0, ps0, krange, arange, tib):
    """How far the tip can be lifted straight up (same distance from the hip axis) from a standing pose, inside the clear knee and ankle ranges."""
    r0, z0 = ball(al0, ps0, tib)
    best = 0.0
    for h in np.arange(0.5, 120.0, 0.5):
        dx, dz = r0 - XK, z0 + h - KZ
        D = math.hypot(dx, dz)
        if D > FEM + tib - 8.5 or D < abs(FEM - (tib - 8.5)):
            break
        al = math.degrees(math.atan2(dz, dx) + math.acos((FEM ** 2 + D ** 2 - (tib - 8.5) ** 2) / (2 * FEM * D)))
        ps = 180.0 - math.degrees(math.acos((FEM ** 2 + (tib - 8.5) ** 2 - D ** 2) / (2 * FEM * (tib - 8.5))))
        if not (krange[0] <= al <= krange[1] and arange[0] <= ps <= arange[1]):
            break
        best = h
    return best

def fold_front(s, body, pts, krange, arange, xr, yr, zr):
    """Front (arm) legs folded, robot on its belly; the rear legs stay in the stock fold (their extents xr, yr, zr). Grid 5 x 5 x 4 deg,
    each leg inside its own quarter of the plan, solid clash check. -> lowest pose within 3 % of the smallest rectangle, and the smallest."""
    Pc = np.vstack([pts[n] for n in GROUPS_A["coxa"]])
    Pt = np.vstack([pts[n] for n in GROUPS_A["thigh"]])
    Ps = np.vstack([pts[n] for n in GROUPS_A["shin"] + GROUPS_A["post"]])
    th = np.radians(np.arange(-30.0, 181.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    als = sorted(set(list(np.arange(math.ceil(krange[0] / 5) * 5, krange[1] + 0.01, 5.0)) + [float(krange[1])]))
    pss = sorted(set(list(np.arange(math.ceil(arange[0] / 4) * 4, arange[1] + 0.01, 4.0)) + [float(arange[0]), float(arange[1])]))
    for al in als:
        Qt = mv(M_thigh(al), Pt)
        for ps in pss:
            Q = np.vstack([Pc, Qt, mv(M_shin(al, ps), Ps)])
            if Q[:, 2].min() < ZF0:
                continue
            ztop = max(Q[:, 2].max(), DZ1, zr)
            X = XH + ct * Q[:, 0] - st * Q[:, 1]
            Y = YH + st * Q[:, 0] + ct * Q[:, 1]
            for i in np.nonzero((X.min(1) >= 1.0) & (Y.min(1) >= 1.0))[0]:
                ln, wd = max(NX + RAIL_D, X[i].max()) + max(XE, xr), 2 * max(YH + OFF, Y[i].max(), yr)
                cands.append((ln * wd, ztop - ZF0, len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(ztop - ZF0))))
    cands.sort()
    test = lambda r: arm_hits(s, body, (r["theta"], r["alpha"], r["psi"], 0.0))
    fmin = first_clear([k[3] for k in cands], test, 80)
    near = sorted([k for k in cands if k[0] <= 1.03 * fmin["length"] * fmin["width"]], key=lambda k: (round(k[1]), k[0]))
    low = first_clear([k[3] for k in sorted(cands, key=lambda k: (round(k[1]), k[0]))], test, 80)    # the lowest fold, whatever its plan
    return first_clear([k[3] for k in near], test, 80), fmin, low

def workspace(s, body, others, pts, R):
    """The front left leg as an arm, the other three feet in the drawn stance. Grid 2 deg hip x 3 x 3 deg knee and ankle inside the clear
    ranges; every reported pose passed the solid clash check (own leg, chassis, the standing legs). Geometry only: no balance, no torque."""
    k0, k1 = R["knee"][:2]
    j0, j1 = R["ankle"][:2]
    t0, t1 = R["hip_arm"][:2]
    Pl = np.vstack([pts[n] for n in ("shin_a", "wservo", "post", "rail_a", "rail_b", "boot_a")])
    rows = []
    for al in np.arange(k0, k1 + 0.01, 3.0):
        for ps in np.arange(j0, j1 + 0.01, 3.0):
            Ms = M_shin(al, ps)
            if mv(Ms, Pl)[:, 2].min() < FLOOR - 0.2:
                continue
            tip, plate = Ms @ np.array([0, 0, -TIBA, 1.0]), Ms @ np.array([0, 0, PLATE, 1.0])
            rows.append(dict(alpha=float(al), psi=float(ps), tr=float(tip[0]), tz=float(tip[2] - FLOOR), pr=float(plate[0]), pz=float(plate[2] - FLOOR)))
    out = {}
    hit = lambda th, rho=0.0, tools=(), bd=body: (lambda r: arm_hits(s, bd, (th, r["alpha"], r["psi"], rho), others, tools))
    out["touch"] = first_clear(sorted(rows, key=lambda r: -r["tz"]), hit(SPLAY))
    out["plate_high"] = first_clear(sorted(rows, key=lambda r: -r["pz"]), hit(SPLAY))
    thf = min(max(0.0, t0), t1)                                            # straight ahead if the hip gets there
    out["forward"] = first_clear(sorted(rows, key=lambda r: -r["pr"]), hit(thf))
    out["forward"]["theta"] = thf
    out["forward"]["ahead"] = XH + out["forward"]["pr"] * math.cos(math.radians(thf)) - (NX + RAIL_D)
    # --- the floor ahead of the nose: tip on the floor, wrist turned so the jaw faces the centre line (rho -90)
    fl = []
    for al in np.arange(k0, k1 + 0.01, 1.0):
        ps = psi_on_floor(al, FLOOR)
        if ps is None or not (j0 <= ps <= j1):
            continue
        if mv(M_shin(al, ps), Pl)[:, 2].min() < FLOOR - 0.2:
            continue
        fl.append(dict(alpha=float(al), psi=float(ps), r=float(ball(al, ps)[0]), lean=float(90.0 + al - ps)))
    out["floor_r"] = [min(f["r"] for f in fl), max(f["r"] for f in fl)]
    for key, lim in (("floor_any", 90.0), ("floor_30", 30.0)):
        best = None
        for th in np.arange(t0, min(t0 + 40.0, t1) + 0.01, 2.0):           # hip turned in as far as it goes first
            a = math.radians(th)
            c2 = []
            for f in fl:
                if abs(f["lean"]) > lim:
                    continue
                X, Y = XH + f["r"] * math.cos(a), YH + f["r"] * math.sin(a)
                if X <= NX + RAIL_D:
                    continue
                c2.append(dict(f, theta=float(th), X=float(X), Y=float(Y), jawX=float(X + GRASP[0] * math.sin(a)), jawY=float(Y - GRASP[0] * math.cos(a))))
            c2.sort(key=lambda r: r["jawY"])
            got = first_clear(c2, lambda r: arm_hits(s, body, (r["theta"], r["alpha"], r["psi"], -90.0), others, grip("open")), 4)
            if got and (best is None or got["jawY"] < best["jawY"]):
                best = got
            if best and th > best["theta"] + 6:
                break
        out[key] = best
    # --- the lid tray: a held brick over the tray, 12 mm above its rim, jaw opening as far downward as the wrist allows
    body_t = dict(body, **boxed({"tray": s["tray"]}))
    tc = []
    for th in np.arange(t0, t1 + 0.01, 2.0):
        Mh = Tr(XH, YH, 0) @ Rz(th)
        for r in rows:
            Ms = Mh @ M_shin(r["alpha"], r["psi"])
            for rho in (0.0, 180.0, 90.0, -90.0):
                Mp = Ms @ Rz(rho)
                g = Mp @ np.array([GRASP[0], 0, GRASP[1], 1.0])
                if abs(g[0]) > TRAY_HL - 12 or abs(g[1]) > TRAY_HW - 12 or g[2] < DZ1 + TRAY_H + 12:
                    continue
                tc.append(dict(r, theta=float(th), rho=rho, gx=float(g[0]), gy=float(g[1]), gz=float(g[2] - DZ1), down=float(-Mp[2, 0])))
    tc.sort(key=lambda r: (-round(r["down"], 1), r["gz"]))
    out["tray_n"] = len(tc)
    out["tray"] = first_clear(tc, lambda r: arm_hits(s, body_t, (r["theta"], r["alpha"], r["psi"], r["rho"]), others, GRIP_HELD), 60)
    return out

def lid_space(s, pts, hip_f, hip_r, knee_f, knee_r, stock_front=False):
    """Largest rectangle on the lid that nothing on a leg passes over, legs swung through their whole clear hip range.
    Each leg part is cut off at lid level, its outline seen from above is swept in 1 deg steps; 1 mm margin. Two cases:
    legs in the drawn posture, and knees anywhere in their clear range (thigh parts only; the shin is then outboard or is the arm itself)."""
    half = box(-400, 400, -400, 400, DZ1 + 0.05, DZ1 + 400)
    def outline(sol, M):
        part = tf(sol, M).intersect(half)
        if part.val().Volume() < 0.5:
            return np.zeros((0, 2))
        vs, _ = part.val().tessellate(0.05, 0.2)
        xy = np.array([[v.x, v.y] for v in vs])
        h = xy[ConvexHull(xy).vertices]
        seg = [h[i] + (h[(i + 1) % len(h)] - h[i]) * t for i in range(len(h)) for t in np.linspace(0, 1, max(2, int(np.linalg.norm(h[(i + 1) % len(h)] - h[i])) + 1), endpoint=False)]
        return np.array(seg)
    def swept(P, t0, t1, sx):
        th = np.radians(np.arange(t0, t1 + 0.5, 1.0))[:, None]
        X, Y = XH + np.cos(th) * P[:, 0] - np.sin(th) * P[:, 1], YH + np.sin(th) * P[:, 0] + np.cos(th) * P[:, 1]
        X, Y = sx * X.ravel(), Y.ravel()
        return np.vstack([np.column_stack([X, Y]), np.column_stack([X, -Y])])
    def rect(C):
        best = None
        for b in np.arange(5.0, YW + 0.01, 0.5):
            near = C[np.abs(C[:, 1]) < b + 1.0]
            x1 = min([XE - 1 if b <= YG else XO] + ([near[near[:, 0] > 0, 0].min() - 1.0] if (near[:, 0] > 0).any() else []))
            x0 = max([-XE if b <= YG else -XO] + ([near[near[:, 0] < 0, 0].max() + 1.0] if (near[:, 0] < 0).any() else []))
            if best is None or (x1 - x0) * 2 * b > best[0]:
                best = ((x1 - x0) * 2 * b, float(x0), float(x1), float(b))
        return best[1:]
    out = {}
    for case in ("drawn", "knee"):
        Pf, Pr = [outline(s[n], I4) for n in GROUPS_A["coxa"]], [outline(s[n], I4) for n in sk.GROUPS["coxa"]]
        if case == "drawn":
            mf, mr = arm_mats(0, AF, PSIF), sk.leg_mats(0, A0, PSI0)
            H = np.linalg.inv(Tr(XH, YH, 0))
            if stock_front:
                Pf += [outline(s[n], H @ mr[g]) for g in ("thigh", "shin") for n in sk.GROUPS[g]]
            else:
                Pf += [outline(s[n], H @ mf[g]) for g in ("thigh", "shin", "post") for n in GROUPS_A[g]]
            Pr += [outline(s[n], H @ mr[g]) for g in ("thigh", "shin") for n in sk.GROUPS[g]]
        else:
            for P, (a0, a1) in ((Pf, knee_f), (Pr, knee_r)):
                for al in list(np.arange(a0, a1, 4.0)) + [a1]:
                    P += [outline(s[n], M_thigh(al)) for n in GROUPS_A["thigh"]]
        C = np.vstack([swept(np.vstack(Pf), hip_f[0], hip_f[1], 1.0), swept(np.vstack(Pr), hip_r[0], hip_r[1], -1.0)])
        out[case] = rect(C)
    return out

def centroid(sol):
    v = sol.val().Center()
    return np.array([v.x, v.y, v.z])

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS, ANG = build()
    body = boxed({n: s[n] for n in BODY})
    g_of = lambda n: info[n][0] / 1000 * NYLON
    Mf = dict(fixed=I4, coxa=I4, thigh=M_thigh(AF), shin=M_shin(AF, PSIF), post=M_shin(AF, PSIF))
    Mr = dict(coxa=I4, thigh=M_thigh(A0), shin=M_shin(A0, PSI0))
    lo, hi = sk.extent(PTS, robot_items())
    blo, bhi = sk.extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    flo, fhi = sk.extent(PTS, [(n, Mf[g]) for g in ORDER[1:] for n in GROUPS_A[g]])
    rlo, rhi = sk.extent(PTS, [(n, Mr[g]) for g in Mr for n in sk.GROUPS[g]])
    legtop = max(fhi[2], rhi[2]) - FLOOR
    a45 = math.radians(SPLAY)
    rf, rr = ball(AF, PSIF)[0], sk.XA0
    ffx, ffy, rfx, rfy = XH + rf * math.cos(a45), YH + rf * math.sin(a45), XH + rr * math.cos(a45), YH + rr * math.sin(a45)
    lean0 = 90.0 + AF - PSIF
    tq_f, tq_r = ROBOT_KG / 2 * (rf - XK) / 10.0, sk.torque(A0, PSI0)
    print(f"ARM LEG: two front legs with a fourth joint, a wrist ROLL about the shin's own axis; two stock rear legs. 14 servos: 12 leg servos + 2 wrist servos "
          f"(SC09 size, ASSUMED {wL} x {wW} x {wH} mm, {W_G:.0f} g, {W_KGCM} kg.cm, {W_TRAVEL:.0f} deg)")
    print(f"front shin: ankle to floor {TIBA:.0f} mm (stock {TIB:.0f}): {D0:.0f} under the ankle + servo {wH} + floor {wBOSS:.0f} + sleeve {SLV:.0f} + rail zone 22 + tip zone 17.5 + 1. "
          f"Drawn front stance: thigh {AF:+.0f} deg, shin {PSIF:.1f} deg from the thigh's line = leaning out {lean0:.1f} deg from vertical")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools)")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm, unchanged from stock (no chassis change)")
    print(f"stance: {ffx + rfx:.0f} long x {2 * ffy:.0f} wide at the front feet, {2 * rfy:.0f} wide at the rear feet (hips at {SPLAY:.0f} deg; front feet {rf:.0f} mm from their hip axes, rear {rr:.0f})")
    print(f"belly: {ZF0 - FLOOR:.1f} mm")
    print(f"body top: {bhi[2]:.1f} mm (deck)")
    print(f"leg top: {legtop:.1f} mm (knee servos; the front thigh and foot servo top out at {fhi[2] - FLOOR:.1f} as well, the rear leg at {rhi[2] - FLOOR:.1f})")
    print(f"leg height: {fhi[2] - flo[2]:.1f} mm for a front leg in the drawn pose, floor to top (rear, stock: {rhi[2] - rlo[2]:.1f})")
    grams, pieces = 0.0, 0
    for n, k in PRINTED:
        v, plo, phi = info[n]
        v += info["rail_nose"][0] if n == "tub" else info["rail_shin"][0] if n == "shin" else info["rail_a"][0] + info["rail_b"][0] if n == "post" else 0.0
        grams += k * v / 1000 * NYLON
        pieces += k
        print(f"    {n:6s} {v / 1000:6.2f} cm3 = {v / 1000 * NYLON:5.1f} g (x{k})   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm")
    g_shin_s = g_of("shin") + g_of("rail_shin")
    g_post = g_of("post") + g_of("rail_a") + g_of("rail_b")
    leg_f, leg_r = g_of("coxa") + g_of("link") + g_of("shin_a") + g_post, g_of("coxa") + g_of("link") + g_shin_s
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, whole robot ({len(PRINTED)} different); per front (arm) leg {leg_f:.0f} g in 4 pieces, per rear leg {leg_r:.0f} g in 3 pieces. "
          f"Servos: 12 x {cc.SERVO_G:.0f} + 2 x {W_G:.0f} = {12 * cc.SERVO_G + 2 * W_G:.0f} g")
    # --- clashes in the drawn pose
    others = stance_others(s)
    others_f = stance_others(s, floor=True)
    bad = arm_hits(s, body, (SPLAY, AF, PSIF, 0.0), others_f) + sk.pose_hits(s, body, SPLAY, A0, PSI0)
    bad += hits(body, body, skip=tuple({n, n} for n in body) + ({"tub", "rail_nose"},))[::2]
    bad += [f"walk gripper+brush: {h}" for h in arm_hits(s, body, (SPLAY, AF, PSIF, RHO_WALK), others_f, grip("stow") + BRUSH_B)]
    tray_b = boxed({"tray": s["tray"]})
    bad += hits(tray_b, body) + [h for g in arm_placed(s, (SPLAY, AF, PSIF, 0.0)).values() for h in hits(g, tray_b)]
    bad += [h for g in sk.leg_placed(s, SPLAY, A0, PSI0).values() for h in hits(g, tray_b)]
    print("clashes in the drawn pose (arm leg pair by pair incl. wrist servo, horn, keeper screws; against chassis, boards, the other legs, the floor; stock rear leg; "
          "gripper stowed at the walking wrist angle with a brush on the back rail; lid tray):", bad if bad else "none")
    # --- ranges, stances, fold, workspace: slow, so a render reuses the last check of the same geometry
    src = open(os.path.abspath(__file__)).read().split("if __name__")[0] + open(sk.__file__).read()
    key = hashlib.md5(src.encode()).hexdigest()
    cache = os.path.join(TMP, "sla_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        R = dict(key=key)
        # the stock leg (rear legs), with the stock script's own functions
        R["knee_s"] = sk.sweep(lambda x: sk.pose_hits(s, body, SPLAY, x, 90.0), A0)
        R["ankle_s"] = sk.sweep(lambda x: sk.pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        krs, ars = R["knee_s"][:2], R["ankle_s"][:2]
        R["hip_s"] = sk.sweep(lambda t: sk.pose_hits(s, body, t, A0, PSI0), SPLAY)
        R["crouch_s"] = sk.stance_search(s, body, PTS, info, krs, ars, "crouch")
        R["tall_s"] = sk.stance_search(s, body, PTS, info, krs, ars, "tall")
        R["fold_s"] = sk.fold_search(s, body, PTS, krs, ars)
        # the arm leg
        R["hip"] = sk.sweep(lambda t: arm_hits(s, body, (t, AF, PSIF, 0.0), others), SPLAY)
        R["hip_arm"] = sk.sweep(lambda t: arm_hits(s, body, (t, 40.0, 40.0, 0.0), others), SPLAY)
        R["knee"] = sk.sweep(lambda x: arm_hits(s, body, (SPLAY, x, 90.0, 0.0)), AF)
        R["ankle"] = sk.sweep(lambda x: arm_hits(s, body, (SPLAY, 20.0, x, 0.0), only=(("thigh", "shin"), ("thigh", "post"))), 80.0, span=235)
        R["ankle_drawn"] = sk.sweep(lambda x: arm_hits(s, body, (SPLAY, AF, x, 0.0)), PSIF, span=235)
        kr, ar = R["knee"][:2], R["ankle"][:2]
        R["wrist_bare"] = [a for a in range(-180, 180, 15) if arm_hits(s, body, (SPLAY, AF, PSIF, float(a)), others_f)]
        R["wrist_grip"] = [a for a in range(-180, 180, 5) if arm_hits(s, body, (SPLAY, AF, PSIF, float(a)), others_f, grip("stow"))]
        R["wrist_lift"] = [a for a in range(-180, 180, 15) if arm_hits(s, body, (SPLAY, 30.0, 60.0, float(a)), others_f, grip("stow"))]
        topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS_A["coxa"]))
        test = lambda r: arm_hits(s, body, (SPLAY, r["alpha"], r["psi"], 0.0))
        cs = arm_stance(PTS, kr, ar, R["crouch_s"]["floor"])
        R["crouch"] = first_clear(sorted([r for r in cs if r["tq"] <= RATED], key=lambda r: (round(max(r["top"], topfix) * 2) / 2, round(r["tq"], 1))), test)
        ts = arm_stance(PTS, kr, ar, R["tall_s"]["floor"])
        R["tall"] = first_clear(sorted([r for r in ts if r["tq"] <= RATED / 2], key=lambda r: r["tq"]), test)
        own = None                                                         # how tall the arm legs could stand on their own
        for fz in np.arange(R["tall_s"]["floor"], R["tall_s"]["floor"] - 60.0, -1.0):
            got = first_clear(sorted([r for r in arm_stance(PTS, kr, ar, fz) if r["tq"] <= RATED / 2], key=lambda r: r["tq"]), test, 10)
            if not got:
                break
            own = got
        R["tall_own"] = own
        R["narrow"] = None                                                 # the alternative stance: shin vertical, thigh raised
        an = math.degrees(math.asin((FLOOR + TIBA - KZ) / FEM))
        R["narrow"] = dict(alpha=an, psi=90.0 + an, clear=not arm_hits(s, body, (SPLAY, an, 90.0 + an, 0.0), others_f))
        fs = R["fold_s"][1]
        e0, e1 = sk.extent(PTS, [(n, sk.leg_mats(fs["theta"], fs["alpha"], fs["psi"])[g]) for g in ("coxa", "thigh", "shin") for n in sk.GROUPS[g]])
        R["fold"] = fold_front(s, body, PTS, kr, ar, float(e1[0]), float(e1[1]), float(e1[2]))
        R["ws"] = workspace(s, body, others, PTS, R)
        R["lid"] = lid_space(s, PTS, R["hip"][:2], R["hip_s"][:2], kr, krs)
        R["lid_c"] = lid_space(s, PTS, (R["hip"][0], min(R["hip"][1], R["hip_s"][1])), R["hip_s"][:2], kr, krs)
        R["lid_s"] = lid_space(s, PTS, R["hip_s"][:2], R["hip_s"][:2], krs, krs, stock_front=True)
        # the baseline gripper on rail A: every part against the leg, finger swept from closed to stowed, wrist at 0 and at the walking angle
        gb = []
        a_closed = int(lg.close_on(lg.palm(), 30, (lg.base(),)))
        for lab, pose in (("standing", (SPLAY, AF, PSIF, RHO_WALK)), ("lifted", (SPLAY, 30.0, 60.0, 0.0)), ("lifted", (SPLAY, 30.0, 60.0, 90.0)),
                          ("lifted", (SPLAY, 30.0, 60.0, -90.0)), ("lifted", (SPLAY, 30.0, 60.0, 180.0))):
            for a in list(range(a_closed, int(lg.STOW) + 1, 10)) + [int(lg.STOW)]:
                s["g_finger_x"], s["g_pad_x"] = to_post(lg.finger(a)), to_post(lg.pad(a))
                fl_ = others_f if lab == "standing" else others
                gb += [f"{h} at finger {a}, {lab}, wrist {pose[3]:.0f}" for h in arm_hits(s, body, pose, fl_, grip("x"))]
        R["gripper"] = [float(a_closed), gb]
        json.dump(R, open(cache, "w"), default=float)
    h0, h1, hs0, hs1 = R["hip"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_drawn"]
    krs, ars = R["knee_s"][:2], R["ankle_s"][:2]
    cr, tl, crs, tls, (fo, fmin, flow), fos, ws = R["crouch"], R["tall"], R["crouch_s"], R["tall_s"], R["fold"], R["fold_s"][1], R["ws"]
    topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS_A["coxa"]))
    print(f"hip swing: {SPLAY - h0:.0f} deg forward and {h1 - SPLAY:.0f} deg backward of the drawn pose for a front (arm) leg (theta {h0:+.0f} to {h1:+.0f}, other legs standing). "
          f"Raised as an arm (thigh +40, shin level): theta {R['hip_arm'][0]:+.0f} to {R['hip_arm'][1]:+.0f}")
    print(f"    stops forward on {', '.join(hs0) or 'nothing'}; backward on {', '.join(hs1) or 'nothing'}")
    print(f"knee range: {k0:+.0f} to {k1:+.0f} deg from level = {k1 - k0:.0f} deg, front leg (rear, stock, recomputed here: {krs[0]:+.0f} to {krs[1]:+.0f})")
    print(f"    stops below on {', '.join(ks0) or 'nothing'}; above on {', '.join(ks1) or 'nothing'}")
    print(f"ankle range: {j0:+.0f} to {j1:+.0f} deg from straight = {j1 - j0:.0f} deg, front leg against its own thigh (rear, stock, recomputed: {ars[0]:+.0f} to {ars[1]:+.0f} = {ars[1] - ars[0]:.0f})")
    print(f"    stops on {', '.join(js0) or 'nothing'} and on {', '.join(js1) or 'nothing'}; with the thigh at the drawn angle: {d0:+.0f} to {d1:+.0f}, stops on {', '.join(ds0) or 'nothing'} and {', '.join(ds1) or 'nothing'}")
    def arcs(blocked, step):
        ok = [a for a in range(-180, 180, step) if a not in blocked]
        if not blocked:
            return "all round"
        if not ok:
            return "nothing"
        runs, cur = [], [ok[0]]
        for a in ok[1:]:
            if a == cur[-1] + step:
                cur.append(a)
            else:
                runs.append(cur)
                cur = [a]
        runs.append(cur)
        if len(runs) > 1 and runs[0][0] == -180 and runs[-1][-1] == 180 - step:
            runs[0] = runs.pop() + runs[0]
        return ", ".join(f"{r[0]:+d} to {r[-1]:+d}" for r in runs) + f" ({len(ok) * step} deg of 360, {step} deg steps)"
    wg = R["wrist_grip"]
    print(f"wrist range: {W_TRAVEL:.0f} deg of servo travel (ASSUMED), nothing printed limits it. Bare post, standing: clear {arcs(R['wrist_bare'], 15)}. "
          f"With the baseline gripper stowed, leg standing in the drawn pose: clear {arcs(wg, 5)}; leg lifted (thigh +30, shin 60): clear {arcs(R['wrist_lift'], 15)}. "
          f"One 300 deg window centred on rho -45 covers 0 (rail A up and out: walking), -90 (jaw to the centre line), +90 and 180 (rail B up)")
    print(f"knee torque: {tq_f:.1f} kg.cm on a front leg, {tq_r:.1f} on a rear leg, standing in a trot (two feet down, {ROBOT_KG} kg) against {RATED:.0f}")
    hc = max(crs["h"], max(cr["top"], topfix) - cr["floor"]) if cr else float("nan")
    print(f"lowest crouch: {hc:.1f} mm overall, 5 mm under the belly. Rear legs as stock (thigh {crs['alpha']:+.0f}, shin {crs['psi']:.1f}); front legs thigh {cr['alpha']:+.1f} deg, shin {cr['psi']:.1f} deg, "
          f"leaning out {cr['lean']:.0f} deg, feet {cr['reach']:.0f} mm from the hip axes, knee torque {cr['tq']:.1f} kg.cm in a trot. Rear: the stock grid search; front: every knee angle in 0.5 deg steps "
          f"with the ankle solved for the same floor, lowest top then lowest torque, solid clash check (candidate {cr['tried']})")
    if tl:
        print(f"tallest stand: belly {tls['belly']:.1f} mm, set by the stock rear legs (knee {tls['alpha']:+.0f}, torque {tls['tq']:.1f}); the front legs match it with thigh {tl['alpha']:+.1f}, shin {tl['psi']:.1f} deg, "
              f"knee torque {tl['tq']:.1f} kg.cm (limit {RATED / 2:.1f}). On their own the arm legs could stand with the belly at {ZF0 - R['tall_own']['floor']:.0f} mm")
    else:
        print(f"tallest stand: the front legs CANNOT match the stock rear legs' {tls['belly']:.1f} mm inside half the knee rating; on their own: {R['tall_own']}")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm seen from above, {fo['h']:.0f} mm high, resting on the belly; front hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f} deg; "
          f"rear legs in the stock fold ({fos['length']:.0f} x {fos['width']:.0f} x {fos['h']:.0f} for an all-stock robot). Smallest rectangle {fmin['length']:.0f} x {fmin['width']:.0f} at {fmin['h']:.0f} high. "
          f"Front grid 5 x 5 x 4 deg, each leg in its own quarter, solid clash check (candidates {fmin['tried']} and {fo['tried']})")
    print(f"    lowest fold the front legs find: {flow['length']:.0f} x {flow['width']:.0f} mm from above, {flow['h']:.0f} mm high (front hips {flow['theta']:+.0f}, thighs {flow['alpha']:+.0f}, shins {flow['psi']:+.0f}); "
          f"the 103 mm front shin cannot tuck under the thigh like the stock 80 mm one, so the arm legs choose between a small plan and a low fold")
    ga, gall = R["gripper"]
    gfl = sorted({int(h.split(" at finger ")[1].split(",")[0]) for h in gall if "/floor" in h})
    gbad = [h for h in gall if "/floor" not in h]
    print(f"gripper: {'yes, unchanged, palm tip included' if not gbad else 'no or limited: ' + ', '.join(gbad[:8])} (baseline base, micro servo, palm tip, finger swept from {ga:.0f} to {lg.STOW:.0f} deg in 10 deg steps "
          f"against the arm leg, the chassis and the other legs: standing at wrist {RHO_WALK:.0f}, and lifted (thigh +30, shin 60) at wrist 0, +90, -90, 180). It rides on rail A of the turning post, "
          f"so the foot tip is still its palm. The rear legs take it as stock")
    if gfl:
        print(f"    standing on the floor, the finger meets the floor at {', '.join(map(str, gfl))} deg (it closes on the floor only with the foot lifted, as the baseline)")
    # --- reach, payload
    straight = j0 <= 0.0 <= j1
    wt = ws["touch"]
    print(f"reach: foot tip {XK + FEM + TIBA:.0f} mm from the hip axis with the leg straight{'' if straight else ' (NOT reachable: ankle range)'} (stock {STOCK['reach']:.0f}); "
          f"highest point a front foot touches with the other three feet in the drawn stance: {wt['tz']:.0f} mm above the floor (thigh {wt['alpha']:+.0f}, shin {wt['psi']:+.0f}; geometry only)")
    cen = {n: centroid(s[n]) for n in ("link", "foot", "shin", "rail_shin", "shin_a", "wservo", "post", "rail_a", "rail_b")}
    own_th = g_of("link") * cen["link"][0] + cc.SERVO_G * cen["foot"][0]                       # g.mm about the knee axis, leg stretched level
    own_a = own_th + (g_of("shin_a") * (FEM - cen["shin_a"][2]) + W_G * (FEM - cen["wservo"][2]) + g_post * (FEM - cen["post"][2]) + 5.0 * (FEM + TIBA - 20))
    own_s = own_th + g_shin_s * (FEM - cen["shin"][2]) + 2.0 * (FEM + TIB - 8)
    pay_a, pay_s = (RATED / 2 - own_a / 1e4) / ((FEM + TIBA) / 10), (RATED / 2 - own_s / 1e4) / ((FEM + TIB) / 10)
    print(f"payload: {pay_a * 1000:.0f} g at the foot tip, front leg stretched level, knee at half its rating ({RATED / 2:.1f} kg.cm, {own_a / 1e4:.2f} of it used by the leg's own weight); "
          f"stock leg by the same sum {pay_s * 1000:.0f} g. The knee is the weakest joint; a load on the roll axis puts nothing on the wrist")
    # --- the wrist numbers
    gm = [(g_of("g_base"), centroid(s["g_base"])[0]), (lg.SERVO_G, centroid(s["g_servo"])[0]), (g_of("g_finger_stow") + 1.0, centroid(s["g_finger_hold"])[0])]
    g_grip = sum(m for m, _ in gm) + 2.0
    t_own, t_obj = sum(m * x for m, x in gm) / 1e4, OBJ_G * GRASP[0] / 1e4
    t_far = OBJ_G * 40.0 / 1e4
    print(f"wrist torque: {OBJ_G:.0f} g object in the gripper, shin level, jaw sideways (worst case): object {t_obj:.3f} + gripper's own imbalance {t_own:.3f} = {t_obj + t_own:.3f} kg.cm "
          f"against {W_KGCM} = margin x{W_KGCM / (t_obj + t_own):.0f} (x{W_KGCM / 2 / (t_obj + t_own):.0f} at half rating). Object centre {GRASP[0]:.0f} mm off the roll axis; "
          f"held 40 mm off the axis: {t_far + t_own:.3f} kg.cm, margin x{W_KGCM / (t_far + t_own):.0f}. With the shin vertical the wrist carries no gravity load at all. "
          f"Wrist at half rating would hold {((W_KGCM / 2 - t_own) / (GRASP[0] / 10)) * 1000:.0f} g in the jaw, more than the knee allows")
    below_s = g_shin_s
    below_a = g_of("shin_a") + g_post + W_G + 3.5
    print(f"below the ankle: {below_a:.0f} g on an arm leg (fixed shin {g_of('shin_a'):.1f} + post with two rails {g_post:.1f} + wrist servo {W_G:.0f} + horn, 2 M3 keepers, 2 M2: about 3.5) "
          f"against {below_s:.0f} g stock = +{below_a - below_s:.0f} g per arm leg, +{2 * (below_a - below_s):.0f} g on the robot; the baseline gripper adds about {g_grip:.0f} g more on the leg that carries it")
    # --- walking loads past the wrist
    lean = math.radians(lean0)
    s_b, a_b = SLV - 4.0, TIBA - DS1 + 2.0                                 # spacing of the two bearing lands; tip below the lower land
    side = ROBOT_KG / 2 * math.sin(lean)
    fr_b = MU_NYLON * (side * (a_b + s_b) / s_b + side * a_b / s_b) * JR / 10 + MU_NYLON * ROBOT_KG / 2 * math.cos(lean) * (wBR + 0.4 + JR) / 2 / 10
    scrub = MU_FLOOR * ROBOT_KG / 2 * 8.5 * math.sin(lean) / 10
    play = 0.2 + 2 * 0.2 / s_b * a_b
    print(f"walking load path: foot -> post -> thrust face ({wBR + 0.4:.1f} to {JR:.0f} mm radius) and {SLV:.0f} mm sleeve -> fixed shin. The horn floats 0.2 mm in its pocket, the keeper screws carry only pull-out. "
          f"The servo sees torque about the shin axis only: the tip's contact point is {8.5 * math.sin(lean):.1f} mm off that axis in the drawn stance, so full floor grip (mu {MU_FLOOR}) can twist the post with "
          f"{scrub:.2f} kg.cm = {100 * scrub / W_KGCM:.0f} % of the wrist's rating; the loaded bearing's own friction (mu {MU_NYLON}, ASSUMED) is {fr_b:.2f} kg.cm, so it holds that before the gears do. "
          f"Printed bearing play at the foot tip: +-{play:.1f} mm with the drawn 0.2 mm clearance")
    # --- workspace
    wf, wp, wa, w30, wtr = ws["forward"], ws["plate_high"], ws["floor_any"], ws["floor_30"], ws["tray"]
    nose = NX + RAIL_D
    print(f"workspace (front left leg as an arm, three feet in the drawn stance, geometry only; tool plate = middle of the rails): "
          f"farthest forward {wf['ahead']:.0f} mm ahead of the nose at {wf['pz']:.0f} mm above the floor (hip {wf['theta']:+.0f}, thigh {wf['alpha']:+.0f}, shin {wf['psi']:+.0f}); "
          f"highest {wp['pz']:.0f} mm above the floor (thigh {wp['alpha']:+.0f}, shin {wp['psi']:+.0f}), foot tip {wt['tz']:.0f}")
    for lab, w in (("any lean", wa), ("shin within 30 deg of vertical", w30)):
        if w:
            print(f"    floor ahead of the nose, {lab}: foot tip on the floor {w['X'] - nose:.0f} mm ahead of the nose, {w['Y']:.0f} mm left of the centre line (hip {w['theta']:+.0f}, thigh {w['alpha']:+.0f}, lean {w['lean']:.0f}); "
                  f"wrist at -90 puts the jaw centre {w['jawY']:+.0f} mm from the centre line, {w['jawX'] - nose:.0f} mm ahead of the nose. {'The jaw REACHES the centre line' if w['jawY'] <= 0 else 'The jaw stops short of the centre line'}; the foot alone does not")
        else:
            print(f"    floor ahead of the nose, {lab}: no clear pose found")
    print(f"    the tip can stand on the floor between {ws['floor_r'][0]:.0f} and {ws['floor_r'][1]:.0f} mm from its hip axis. The nose camera is NOT drawn in the stock chassis: assumed on the centre line at the nose")
    if wtr:
        print(f"    lid tray: yes. A held brick gets over the tray at X {wtr['gx']:+.0f}, Y {wtr['gy']:+.0f}, {wtr['gz']:.0f} mm above the lid ({wtr['gz'] - TRAY_H:.0f} over the rim): hip {wtr['theta']:+.0f}, thigh {wtr['alpha']:+.0f}, shin {wtr['psi']:+.0f}, wrist {wtr['rho']:+.0f}; "
              f"the jaw's open side points {math.degrees(math.acos(max(-1, min(1, wtr['down'])))):.0f} deg from straight down. {ws['tray_n']} grid poses reach, candidate {wtr['tried']} passed the solid check with gripper and brick")
    else:
        print(f"    lid tray: NO clear pose found ({ws['tray_n']} grid poses put the brick over the tray, none of the 60 tried passed the solid check)")
    lvl = [al for al in np.arange(k0, k1 + 0.01, 1.0) if j0 <= 90.0 + al <= j1]
    print(f"    level carrying WITHOUT a pitch wrist: the ankle can hold the shin vertical while the knee goes from {min(lvl):+.0f} to {max(lvl):+.0f} deg = {FEM * (math.sin(math.radians(max(lvl))) - math.sin(math.radians(min(lvl)))):.0f} mm of lift on one arc; "
          f"off that arc, and over the lid, the tool tilts with the shin")
    bal = lambda p, q: ((q[0] - p[0]) * (0 - p[1]) - (q[1] - p[1]) * (0 - p[0])) / math.hypot(q[0] - p[0], q[1] - p[1])
    print(f"    balance, NOT in the numbers above: with the front left foot lifted the chassis centre is {-bal((ffx, -ffy), (-rfx, rfy)):.0f} mm outside the triangle of the other three feet "
          f"(stock stance: on its edge), so the body must shift toward the rear right foot before an arm works")
    # --- lid space
    ld, lk = R["lid"]["drawn"], R["lid"]["knee"]
    room = legtop - bhi[2]
    fits = TRAY_HL <= min(-ld[0], ld[1]) and TRAY_HW <= ld[2] and TRAY_H <= room
    print(f"lid space: {ld[1] - ld[0]:.0f} x {2 * ld[2]:.0f} mm (X {ld[0]:+.0f} to {ld[1]:+.0f}) stays clear of everything the legs carry over the lid through the whole hip swing, legs in the drawn posture; "
          f"{lk[1] - lk[0]:.0f} x {2 * lk[2]:.0f} with the knees anywhere in their range. {room:.1f} mm above the lid before a payload stands higher than the leg top ({legtop:.1f}). "
          f"Tray drawn: {2 * TRAY_HL:.0f} x {2 * TRAY_HW:.0f} x {TRAY_H:.0f} mm, {'fits' if fits else 'DOES NOT FIT'}. An arm reaching the tray passes over this space on purpose")
    lsd, lsk = R["lid_s"]["drawn"], R["lid_s"]["knee"]
    lcd, lck = R["lid_c"]["drawn"], R["lid_c"]["knee"]
    print(f"    the front hips' extra swing past stock (to {R['hip'][1]:+.0f} instead of {R['hip_s'][1]:+.0f}) carries the arm leg over the lid; with the front hips capped at {R['hip_s'][1]:+.0f} in firmware: "
          f"{lcd[1] - lcd[0]:.0f} x {2 * lcd[2]:.0f} (drawn posture), {lck[1] - lck[0]:.0f} x {2 * lck[2]:.0f} (knees anywhere)")
    print(f"    stock robot by the same sum: {lsd[1] - lsd[0]:.0f} x {2 * lsd[2]:.0f} (drawn posture), {lsk[1] - lsk[0]:.0f} x {2 * lsk[2]:.0f} (knees anywhere). "
          f"{'Same as stock: the lid space is set by the hip brackets and knee servos, which the arm leg keeps' if abs((ld[1] - ld[0]) * ld[2] - (lsd[1] - lsd[0]) * lsd[2]) < 20 else 'DIFFERENT from stock'}")
    # --- what the fourth joint costs
    st_a = step_height(AF, PSIF, (k0, k1), (j0, j1), TIBA)
    st_s = step_height(A0, PSI0, krs, ars, TIB)
    nw = R["narrow"]
    st_n = step_height(nw["alpha"], nw["psi"], (k0, k1), (j0, j1), TIBA)
    ntop = max(mv(M_thigh(nw["alpha"]), np.vstack([PTS[n] for n in GROUPS_A["thigh"]]))[:, 2].max(), topfix) - FLOOR
    print(f"cost of the fourth joint: shin +{TIBA - TIB:.0f} mm; ankle range {j1 - j0:.0f} deg against stock {ars[1] - ars[0]:.0f}; folded {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} against {fos['length']:.0f} x {fos['width']:.0f} x {fos['h']:.0f}; "
          f"front feet {rf - rr:.0f} mm further out, knee torque {tq_f:.1f} against {tq_r:.1f} kg.cm")
    print(f"walking clearance: in the drawn (wide) stance a front foot lifts {st_a:.0f} mm straight up inside its joint ranges (stock leg {st_s:.0f}); lowest hard part of the standing arm leg is "
          f"{min(mv(Mf['shin'], np.vstack([PTS[n] for n in ('shin_a', 'post', 'rail_a', 'rail_b')]))[:, 2]) - FLOOR:.1f} mm above the floor (stock {min(mv(Mr['shin'], np.vstack([PTS[n] for n in ('shin', 'rail_shin')]))[:, 2]) - FLOOR:.1f}); "
          f"a tool on the lower rail has {((KZ - FLOOR) - (TIBA - 17.5) * math.cos(lean)) / math.sin(lean) - COL - RAIL_D:.0f} mm from the rail face to the floor at its lower end, which is why the gripper walks on the upper side (wrist {RHO_WALK:.0f})")
    print(f"    narrow alternative, shin vertical as stock: thigh {nw['alpha']:+.1f} deg, {'clear' if nw['clear'] else 'CLASHES'}, front leg top {ntop:.1f} mm (+{ntop - legtop:.1f}), stance as stock, "
          f"but the foot then lifts only {st_n:.0f} mm straight up before the ankle reaches its stop")
    print(f"tool mount: nose rail as stock. Rear shins as stock (one 22 mm rail). Each arm leg: TWO standard dovetail rails back to back on the turning post, 22 mm usable each, 17.5 to 39.5 mm above the foot tip, "
          f"tool slides up from the foot end, one M3 lock screw per rail into a nut slid in from the side, plus the push-on tip (round, or the gripper's palm). Two tools at once per arm leg; the wrist picks which one faces the work")
    print(f"per leg: arm leg {leg_f:.0f} g printed in 4 pieces (stock hip bracket {g_of('coxa'):.1f}, stock thigh {g_of('link'):.1f}, fixed shin {g_of('shin_a'):.1f}, turning post {g_post:.1f}), no pin joints, one printed plain bearing, "
          f"37 screws (stock leg 32: 24 disc + 8 case, positions assumed; + 2 M2 ear, 2 M3 keeper, 1 horn), 1 extra servo (SC09 size) with its horn and lead. Rear leg: stock, {leg_r:.0f} g in 3 pieces")
    print("against stock:")
    S = STOCK
    for good, txt in ((True, f"reach {XK + FEM + TIBA:.0f} mm from the hip axis (stock {S['reach']:.0f})"),
                      (True, f"highest foot touch {wt['tz']:.0f} mm; tool turns {W_TRAVEL:.0f} deg about the shin (stock: none)"),
                      (True, f"tool mounts per front leg 2 (stock 1)"),
                      (hc <= S["crouch"] + 0.05, f"lowest crouch {hc:.1f} (stock {S['crouch']})"),
                      (legtop <= S["legtop"] + 0.05, f"leg top {legtop:.1f} (stock {S['legtop']})"),
                      (False, f"overall standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} (stock {S['overall'][0]} x {S['overall'][1]} x {S['overall'][2]})"),
                      (False, f"folded {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} (stock {S['folded'][0]} x {S['folded'][1]} x {S['folded'][2]})"),
                      (False, f"printed {grams:.0f} g in {pieces} pieces (stock {S['printed'][0]} in {S['printed'][1]}); arm leg {leg_f:.0f} g in 4 (stock {S['per_leg'][0]} in {S['per_leg'][1]}); 14 servos (stock 12)"),
                      (h0 <= SPLAY - S["hip"][0] and h1 >= SPLAY + S["hip"][1], f"hip swing {SPLAY - h0:.0f} / {h1 - SPLAY:.0f} (stock {S['hip'][0]} / {S['hip'][1]})"),
                      (k1 - k0 >= S["knee"][1] - S["knee"][0], f"knee range {k0:+.0f}..{k1:+.0f} (stock {S['knee'][0]:+d}..{S['knee'][1]:+d})"),
                      (j1 - j0 >= S["ankle"][1] - S["ankle"][0], f"ankle range {j0:+.0f}..{j1:+.0f} (stock {S['ankle'][0]:+d}..{S['ankle'][1]:+d})"),
                      (False, f"knee torque standing {tq_f:.1f} kg.cm on the front legs (stock {S['torque']})"),
                      (pay_a >= pay_s, f"payload at the foot tip {pay_a * 1000:.0f} g (stock leg {pay_s * 1000:.0f})"),
                      (False, f"weight below the ankle {below_a:.0f} g (stock {below_s:.0f}); a printed bearing with +-{play:.1f} mm of play now sits in the front legs' load path")):
        print(f"    {'better or equal' if good else 'worse':15s}: {txt}")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = (s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n].union(s["rail_a"]).union(s["rail_b"]) if n == "post" else s[n])
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    from PIL import Image
    def paste(name, parts, size=(1040, 780)):
        im = Image.new("RGB", size)
        for path, (x, y, w, h) in parts:
            im.paste(Image.open(path).convert("RGB").resize((w, h)), (x, y))
        out = os.path.join(TMP, name)
        im.save(out)
        return out
    walk = grip("stow") + BRUSH_B
    pick = w30 or wa
    pick_pose = (pick["theta"], pick["alpha"] + 5.0, pick["psi"], -90.0) if pick else (SPLAY, 20.0, 60.0, -90.0)
    # 1: whole robot. Left arm reaching to the floor ahead of the nose, right arm standing with gripper and brush, hook on a rear shin, tray on the lid
    t = (25, 0, 40)
    r1 = lc.shot("sla_r1.png", files, robot_items(fl=pick_pose, fr=(SPLAY, AF, PSIF, RHO_WALK), tl=GRIP_HELD, tr=walk, hook=True, extra=("tray",)),
                 cam=at(t, (0.80, 0.42, 0.44), 1120), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: side view standing and lowest crouch; folded from above; the drop over the lid tray
    crouch = robot_items(fl=(SPLAY, cr["alpha"], cr["psi"], 0.0), fr=(SPLAY, cr["alpha"], cr["psi"], 0.0), rear=(SPLAY, crs["alpha"], crs["psi"]), dx=190.0, dz=-crs["floor"])
    t = (0, 0, 42)
    pa = lc.shot("sla_r2a.png", files, robot_items(dx=-190.0) + crouch, cam=at(t, (0.0, -1.0, 0.16), 1900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(1040, 390))
    ff = (fo["theta"], fo["alpha"], fo["psi"], 0.0)
    fold = robot_items(fl=ff, fr=ff, rear=(fos["theta"], fos["alpha"], fos["psi"]), dz=-ZF0)
    t = (10, 0, 40)
    pb = lc.shot("sla_r2b.png", files, fold, cam=at(t, (0.0, -0.12, 1.0), 760), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    drop = (wtr["theta"], wtr["alpha"], wtr["psi"], wtr["rho"]) if wtr else pick_pose
    t = (-5, 15, 80)
    pc = lc.shot("sla_r2c.png", files, robot_items(fl=drop, tl=GRIP_HELD, extra=("tray",)), cam=at(t, (0.45, 0.70, 0.62), 820), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    r2 = paste("sla_r2.png", [(pa, (0, 0, 1040, 390)), (pb, (0, 390, 520, 390)), (pc, (520, 390, 520, 390))])
    # 3: one arm leg, two wrist positions
    def leg_view(name, al, ps, rho, tools):
        M = dict(fixed=I4, coxa=I4, thigh=M_thigh(al), shin=M_shin(al, ps), post=M_shin(al, ps) @ Rz(rho))
        palm = any(n == "g_palm" for n, _ in tools)
        items = [(n, M[g]) for g in ORDER for n in GROUPS_A[g] if not (palm and n == "boot_a")] + [(n, M["post"] @ T_) for n, T_ in tools]
        fl_ = (M_shin(al, ps) @ np.array([0, 0, -TIBA, 1.0]))[2] if abs(90 + al - ps) < 1 else FLOOR
        t = (62, 0, 0)
        return lc.shot(name, files, items, cam=at(t, (0.50, -0.78, 0.36), 470), target=t, fov=24, colours=COLOURS, floor=fl_, spp=spp, size=(520, 780))
    nwa = R["narrow"]["alpha"]
    la = leg_view("sla_r3a.png", AF, PSIF, RHO_WALK, walk)
    lb = leg_view("sla_r3b.png", nwa, 90.0 + nwa, 90.0, GRIP_HELD)
    r3 = paste("sla_r3.png", [(la, (0, 0, 520, 780)), (lb, (520, 0, 520, 780))])
    # 4: one arm leg pulled apart, in the leg frame, shin vertical for clarity
    Mt, Ms = M_thigh(0.0), M_shin(0.0, 90.0)
    ap = [("hip", I4), ("horn_hip", I4), ("coxa", Tr(30, 0, 0)), ("knee", Tr(30, 0, 44)), ("horn_knee", Tr(30, 0, 44)), ("link", Tr(86, 0, 44) @ Mt), ("foot", Tr(86, 0, 86) @ Mt), ("horn_foot", Tr(86, 0, 86) @ Mt),
          ("shin_a", Tr(150, 0, 44) @ Ms), ("wservo", Tr(150, 0, 84) @ Ms), ("keepers", Tr(150, -34, 44) @ Ms), ("whorn", Tr(150, 0, 22) @ Ms), ("post", Tr(150, 0, 6) @ Ms), ("rail_a", Tr(150, 0, 6) @ Ms),
          ("rail_b", Tr(150, 0, 6) @ Ms), ("g_palm", Tr(150, 0, -22) @ Ms), ("boot_a", Tr(118, 0, -22) @ Ms), ("g_base", Tr(172, 0, 6) @ Ms), ("g_servo", Tr(190, 0, 6) @ Ms), ("g_finger_stow", Tr(206, 10, 6) @ Ms),
          ("g_pad_stow", Tr(206, 10, 6) @ Ms), ("brush", Tr(122, 0, 6) @ Ms @ FLIP), ("bristles", Tr(110, 0, 6) @ Ms @ FLIP)]
    t = (122, 0, 22)
    r4 = lc.shot("sla_r4.png", files, ap, cam=at(t, (0.30, -0.86, 0.40), 900), target=t, fov=24, colours=COLOURS, floor=KZ - TIBA - 30.0, spp=spp)
    jaw = f"jaw centre {pick['jawY']:+.0f} mm from the centre line" if pick else "pose not found"
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 3: the arm leg. A wrist rolls the lower shin of each front leg",
             [f"Fourth joint = roll about the shin's own axis: SC09-size bus servo (assumed {W_G:.0f} g, {W_KGCM} kg.cm) under the ankle. 14 servos. Front shin {TIBA:.0f} mm (stock {TIB:.0f}).",
              f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, crouch {hc:.0f}. Wrist margin x{W_KGCM / (t_obj + t_own):.0f} for {OBJ_G:.0f} g. +{below_a - below_s:.0f} g below each front ankle. "
              f"Printed {grams:.0f} g, {pieces} pieces. Sizes and holes assumed, leads not drawn."],
             [(r1, f"Whole robot, review colours\nLeft arm holds a brick ahead of the nose, wrist -90. Right arm walks: gripper up, brush down."),
              (r2, f"Side: standing {hi[2]:.0f} mm (left), lowest crouch {hc:.0f} mm (right)\nBelow: folded {fo['length']:.0f} x {fo['width']:.0f}, {fo['h']:.0f} high (or {flow['length']:.0f} long, {flow['h']:.0f} high); brick over the tray."),
              (r3, f"One arm leg: hip flat; knee on its side; foot servo in the thigh; wrist servo in the shin\nLeft: walking, wrist {RHO_WALK:.0f}, gripper on top, brush below. Right: shin vertical, wrist +90, brick held."),
              (r4, "One arm leg pulled apart\nStock bracket and thigh; fixed shin, wrist servo, horn, keeper screws; turning post, two rails; tips, tools.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("fixed shin", COLOURS["shin"]), ("turning post", COLOURS["post"]),
              ("tool rails, gripper base", COLOURS["rail_a"]), ("example tools, tray", COLOURS["brush"]), ("leg servos", COLOURS["hip"]), ("wrist and gripper servos", COLOURS["wservo"]),
              ("finger", COLOURS["g_finger_stow"]), ("sample object", COLOURS["brick"])], cols=2)
    print("sheet written")
