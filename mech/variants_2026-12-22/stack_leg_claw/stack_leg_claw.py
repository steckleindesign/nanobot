"""Round-3 variant "stack_leg_claw" (2026-12-23): THE GRIPPER LEG for the stacked-knee chassis. CONCEPT FOR REVIEW ONLY,
nothing is fitted or ordered.

The idea: on the two FRONT legs the shin IS a crab claw. The stock shin below the ankle fork is a 14 mm stick with nothing
in it; here a micro servo (MG90S / MG92B size) lies on its side in a "head" just under the ankle fork, shaft at its
inner end, and everything below the head is two jaws (a 40 mm deep throat):
  fixed jaw ("thumb")   the shin's own lower end. It carries a TPU shoe: the walking sole and the fixed grip pad.
  moving jaw ("finger") one printed part on the micro servo's horn, with a TPU pad. Closed, it hangs beside the thumb with
                        its tip 3.5 mm above the sole, so the robot walks on the thumb's sole only.
The two REAR legs keep the stock shin (stick, 22 mm rail, round rubber tip).

Why one moving jaw and not two: with the thumb fixed, every walking load goes from the sole straight up the shin into the
foot servo's discs, as in stock; the micro servo only ever loads the finger. The finger turns on the servo's own spline
on one side and on a printed journal in the shin's cheek on the other (both sides held, no loose pin), 54 mm above the
floor with the shin plumb. No pin joint near the floor at all. The finger's pivot is inboard of its tip, so if the finger tip ever does touch
the floor (shin leaning far towards the body) the floor pushes it shut against the thumb, not open.

Servo orientations (leg servos are Hiwonder LX-16A / HX-20L, sizes and assumptions are chassis_concept.py's):
  hip    stock: flat in the tub pocket, shaft vertical.
  knee   stock: on its side on the hip servo, shaft level and square to the leg, body pointing inward.
  foot   stock: on its side along the thigh, shaft level at the outer end.
  claw   (front legs only) micro servo lying on its side in the shin's head, long side across the leg's plane, shaft level
         and parallel to the ankle axis at its inner end, so the finger swings in the same plane as the ankle: the ankle
         tilts the claw.

Printed parts of a front leg: coxa and link (stock), cshin (fork + servo housing + thumb + cheek + tool rail, one piece),
cap (closes the servo pocket), finger. TPU: shoe (sole + thumb pad), finger pad.
Tools, PLACEHOLDER shapes: a light / camera pod on the claw's rail, the baseline hook on a rear rail.
Lid tray, PLACEHOLDER: an open tray on the deck inside the lid space.

ASSUMED, not measured: everything chassis_concept.py assumes about the leg servos; the micro servo's tower and spline
height (4 mm), that its stock horn can be screwed into a recess in the finger's hub, that its lead leaves at the lower
end of the case (leads are NOT drawn); TPU friction 0.5 on the test objects; 2.0 kg.cm stall torque for the micro servo.

Frames. Leg: x outward, y across the leg, z up, hip axis = z axis, z = 0 = underside of the hip servo.
Shin: ankle axis at the origin, x outward when the shin hangs plumb, stick along -z, floor at z = -80 in the drawn stance.
Chassis: X forward, Y left. Pictures: Z up from the floor.
Angles (stock's): theta hip, alpha thigh above level, psi shin from the thigh's line. sigma = alpha + 90 - psi is the shin's
lean: 0 = plumb, positive = lower end swung outward. phi = finger opening, 0 = shut on the thumb.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python stack_leg_claw.py [spp] [check]
  -> stack_leg_claw.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee"))
import sprawl_stacked_knee as sk     # the stock design: chassis, hip bracket, thigh, shin, helpers; importing builds nothing
from sprawl_stacked_knee import (cc, lc, box, rbox, zc, yc, xc, L, W, OFF, HY, RAIL_D, RAIL_F, COL, Rz, Ry_up, Tr, mv, tf, disc_holes_y,
                                 vol, bb, boxed, hits, sweep, extent, XK, KZ, FEM, TIB, PY0, PY1, NECK, BAR0, BAR1, RZ0, RZ1, A0, PSI0, XA0, ZA0,
                                 FLOOR, XH, YH, XE, XO, XI, NX, YW, YG, ZF0, DZ0, DZ1, BZ, B2Z, SPLAY, ROBOT_KG, RATED, NYLON, BODY, STEEL, M_thigh, M_shin)
TMP = lc.TMP
SLUG, PRE = "stack_leg_claw", "slc"

# ---- micro servo, MG92B as measured (MG90S is the same size class); same numbers as leg_gripper_concept.py ----
mL, mW, mH = 22.5, 12.0, 25.0        # length (along x here), width (along z), bottom to the flat case top (along y)
mEO, mET, mED = 4.25, 2.0, 2.5       # ear overhang past each end, ear thickness, ear below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear hole spacing
MICRO_G, MTQ = 13.4, 2.0             # g; kg.cm stall (catalogue class figure)
MU = 0.5                             # ASSUMED friction, TPU pad on the test objects
TPU = 1.21                           # g/cm3
# ---- claw layout, shin frame ----
PX, PZ, YT = -10.0, -26.5, 11.0      # finger pivot = micro servo shaft (servo lying on its side, shaft at its INNER end); case top face y
XS0, XS1 = PX - mOFF, PX - mOFF + mL # the servo case's inner and outer ends
YB0 = YT - mH                        # its bottom face
HX0, HX1 = XS0 - mEO - 2.3, XS1 + mEO + 2.3              # servo housing ("head" under the ankle fork); walls 2 mm outside the ears
HZ0, HZ1 = PZ - mW / 2 - 2.3, -BAR0  # its top is the stock cross bar's top (the foot servo's end sweeps 16.5)
HY0, HY1 = YB0 - 0.3, YT + 2.3       # housing faces: open side (closed by the cap) and the shaft side
CAPT = 2.2                           # cap thickness
JW = 13.0                            # half width of both jaws
XFJ, XT1, XM, RP = -1.5, 8.0, -3.0, 1.5   # thumb: printed inner face, outer face (carries the rail); the pads meet at XM; pad thickness
ZPT, ZPF = -40.0, -44.0              # tops of the thumb pad and the finger pad
XSH, ZSH, RS, RSI = 9.5, -66.0, 6.0, 2.0  # shoe: outer face, top of its outer lip, outer and inner corner radius
RA = 15.5                            # the finger's upper edge is an arc round the pivot: the housing's inner part stays inside it
XB = -11.5                           # the finger's back
ZTD = -76.5                          # finger tip, closed: 3.5 mm above the sole
YR0, YR1 = YT + 4.3, PY0 - 0.3       # finger's root arm (on the horn) between the servo's tower and the cheek
HUB_R, BOSS_R = 7.5, 4.0             # finger hub; its journal in the cheek
PHI_OPEN = 95.0                      # finger angle used for "open" in the pictures (the clear limit is printed by check)
SOLE_X = (XM + RSI + XSH - RS) / 2   # centre of the flat of the sole
CAPS_AT = (3.25, HZ0 - 4.0)          # the cap's one screw, in a tab over the thumb's root (PLACEHOLDER: plus a tongue under the cross bar)
POD_X = XT1                          # the claw rail stands on the thumb's outer face
# ---- lid tray (PLACEHOLDER), sized inside the lid space printed by check ----
TRAY_HL, TRAY_HW, TRAY_H = 34.0, 25.0, 12.0
# ---- test objects (as round 1's gripper variants) ----
BRICK = (16.0, 32.0, 9.6)            # 2 x 4 Lego brick lying flat: across the pinch, along the jaws, height
CAPS = (22.0, 31.0, 24.0)            # earbud-sized capsule
QUARTER = (24.26, 1.75)              # US quarter lying flat
SOCK = 45.0                          # sock ball, as a sphere
STOCK = dict(overall=(279, 229, 102), chassis=(179, 106, 43.5), stance=(229, 179), belly=28.1, bodytop=71.6, legtop=102.1, crouch=79.1, tall=51.3,
             folded=(185, 133, 128), printed=(309, 14), per_leg=(48, 3), hip=(51, 115), knee=(-36, 112), ankle=(-119, 119), torque=3.0)   # BRIEF_ROUND3.md

# ---------------------------------------------------------------- 2D outlines in the shin's x-z plane (shared by solids and analysis)
def arcpts(cx, cz, r, a0, a1, n=10):
    return [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.radians(np.linspace(a0, a1, n))]

def circ(cx, cz, r, n=36):
    return np.array(arcpts(cx, cz, r, 0, 360, n + 1)[:-1])

def rect(x0, x1, z0, z1):
    return np.array([(x0, z0), (x1, z0), (x1, z1), (x0, z1)])

def hull2(*P):
    P = np.vstack(P)
    return P[ConvexHull(P).vertices]

def clean(pts):
    out = []
    for p in pts:
        if not out or math.dist(p, out[-1]) > 1e-3:
            out.append(tuple(map(float, p)))
    if math.dist(out[0], out[-1]) < 1e-3:
        out.pop()
    return np.array(out)

def zarc(x):                         # lower half of the circle RA round the pivot
    return PZ - math.sqrt(RA ** 2 - (x - PX) ** 2)

def poly_thumb():                    # thumb + shoe + pad, outer outline
    return clean([(XFJ, HZ0), (XFJ, ZPT), (XM, ZPT), (XM, -TIB + RSI)] + arcpts(XM + RSI, -TIB + RSI, RSI, 180, 270, 6) + arcpts(XSH - RS, -TIB + RS, RS, 270, 360)
                 + [(XSH, ZSH), (XT1, ZSH), (XT1, HZ0)])

def poly_core():                     # the printed thumb inside the shoe
    return clean([(XFJ, HZ0), (XFJ, -74.0)] + arcpts(XFJ + 4, -74.0, 4.0, 180, 270) + arcpts(XT1 - 4, -74.0, 4.0, 270, 360) + [(XT1, HZ0)])

def poly_finger():                   # closed
    a0 = math.degrees(math.atan2(zarc(XB) - PZ, XB - PX))
    a1 = math.degrees(math.atan2(zarc(XM) - PZ, XM - PX))
    return clean([(XM, zarc(XM)), (XM, ZTD + 1.0), (XM - RP, ZTD), (-8.5, ZTD + 1.0), (XB, ZTD + 4.0)] + arcpts(PX, PZ, RA, a0, a1, 8))

def poly_root():                     # finger's arm from the hub down to the blade (y YR0..YR1)
    return hull2(circ(PX, PZ, HUB_R), rect(XB, -4.0, ZPF - 4.0, ZPF))

def poly_cheek():                    # shin plate on the shaft side, from the ankle ring down to the finger's journal
    return hull2(circ(0, 0, 11.0), circ(PX, PZ, HUB_R))

def poly_housing():
    return clean(arcpts(HX0 + 4, HZ0 + 4, 4, 180, 270, 5) + arcpts(HX1 - 4, HZ0 + 4, 4, 270, 360, 5) + arcpts(HX1 - 4, HZ1 - 4, 4, 0, 90, 5) + arcpts(HX0 + 4, HZ1 - 4, 4, 90, 180, 5))

FIXED2D = lambda: [poly_housing(), poly_thumb(), poly_cheek()]
FINGER2D = lambda: [poly_finger(), poly_root()]

def ext(poly, y0, y1):               # an x-z outline extruded from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(p) for p in poly]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

# ---------------------------------------------------------------- claw parts (shin frame)
def micro():                         # PLACEHOLDER shape: case, ears, tower, spline
    s = box(XS0, XS1, YB0, YT, PZ - mW / 2, PZ + mW / 2)
    s = s.union(box(XS0 - mEO, XS1 + mEO, YT - mED - mET, YT - mED, PZ - mW / 2, PZ + mW / 2))
    return s.union(yc(PX, PZ, 5.9, YT, YT + 4.0)).union(yc(PX, PZ, 2.4, YT + 4.0, YT + 4.3))

def cshin():
    s = box(-NECK, NECK, -PY1, HY1, -BAR1, -BAR0)                                    # stock cross bar under the foot servo's end (the finger's hub turns beyond HY1)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, 11.0, y0, y1)).union(box(-NECK, NECK, y0, y1, -BAR1, 0))   # stock rings and plates on the foot servo's discs
    s = s.union(ext(poly_housing(), HY0, HY1))                                       # servo housing
    s = s.union(ext(poly_core(), -JW, JW))                                           # thumb
    s = s.union(ext(poly_cheek(), PY0, PY1))                                         # cheek with the finger's journal
    s = s.union(box(XFJ, XT1, HY1 - 1.0, PY0 + 0.5, HZ0 + 1.0, -BAR0))               # standoff: housing to cheek, outside the finger's sweep
    s = s.union(cc.dovetail_x(XT1, 0, RZ0, RZ1))                                     # tool rail, stock size and height above the floor
    s = disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)
    s = s.cut(box(XS0 - 0.3, XS1 + 0.3, HY0 - 1, YT + 0.3, PZ - mW / 2 - 0.3, PZ + mW / 2 + 0.3))                              # servo pocket
    s = s.cut(box(XS0 - mEO - 0.3, XS1 + mEO + 0.3, HY0 - 1, YT - mED + 0.3, PZ - mW / 2 - 0.3, PZ + mW / 2 + 0.3))            # ear slots
    s = s.cut(yc(PX, PZ, 6.2, YT - 0.1, HY1 + 1)).cut(yc(PX, PZ, BOSS_R + 0.3, PY0 - 1, PY1 + 1))                              # tower hole, journal bore
    xh = (XS0 + XS1) / 2
    for x in (xh - mHOLE / 2, xh + mHOLE / 2):                                       # ear screws: M2 along y, nut recessed in the shaft-side wall
        s = s.cut(yc(x, PZ, 1.1, YT - mED - mET - 1, HY1 + 1))
    s = s.cut(box(1.2, 5.3, -JW - 1, JW + 1, -73.0, -56.0))                          # window through the thumb
    zl = (RZ0 + RZ1) / 2                                                             # rail lock: M3 through the rail, nut slot open to the shaft side
    s = s.cut(xc(0, zl, 1.7, 1.0, XT1 + RAIL_D + 1)).cut(box(2.2, 4.9, -2.9, JW + 1, zl - 2.9, zl + 2.9))
    return s.cut(yc(CAPS_AT[0], CAPS_AT[1], 1.1, HY0 - 1, 0.0))                       # cap screw: M2 into a nut

def cap():                           # closes the servo pocket, with a tab down over the thumb's root
    p = ext(poly_housing(), HY0 - CAPT, HY0).union(box(XFJ, XT1, HY0 - CAPT, HY0, HZ0 - 8.0, HZ0 + 1.0)).cut(box(-NECK - 0.3, NECK + 0.3, HY0 - CAPT - 1, HY0 + 1, -BAR1 - 0.3, 0))
    return p.cut(yc(CAPS_AT[0], CAPS_AT[1], 1.1, HY0 - CAPT - 1, HY0 + 1))

def shoe():                          # TPU: sole and thumb pad
    return ext(poly_thumb(), -JW, JW).cut(ext(poly_core(), -JW - 1, JW + 1))

def finger():                        # closed; the stock horn goes into a recess in the hub (not drawn)
    f = ext(poly_finger(), -JW, JW).cut(box(XM - RP, XM + 1, -JW - 1, JW + 1, ZTD + 1.0, ZPF + 0.01))
    f = f.union(ext(poly_root(), YR0, YR1)).union(box(XB, -4.0, JW - 0.5, YR0 + 0.5, ZPF - 4.0, ZPF))
    f = f.union(yc(PX, PZ, BOSS_R, YR1 - 0.5, PY1 - 0.3))                           # journal in the cheek
    return f.cut(yc(PX, PZ, 1.6, YR0 - 1, PY1 + 1))                                  # horn screw access

def fpad():
    return box(XM - RP, XM, -JW + 0.5, JW - 0.5, ZTD + 1.0, ZPF)

def pod():                           # EXAMPLE tool on the claw rail, PLACEHOLDER: light / camera pod looking down and out
    x0 = POD_X
    p = rbox(x0 + 0.2, x0 + 13.0, -10, 10, RZ0, RZ1, 2.0).cut(cc.slot_x(x0, 0, RZ0 - 1, RZ1 + 1))
    return p.union(cq.Workplane("XY").circle(5.0).extrude(5.0).rotate((0, 0, 0), (0, 1, 0), 120).translate((x0 + 11.0, 0, RZ0 + 7.0)))

def tray():                          # EXAMPLE, PLACEHOLDER: open tray on the lid, chassis frame; 2 x M3 + nuts at the window's edge
    t = rbox(-TRAY_HL, TRAY_HL, -TRAY_HW, TRAY_HW, DZ1, DZ1 + TRAY_H, 5.0)
    t = t.cut(rbox(-TRAY_HL + 1.6, TRAY_HL - 1.6, -TRAY_HW + 1.6, TRAY_HW - 1.6, DZ1 + 1.6, DZ1 + TRAY_H + 1, 3.5))
    for x in (-24.0, 24.0):
        t = t.cut(zc(x, 0, 1.7, DZ1 - 1, DZ1 + 2))
    return t

def brick():                         # centred on the origin, lying flat on z = 0
    return box(-BRICK[0] / 2, BRICK[0] / 2, -BRICK[1] / 2, BRICK[1] / 2, 0, BRICK[2])

def capsule():
    return box(-CAPS[0] / 2, CAPS[0] / 2, -CAPS[1] / 2, CAPS[1] / 2, 0, CAPS[2]).edges().fillet(8.0)

def quarter():
    return zc(0, 0, QUARTER[0] / 2, 0, QUARTER[1])

def sock():
    return cq.Workplane("XY").sphere(SOCK / 2).translate((0, 0, SOCK / 2))

# ---------------------------------------------------------------- frames and groups
def Rd(phi):                         # finger frame -> shin frame: turned phi about the pivot (positive opens)
    return Tr(PX, 0, PZ) @ Ry_up(-phi) @ Tr(-PX, 0, -PZ)

GROUPS_C = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"),
                shin=("cshin", "cap", "shoe", "micro", "finger", "fpad"))          # claw closed: used for ranges, stances and the fold
GROUPS_S = sk.GROUPS                                                               # stock leg (rear)
CLAW_FIXED = ("cshin", "cap", "shoe", "micro")
CLAW_MOVING = ("finger", "fpad")
COLOURS = dict(sk.COLOURS, cshin=sk.COLOURS["shin"], cap="#a183dc", shoe="#141416", fpad="#141416", micro="#2f5fc0", finger="#e9e4d8",
               pod="#7fb2e5", tray="#7fb2e5", hook="#7fb2e5", brick="#c8372d", capsule="#c8372d", quarter="#c8372d", sock="#c8372d")
lc.ROUGH.update(shoe=0.5, fpad=0.5, brick=0.18, capsule=0.18, quarter=0.2, sock=0.6)

def use(groups):                     # the stock helpers read sk.GROUPS
    sk.GROUPS = groups

def leg_mats(theta, alpha, psi, phi=0.0):
    m = sk.leg_mats(theta, alpha, psi)
    m["finger"] = m["shin"] @ Rd(phi)
    return m

def claw_items(S, pose, tool=True, held=None):
    """S: placement (chassis + mirror), pose (theta, alpha, psi, phi); held: (object name, shin-frame matrix)."""
    th, al, ps, ph = pose
    m = leg_mats(th, al, ps, ph)
    it = [(n, S @ m[g]) for g in ("fixed", "coxa", "thigh") for n in GROUPS_C[g]]
    it += [(n, S @ m["shin"]) for n in CLAW_FIXED] + [(n, S @ m["finger"]) for n in CLAW_MOVING]
    if tool:
        it.append(("pod", S @ m["shin"]))
    if held:
        it.append((held[0], S @ m["shin"] @ held[1]))
    return it

def stock_items(S, pose, hook=False):
    th, al, ps = pose
    m = sk.leg_mats(th, al, ps)
    it = [(n, S @ m[g]) for g, names in GROUPS_S.items() for n in names]
    return it + ([("hook", S @ m["shin"])] if hook else [])

WALK = (SPLAY, A0, PSI0, 0.0)
def robot_items(fl=WALK, fr=WALK, rear=(SPLAY, A0, PSI0), dx=0.0, dz=-FLOOR, held_l=None, held_r=None, hook=True, extra=(), tools=True):
    P = Tr(dx, 0, dz)
    items = [(n, P) for n in BODY] + [(n, P) for n in extra]
    items += claw_items(P, fl, tools, held_l) + claw_items(P @ np.diag([1.0, -1.0, 1.0, 1.0]), fr, tools, held_r)
    items += stock_items(P @ np.diag([-1.0, 1.0, 1.0, 1.0]), rear, hook) + stock_items(P @ np.diag([-1.0, -1.0, 1.0, 1.0]), rear, False)
    return items

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()), hook=sk.from_cc_shin(cc.hook()),
             cshin=cshin(), cap=cap(), shoe=shoe(), micro=micro(), finger=finger(), fpad=fpad(), pod=pod(), tray=tray(),
             brick=brick(), capsule=capsule(), quarter=quarter(), sock=sock(),
             tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars())
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"{PRE}_{name}.ply")
        lc.write_flat(files[name], V, F)
        cen = sol.val().Center()
        info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, info, pts

def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))


# ---------------------------------------------------------------- 2D grasp analysis: the shin's x-z plane, world X along the leg's plane, Z up, floor Z = 0
def rot2(P, deg, about=(0.0, 0.0)):  # positive turns +x towards +z, as Ry_up
    a = math.radians(deg)
    ca, sa = math.cos(a), math.sin(a)
    Q = np.asarray(P, float) - np.asarray(about, float)
    return np.column_stack([ca * Q[:, 0] - sa * Q[:, 1], sa * Q[:, 0] + ca * Q[:, 1]]) + np.asarray(about, float)

def pip(Pt, poly):                   # which points lie inside a polygon (ray casting)
    x, z = Pt[:, :1], Pt[:, 1:2]
    a, b = poly, np.roll(poly, -1, 0)
    ax, az, bx, bz = a[:, 0][None], a[:, 1][None], b[:, 0][None], b[:, 1][None]
    dz = np.where(np.abs(bz - az) < 1e-12, 1e-12, bz - az)
    return (((az > z) != (bz > z)) & (x < ax + (z - az) * (bx - ax) / dz)).sum(1) % 2 == 1

def dense(poly, step=0.3):
    out = []
    for a, b in zip(poly, np.roll(poly, -1, 0)):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out.append(a + (b - a) * (np.arange(n) / n)[:, None])
    return np.vstack(out)

def shapes(polys):
    return [(np.asarray(p, float), dense(np.asarray(p, float))) for p in polys]

def place(sh, deg, about=(0.0, 0.0), shift=(0.0, 0.0)):
    return [(rot2(p, deg, about) + shift, rot2(d, deg, about) + shift) for p, d in sh]

def overlap(A, B):
    return any(pip(da, pb).any() or pip(db, pa).any() for pa, da in A for pb, db in B)

def zmin(A):
    return min(p[:, 1].min() for p, _ in A)

def normal_at(sh, q):                # outward normal of the nearest edge of a set of polygons at point q
    best = (1e9, None)
    for p, _ in sh:
        for a, b in zip(p, np.roll(p, -1, 0)):
            e = b - a
            t = np.clip(np.dot(q - a, e) / max(np.dot(e, e), 1e-12), 0, 1)
            d = np.linalg.norm(q - (a + t * e))
            if d < best[0]:
                n = np.array([e[1], -e[0]]) / max(np.linalg.norm(e), 1e-12)
                if pip((a + t * e + 0.1 * n)[None], p)[0]:                # test from the foot point on the edge, not from q
                    n = -n
                best = (d, n)
    return best[1]

def rounded(w, h, r):
    return clean(arcpts(w / 2 - r, r, r, 270, 360, 8) + arcpts(w / 2 - r, h - r, r, 0, 90, 8) + arcpts(-w / 2 + r, h - r, r, 90, 180, 8) + arcpts(-w / 2 + r, r, r, 180, 270, 8))

OBJ2D = dict(brick=rect(-BRICK[0] / 2, BRICK[0] / 2, 0, BRICK[2]), capsule=rounded(CAPS[0], CAPS[2], 8.0), sock=circ(0, SOCK / 2, SOCK / 2, 120),
             quarter=rect(-QUARTER[0] / 2, QUARTER[0] / 2, 0, QUARTER[1]))
OBJ_H = dict(brick=BRICK[2], capsule=CAPS[2], sock=SOCK, quarter=QUARTER[1])
TQ = MTQ * 9.81 * 10.0               # N.mm

def claw2d(sig, A, phi):
    fx = place(shapes(FIXED2D()), sig, shift=A)
    fg = place(place(shapes(FINGER2D()), -phi, (PX, PZ)), sig, shift=A)
    return fx, fg

def grasp(obj, sig, hz, phi_open):
    """Thumb on the +X side of the object, its lowest point hz above the floor, shin leaning sig. The claw slides in until the
    thumb touches, then the finger closes from phi_open. Returns None or the grasp with contacts, friction margin and force."""
    O = shapes([OBJ2D[obj]])
    fx0, _ = claw2d(sig, (0.0, 0.0), 0.0)
    AZ = hz - zmin(fx0)
    fx0 = place(fx0, 0, shift=(0.0, AZ))
    Fp = np.vstack([d for _, d in fx0])
    Op = O[0][1]
    bins = np.arange(-1.0, OBJ_H[obj] + 1.0, 0.3)
    gap = []
    for z0 in bins:
        f, o = Fp[(Fp[:, 1] >= z0) & (Fp[:, 1] < z0 + 0.3)], Op[(Op[:, 1] >= z0) & (Op[:, 1] < z0 + 0.3)]
        if len(f) and len(o):
            gap.append(f[:, 0].min() - o[:, 0].max())
    if not gap:
        return None
    AX = -min(gap) + 0.05
    A = (AX, AZ)
    fx, _ = claw2d(sig, A, 0.0)
    if overlap(fx, O) or zmin(fx) < -0.01:
        return None
    start = None                                                          # open only as far as needed: the finger must clear the object while
    for ph in np.arange(0.0, phi_open + 0.01, 2.0):                       # the claw comes straight down onto it, then 5 deg more
        fg = claw2d(sig, A, ph)[1]
        if zmin(fg) >= 0 and not any(overlap(place(fg, 0, shift=(0.0, dz)), O) for dz in np.arange(0.0, OBJ_H[obj] + 30.0, 3.0)):
            start = min(ph + 5.0, phi_open)
            break
    if start is None:
        return None
    fg = claw2d(sig, A, start)[1]
    if overlap(fg, O) or zmin(fg) < 0:
        return None
    ph, hit = start, None
    while ph > 0:
        _, fg = claw2d(sig, A, ph - 1.0)
        if zmin(fg) < 0:
            return None
        if overlap(fg, O):
            lo, hi = ph - 1.0, ph
            for _ in range(6):
                mid = (lo + hi) / 2
                if overlap(claw2d(sig, A, mid)[1], O):
                    lo = mid
                else:
                    hi = mid
            hit = hi
            break
        ph -= 1.0
    if hit is None:
        return None
    fx, fg = claw2d(sig, A, hit)
    Fd, Gd = np.vstack([d for _, d in fx]), np.vstack([d for _, d in fg])
    dF = np.linalg.norm(Op[:, None] - Fd[None], axis=2).min(1)
    dG = np.linalg.norm(Op[:, None] - Gd[None], axis=2).min(1)
    if dF.min() > 0.6 or dG.min() > 0.6:
        return None
    cf, cd = Op[dF <= dF.min() + 0.25].mean(0), Op[dG <= dG.min() + 0.25].mean(0)
    Q = OBJ2D[obj]
    turn = lambda i: (math.degrees(math.atan2(*(np.roll(Q, -1, 0)[i] - Q[i])[::-1]) - math.atan2(*(Q[i] - np.roll(Q, 1, 0)[i])[::-1])) + 180) % 360 - 180
    sharp = [Q[i] for i in range(len(Q)) if abs(turn(i)) > 30]
    def force_dir(c, jaw):           # direction the jaw pushes the object
        if any(np.linalg.norm(c - v) < 1.0 for v in sharp):
            return normal_at(jaw, c)
        return -normal_at(O, c)
    ff, fd = force_dir(cf, fx), force_dir(cd, fg)
    u = (cd - cf) / np.linalg.norm(cd - cf)
    af = math.degrees(math.acos(np.clip(np.dot(ff, u), -1, 1)))
    ad = math.degrees(math.acos(np.clip(np.dot(fd, -u), -1, 1)))
    Pw = rot2(np.array([[PX, PZ]]), sig)[0] + A
    arm = abs((cd - Pw)[0] * fd[1] - (cd - Pw)[1] * fd[0])
    qf = rot2((cf - A)[None], -sig)[0]                                   # contact in the shin frame
    qd = rot2(rot2((cd - A)[None], -sig), hit, (PX, PZ))[0]                # contact in the finger frame
    rub_f = (qf[0] <= XFJ + 0.5 and qf[1] <= ZPT + 0.5) or qf[1] <= -TIB + 2.5 or (qf[0] >= XT1 - 0.3 and qf[1] <= ZSH)
    rub_d = qd[0] >= XM - RP - 0.4 and ZTD + 0.6 <= qd[1] <= ZPF + 0.5
    return dict(obj=obj, sig=float(sig), hz=float(hz), AX=float(AX), AZ=float(AZ), phi=float(hit), margin=float(math.degrees(math.atan(MU)) - max(af, ad)),
                F=float(TQ / max(arm, 1e-6)), arm=float(arm), rubber=bool(rub_f and rub_d), cf=cf.tolist(), cd=cd.tolist(), zc=float((cf[1] + cd[1]) / 2))

def leg_for(g, kr, ar):              # thigh and ankle angles that put the claw there with the robot at its drawn height
    sa = (FLOOR + g["AZ"] - KZ) / FEM
    if abs(sa) > 1:
        return None, None, False
    al = math.degrees(math.asin(sa))
    ps = al + 90.0 - g["sig"]
    return al, ps, bool(kr[0] <= al <= kr[1] and ar[0] <= ps <= ar[1])

def best_grasp(obj, phi_open, kr, ar):
    hs = [h for h in (0.2, 1.0, 2.0, 3.5, 5.0, 7.0, 10.0, 13.0, 16.0, 20.0, 25.0, 30.0) if h < max(0.6, 0.75 * OBJ_H[obj])]
    found = []
    for sig in np.arange(-20.0, 81.0, 3.0):
        for hz in hs:
            g = grasp(obj, sig, hz, phi_open)
            if g:
                g["reach"] = leg_for(g, kr, ar)[2]
                found.append(g)
    ok = [g for g in found if g["margin"] >= 0 and g["reach"]]
    if not found:
        return None, 0
    return max(found, key=lambda g: (g["reach"], g["margin"] >= 0, g["rubber"], min(g["margin"], 8.0), -round(abs(g["zc"] - OBJ_H[obj] / 2) / 2), g["F"])), len(ok)

def lean_range():
    """Walking with the claw shut and empty: the shin's lean range over which the shoe is the lowest point and the finger stays 1 mm up."""
    res = {}
    for sgn in (1, -1):
        last = 0.0
        for k in np.arange(0.0, 60.01, 0.5):
            fx, fg = claw2d(sgn * k, (0, 0), 0.0)
            shoe_z, rest = zmin(fx[1:2]), min(zmin(fx[:1] + fx[2:]), zmin(fg))
            if rest < shoe_z + 1.0:
                break
            last = k
        res[sgn] = last
    fx, fg = claw2d(0.0, (0, 0), 0.0)
    return res[-1], res[1], zmin(fg) - zmin(fx)

def obj_matrix(g):                   # object frame (bottom centre on the floor) -> shin frame, for a grasp
    return Ry_up(-g["sig"]) @ Tr(-g["AX"], 0, -g["AZ"])

# ---------------------------------------------------------------- 3D checks (the stock helpers, with the claw's groups)
def placed(s, M, names):
    return boxed({n: tf(s[n], M) for n in names})

def claw_groups(s, theta, alpha, psi, phi, held=None):
    m = leg_mats(theta, alpha, psi, phi)
    g = {k: placed(s, m[k], GROUPS_C[k]) for k in ("fixed", "coxa", "thigh")}
    g["shin"], g["finger"] = placed(s, m["shin"], CLAW_FIXED), placed(s, m["finger"], CLAW_MOVING)
    if held:
        g["held"] = boxed({held[0]: tf(s[held[0]], m["shin"] @ held[1])})
    return g

PAIRS = (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("fixed", "finger"), ("coxa", "thigh"), ("coxa", "shin"), ("coxa", "finger"),
         ("thigh", "shin"), ("thigh", "finger"), ("shin", "finger"), ("fixed", "held"), ("coxa", "held"), ("thigh", "held"))

def claw_hits(s, body, pose, others=None, held=None, pairs=PAIRS):
    g = claw_groups(s, *pose, held=held)
    out = []
    for a, b in pairs:
        if a in g and b in g:
            out += hits(g[a], g[b])
    for a in ("coxa", "thigh", "shin", "finger", "held"):
        if a in g:
            out += hits(g[a], body)
            if others:
                out += hits(g[a], others)
    return out

def neighbours(s):                   # front right claw and rear left stock leg standing in the drawn pose, as placed solids
    g = claw_groups(s, *WALK)
    fr = {f"front right {n}": v[0].mirror("XZ") for k in g for n, v in g[k].items()}
    use(GROUPS_S)
    rl = {f"rear left {n}": v[0].mirror("YZ") for k, d in sk.leg_placed(s, SPLAY, A0, PSI0).items() for n, v in d.items()}
    use(GROUPS_C)
    return boxed(dict(fr, **rl))

def sole_pt(alpha, psi):             # centre of the flat of the sole, leg frame
    return mv(M_shin(alpha, psi), np.array([[SOLE_X, 0.0, -TIB]]))[0]

def torque(alpha, psi, kg):          # knee, static, trot: two feet share the robot
    return kg / 2 * abs(sole_pt(alpha, psi)[0] - XK) / 10.0

def stance_search(s, body, pts, info, krange, arange, mode, kg):
    """sk.stance_search for the claw leg: the front legs stand on the shoe, every other shin part 1.5 mm up; candidates are
    checked with solids for the claw AND for the stock rear leg in the same pose."""
    lowfix = min(min(info[n][1][2] for n in BODY), min(info[n][1][2] for n in GROUPS_C["fixed"] + GROUPS_C["coxa"]))
    topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS_C["fixed"] + GROUPS_C["coxa"]))
    Pt = np.vstack([pts[n] for n in GROUPS_C["thigh"]])
    Ps = np.vstack([pts[n] for n in ("cshin", "cap", "micro", "finger", "fpad")])
    Pr = np.vstack([pts[n] for n in ("shin", "rail_shin")])
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.01, 1.0):
        zt = mv(M_thigh(al), Pt)[:, 2]
        for ps in np.arange(arange[0], arange[1] + 0.01, 0.5):
            Ms = M_shin(al, ps)
            floor = mv(Ms, pts["shoe"])[:, 2].min()
            rear = mv(Ms, pts["boot"])[:, 2].min()
            if min(lowfix, zt.min()) < floor + 5.0 or mv(Ms, Ps)[:, 2].min() < floor + 1.5 or mv(Ms, Pr)[:, 2].min() < rear + 1.5:
                continue
            fx, tq = sole_pt(al, ps)[0], torque(al, ps, kg)
            top = max(topfix, zt.max(), mv(Ms, Ps)[:, 2].max())
            r = dict(alpha=float(al), psi=float(ps), floor=float(floor), rear=float(rear - floor), h=float(top - floor), belly=float(lowfix - floor), reach=float(fx), tq=float(tq))
            if mode == "crouch" and tq <= RATED and fx > XK:
                cands.append(((round(r["h"] * 2) / 2, round(tq, 1)), len(cands), r))
            if mode == "tall" and tq <= RATED / 2 and fx > XK:
                cands.append(((-round(r["belly"] * 2) / 2, round(tq, 1)), len(cands), r))
    cands.sort()
    for n, (_, _, r) in enumerate(cands[:40]):
        if claw_hits(s, body, (SPLAY, r["alpha"], r["psi"], 0.0)):
            continue
        use(GROUPS_S)
        bad = sk.pose_hits(s, body, SPLAY, r["alpha"], r["psi"])
        use(GROUPS_C)
        if not bad:
            r["tried"] = n + 1
            return r
    return None

def finger_limit(s, body, pose, start=0.0, span=180.0, own=False):
    """Largest clear finger opening in this leg pose (finger against its own shin and the thigh; unless own, also the hip bracket and the chassis)."""
    pairs = (("shin", "finger"), ("thigh", "finger")) + ((("coxa", "finger"), ("fixed", "finger")) if not own else ())
    test = lambda ph: [h for h in claw_hits(s, body, pose[:3] + (ph,), pairs=pairs) if "finger" in h or "fpad" in h]
    ph = start
    while ph + 5 <= span and not test(ph + 5):
        ph += 5
    stop = test(ph + 5) if ph + 5 <= span else ["servo travel"]
    while ph + 1 <= span and not test(ph + 1):
        ph += 1
    return ph, stop

# ---------------------------------------------------------------- lid space (as stack_leg_arm / stack_leg_tall)
def lid_outline(sol, M):
    part = tf(sol, M).intersect(box(-400, 400, -400, 400, DZ1 + 0.05, DZ1 + 400))
    try:
        if part.val().Volume() < 0.5:
            return np.zeros((0, 2))
    except Exception:
        return np.zeros((0, 2))
    vs, _ = part.val().tessellate(0.05, 0.2)
    xy = np.array([[v.x, v.y] for v in vs])
    h = xy[ConvexHull(xy).vertices]
    return np.vstack([h[i] + (h[(i + 1) % len(h)] - h[i]) * t for i in range(len(h)) for t in np.linspace(0, 1, max(2, int(np.linalg.norm(h[(i + 1) % len(h)] - h[i])) + 1), endpoint=False)])

def lid_space(s, hip_f, hip_r):
    """Largest rectangle on the lid that nothing on a leg passes over: each leg part cut off at lid level, its outline seen from
    above swept through the hip range in 1 deg steps, legs in the drawn posture; 1 mm margin. Front legs claw, rear legs stock."""
    def sweep_pts(P, t0, t1, sx):
        th = np.radians(np.arange(t0, t1 + 0.5, 1.0))[:, None]
        X, Y = XH + np.cos(th) * P[:, 0] - np.sin(th) * P[:, 1], YH + np.sin(th) * P[:, 0] + np.cos(th) * P[:, 1]
        X, Y = sx * X.ravel(), Y.ravel()
        return np.vstack([np.column_stack([X, Y]), np.column_stack([X, -Y])])
    md = leg_mats(0.0, A0, PSI0, 0.0)
    H = np.linalg.inv(Tr(XH, YH, 0))
    Pf = [lid_outline(s[n], H @ md[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS_C[g]]
    Pr = [lid_outline(s[n], H @ md[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS_S[g]]
    C = np.vstack([sweep_pts(np.vstack(Pf), hip_f[0], hip_f[1], 1.0), sweep_pts(np.vstack(Pr), hip_r[0], hip_r[1], -1.0)])
    best = None
    for b in np.arange(5.0, YW + 0.01, 0.5):
        near = C[np.abs(C[:, 1]) < b + 1.0]
        x1 = min([XE - 1 if b <= YG else XO] + ([near[near[:, 0] > 0, 0].min() - 1.0] if (near[:, 0] > 0).any() else []))
        x0 = max([-XE if b <= YG else -XO] + ([near[near[:, 0] < 0, 0].max() + 1.0] if (near[:, 0] < 0).any() else []))
        if best is None or (x1 - x0) * 2 * b > best[0]:
            best = ((x1 - x0) * 2 * b, float(x0), float(x1), float(b))
    return best[1:]

# ---------------------------------------------------------------- masses, centre of mass
def grams(n, info):
    if n in ("hip", "knee", "foot"):
        return cc.SERVO_G
    if n == "micro":
        return MICRO_G
    if n.startswith("horn"):
        return 0.0
    return info[n][0] / 1000 * (TPU if n in ("shoe", "fpad", "boot") else NYLON)

def com(info, items, total):
    """Centre of mass: the leg parts listed at their places, the rest of `total` (g) at the chassis centre."""
    m, mc = 0.0, np.zeros(3)
    for n, M in items:
        g = grams(n, info)
        m += g
        mc += g * mv(M, info[n][3][None])[0]
    rest = total - m
    return (mc + rest * np.array([0.0, 0.0, HC_MID])) / total

HC_MID = 15.0                        # chassis centre height used for the body's own mass (leg frame z)

def leg_moving(pose_c=None, pose_s=None, S=np.eye(4), held=None):
    """(name, matrix) for one leg's moving parts (no hip servo): a claw leg (pose_c) or a stock leg (pose_s)."""
    if pose_c is not None:
        m = leg_mats(*pose_c)
        out = [(n, S @ m[g]) for g in ("coxa", "thigh") for n in GROUPS_C[g]] + [(n, S @ m["shin"]) for n in CLAW_FIXED] + [(n, S @ m["finger"]) for n in CLAW_MOVING]
        return out
    m = sk.leg_mats(*pose_s)
    return [(n, S @ m[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS_S[g]]

def own_moment(info, names_mats, about_x):
    return sum(grams(n, info) / 1000 * (mv(M, info[n][3][None])[0, 0] - about_x) / 10.0 for n, M in names_mats)

PRINTED = (("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2))
RUBBER = (("shoe", 2), ("fpad", 2), ("boot", 2))
I4 = np.eye(4)
FR_M, RL_M, RR_M = np.diag([1.0, -1.0, 1.0, 1.0]), np.diag([-1.0, 1.0, 1.0, 1.0]), np.diag([-1.0, -1.0, 1.0, 1.0])

def support_margin(c, pts3):         # signed distance of the centre of mass from the FR - RL diagonal, positive towards RR
    fr, rl, rr = pts3
    e = rl[:2] - fr[:2]
    d = lambda q: (e[0] * (q[1] - fr[1]) - e[1] * (q[0] - fr[0])) / np.linalg.norm(e)
    return d(c[:2]) * np.sign(d(rr[:2]))

def analysis(s, body, PTS, info, KG):
    others = neighbours(s)
    R = {}
    R["hip"] = sweep(lambda t: claw_hits(s, body, (t, A0, PSI0, 0.0), others), SPLAY)
    R["knee"] = sweep(lambda x: claw_hits(s, body, (SPLAY, x, PSI0, 0.0)), A0)        # stock held the shin square (psi 90): here that pose already clashes
    R["ankle"] = sweep(lambda x: claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
    R["ankle_drawn"] = sweep(lambda x: claw_hits(s, body, (SPLAY, A0, x, 0.0)), PSI0, span=235)
    R["finger"] = finger_limit(s, body, WALK)
    kr, ar = R["knee"][:2], (max(R["ankle"][0], -120.0), min(R["ankle"][1], 120.0))
    R["crouch"] = stance_search(s, body, PTS, info, kr, ar, "crouch", KG)
    R["tall"] = stance_search(s, body, PTS, info, kr, ar, "tall", KG)
    use(GROUPS_C)
    print("ranges", R["hip"][:2], kr, ar, R["ankle"], R["finger"], R["crouch"], R["tall"], flush=True)
    R["fold"] = sk.fold_search(s, body, PTS, kr, ar)
    use(GROUPS_S)
    R["fold_rear"] = [sk.pose_hits(s, body, f["theta"], f["alpha"], f["psi"]) for f in R["fold"]]
    ga, gs, gbad = sk.gripper_check(s)
    R["gripper_rear"] = [float(ga), float(gs), gbad]
    use(GROUPS_C)
    # --- grasps in the plane of the claw, then the leg pose that puts the claw there with the robot at its drawn height
    R["finger_own"] = finger_limit(s, {}, WALK, own=True)
    phi_open = min(R["finger_own"][0], 150.0)
    R["grasp"] = {}
    for obj in ("brick", "capsule", "quarter", "sock"):
        g, n_ok = best_grasp(obj, phi_open, kr, ar)
        if g:
            g["n_ok"] = n_ok
            g["alpha"], g["psi"], g["in_range"] = leg_for(g, kr, ar)
            if g["alpha"] is not None:
                g["u_obj"] = XK + FEM * math.cos(math.radians(g["alpha"])) - g["AX"]
                g["hits"] = claw_hits(s, body, (SPLAY, g["alpha"], g["psi"], g["phi"]), others, held=(obj, obj_matrix(g)))
                g["hits_open"] = [h for h in claw_hits(s, body, (SPLAY, g["alpha"], g["psi"], g["phi"] + 15.0), others) if "finger" in h or "fpad" in h]
        R["grasp"][obj] = g
    # --- three-leg stance for the brick pickup: centre of mass against the FR - RL diagonal
    feet = [mv(FR_M @ leg_mats(*WALK)["shin"], np.array([[SOLE_X, 0, -TIB]]))[0],
            mv(RL_M @ sk.leg_mats(SPLAY, A0, PSI0)["shin"], np.array([[0, 0, -TIB]]))[0], mv(RR_M @ sk.leg_mats(SPLAY, A0, PSI0)["shin"], np.array([[0, 0, -TIB]]))[0]]
    rest = leg_moving(WALK, S=FR_M) + leg_moving(pose_s=(SPLAY, A0, PSI0), S=RL_M) + leg_moving(pose_s=(SPLAY, A0, PSI0), S=RR_M)
    R["com"] = {}
    gb = R["grasp"]["brick"]
    poses = dict(stand=WALK)
    if gb and gb.get("alpha") is not None:
        poses["pickup"] = (SPLAY, gb["alpha"], gb["psi"], gb["phi"])
    for k, pose in poses.items():
        c = com(info, rest + leg_moving(pose), KG * 1000)
        R["com"][k] = [c.tolist(), float(support_margin(c, feet))]
    R["feet"] = [f.tolist() for f in feet]
    # --- lid space and the tray
    h0, h1 = R["hip"][:2]
    R["lid"] = lid_space(s, (h0, h1), (SPLAY - STOCK["hip"][0], SPLAY + STOCK["hip"][1]))
    R["tray"] = tray_reach(s, body, PTS, others, R) if gb else None
    if R["tray"]:
        R["com"]["tray"] = [com(info, rest + leg_moving((R["tray"]["theta"], R["tray"]["alpha"], R["tray"]["psi"], R["tray"]["phi"])), KG * 1000).tolist(), 0.0]
        R["com"]["tray"][1] = float(support_margin(np.array(R["com"]["tray"][0]), feet))
    # --- reach: highest point the thumb's tip touches, the other three feet on the floor in the drawn stance
    Psole = np.array([[SOLE_X, 0.0, -TIB]])
    cands = []
    for al in np.arange(kr[0], kr[1] + 0.01, 2.0):
        for ps in np.arange(ar[0], ar[1] + 0.01, 3.0):
            z = mv(M_shin(al, ps), Psole)[0, 2]
            cands.append((-z, float(al), float(ps)))
    cands.sort()
    R["high"] = None
    for n, (mz, al, ps) in enumerate(cands[:60]):
        if not claw_hits(s, body, (SPLAY, al, ps, 0.0), others):
            R["high"] = dict(z=-mz - FLOOR, alpha=al, psi=ps, tried=n + 1)
            break
    return R

def tray_reach(s, body, PTS, others, R):
    """The front left claw holding the brick of its pickup grasp: a pose that puts the brick over the tray (centre at least 9 mm
    inside the rim) with everything 1 mm above the rim, clear of chassis, tray and the neighbouring legs, and free to open 25 deg more."""
    g = R["grasp"]["brick"]
    Mo = obj_matrix(g)
    body_t = dict(body, **boxed({"tray": s["tray"]}))
    Pc = np.vstack([PTS[n] for n in CLAW_FIXED])
    Pf = mv(Rd(g["phi"]), np.vstack([PTS[n] for n in CLAW_MOVING]))
    Pb = mv(Mo, PTS["brick"])
    cb = mv(Mo, np.array([[0, 0, BRICK[2] / 2]]))
    Pall = np.vstack([Pc, Pf, Pb])
    h0, h1 = R["hip"][:2]
    k0, k1 = R["knee"][:2]
    cands = []
    for th in np.arange(h0, h1 + 0.01, 5.0):
        for al in np.arange(k0, k1 + 0.01, 4.0):
            for ps in np.arange(-120.0, 120.01, 5.0):
                M = Tr(XH, YH, 0) @ Rz(th) @ M_shin(al, ps)
                c = mv(M, cb)[0]
                if abs(c[0]) > TRAY_HL - 9 or abs(c[1]) > TRAY_HW - 9:
                    continue
                zlow = mv(M, Pall)[:, 2].min()
                if zlow < DZ1 + TRAY_H + 1.0:
                    continue
                cands.append((mv(M, Pb)[:, 2].min() - (DZ1 + TRAY_H), float(th), float(al), float(ps), c.tolist()))
    cands.sort()
    R["tray_n"] = len(cands)
    for n, (dz, th, al, ps, c) in enumerate(cands[:60]):
        if claw_hits(s, body_t, (th, al, ps, g["phi"]), others, held=("brick", Mo)):
            continue
        if [h for h in claw_hits(s, body_t, (th, al, ps, g["phi"] + 25.0), others) if "finger" in h or "fpad" in h]:
            continue
        return dict(theta=th, alpha=al, psi=ps, phi=g["phi"], over_rim=float(dz), centre=c, tried=n + 1)
    return None

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    use(GROUPS_C)
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in BODY})
    a = math.radians(SPLAY)
    sp = sole_pt(A0, PSI0)
    fx, fy, rx, ry = XH + sp[0] * math.cos(a), YH + sp[0] * math.sin(a), XH + XA0 * math.cos(a), YH + XA0 * math.sin(a)
    lo, hi = extent(PTS, robot_items(tools=False, hook=False))
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    legtop = max(info[n][2][2] for n in GROUPS_C["coxa"]) - FLOOR
    Md = dict(fixed=I4, coxa=I4, thigh=M_thigh(A0), shin=M_shin(A0, PSI0))
    llo, lhi = extent(PTS, [(n, Md[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS_C[g]])
    # --- masses
    g_claw = sum(grams(n, info) for n in CLAW_FIXED + CLAW_MOVING) + 3.0                        # + ASSUMED 3 g of screws, nuts and the horn
    g_stock = sum(grams(n, info) for n in ("shin", "rail_shin", "boot"))
    KG = ROBOT_KG + 2 * (g_claw - g_stock) / 1000
    print(f"claw: micro servo lying in the shin's head, shaft {-PZ:.1f} mm below the ankle axis and {TIB + PZ:.1f} above the floor, {PX - SOLE_X:+.1f} mm from the sole's centre (inboard)")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools; stock {STOCK['overall'][0]} x {STOCK['overall'][1]} x {STOCK['overall'][2]})")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm, the stock chassis, unchanged; the lid tray is an optional add-on")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm at the front claws (rear {2 * rx:.0f} x {2 * ry:.0f}); feet apart length {fx + rx:.0f} (stock {STOCK['stance'][0]} x {STOCK['stance'][1]}). "
          f"The sole's centre is {SOLE_X:.2f} mm outboard of the stock tip")
    print(f"belly: {ZF0 - FLOOR:.1f} mm (stock)")
    print(f"body top: {bhi[2]:.1f} mm (deck), tray rim {bhi[2] + TRAY_H:.1f} if fitted")
    print(f"leg top: {legtop:.1f} mm (top face of the knee servos, stock); the claw's highest point standing is {mv(Md['shin'], PTS['cshin'])[:, 2].max() - FLOOR:.1f}")
    print(f"leg height: {lhi[2] - llo[2]:.1f} mm in the drawn pose, floor to the top of the knee servo")
    grams_all, pieces = 0.0, 0
    for n, k in PRINTED:
        v = info[n][0] + (info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0)
        grams_all += k * v / 1000 * NYLON
        pieces += k
        print(f"    {n:6s} {v / 1000:6.2f} cm3 = {v / 1000 * NYLON:5.1f} g nylon (x{k})   {info[n][2][0] - info[n][1][0]:.0f} x {info[n][2][1] - info[n][1][1]:.0f} x {info[n][2][2] - info[n][1][2]:.0f} mm")
    tpu = sum(k * grams(n, info) for n, k in RUBBER)
    for n, k in RUBBER:
        print(f"    {n:6s} {info[n][0] / 1000:6.2f} cm3 = {grams(n, info):5.1f} g TPU / rubber (x{k})")
    front = sum(grams(n, info) for n in ("coxa", "link", "cshin", "cap", "finger"))
    rear = sum(grams(n, info) for n in ("coxa", "link")) + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
    print(f"printed: {grams_all:.0f} g solid nylon in {pieces} pieces, whole robot (stock {STOCK['printed'][0]} g in {STOCK['printed'][1]}); TPU / rubber {tpu:.0f} g in 6 pieces (2 shoes, 2 finger pads, 2 stock tips). "
          f"Per front (claw) leg {front:.0f} g in 5 nylon pieces + 2 TPU; per rear leg {rear:.0f} g in 3 (stock). Tray, optional: {info['tray'][0] / 1000 * NYLON:.0f} g")
    print(f"weight at the foot: claw shin {g_claw:.1f} g (nylon {sum(grams(n, info) for n in ('cshin', 'cap', 'finger')):.1f}, TPU {grams('shoe', info) + grams('fpad', info):.1f}, micro servo {MICRO_G}, "
          f"screws and horn 3 ASSUMED) against the stock shin + rail + tip {g_stock:.1f} g: +{g_claw - g_stock:.1f} g per front leg, robot {KG:.3f} kg (brief's 1.1 + 2 claws)")
    # --- clashes in the drawn pose
    g0 = claw_groups(s, *WALK)
    flat = {n: v for g in g0.values() for n, v in g.items()}
    bad = hits(flat, flat, skip=tuple({n, n} for n in flat) + ({"cshin", "shoe"}, {"finger", "fpad"}, {"shoe", "fpad"}))
    bad = sorted(set("/".join(sorted(h.split("/"))) for h in bad))
    bad += hits(flat, body)
    tools = boxed({"pod": tf(s["pod"], leg_mats(*WALK)["shin"])})
    bad += hits(tools, {n: v for n, v in flat.items() if n != "cshin"}) + hits(tools, body)
    use(GROUPS_S)
    g1 = sk.leg_placed(s, SPLAY, A0, PSI0)
    use(GROUPS_C)
    hk = boxed({"hook": tf(s["hook"], sk.leg_mats(SPLAY, A0, PSI0)["shin"])})
    bad += hits(hk, {n: v for g in g1.values() for n, v in g.items() if n != "rail_shin"})
    trayb = boxed({"tray": s["tray"]})
    bad += hits(trayb, body) + [h for g in g0.values() for h in hits(g, trayb)]
    print("clashes in the drawn pose (claw leg pair by pair with the finger shut, leg against chassis and boards, pod on the claw rail, hook on a rear rail, tray on the lid):", bad if bad else "none")
    # --- the slow part, cached by the geometry's hash
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split('if __name__ == "__main__":')[0].encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        R = analysis(s, body, PTS, info, KG)
        R["key"] = key
        json.dump(R, open(cache, "w"), default=float)
    h0, h1, hs0, hs1 = R["hip"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_drawn"]
    ph_max, ph_stop = R["finger"]
    cr, tl = R["crouch"], R["tall"]
    print(f"hip swing: {SPLAY - h0:.0f} deg forward and {h1 - SPLAY:.0f} deg backward of the drawn pose for a front leg (stock {STOCK['hip'][0]} / {STOCK['hip'][1]}); "
          f"stops forward on {', '.join(hs0) or 'nothing'}; backward on {', '.join(hs1) or 'nothing'}")
    print(f"knee range: {k0:+.0f} to {k1:+.0f} deg (stock {STOCK['knee'][0]:+d} to {STOCK['knee'][1]:+d}), claw shut, shin at the drawn {PSI0:.0f} deg to the thigh (square, as stock measured it, clashes: see ankle range); stops on {', '.join(ks0) or 'nothing'} / {', '.join(ks1) or 'nothing'}")
    print(f"ankle range: {j0:+.0f} to {j1:+.0f} deg against its own thigh (stock {STOCK['ankle'][0]:+d} to {STOCK['ankle'][1]:+d}, servo travel 240); stops on {', '.join(js0) or 'nothing'} / {', '.join(js1) or 'nothing'}. "
          f"With the thigh at the drawn angle: {d0:+.0f} to {d1:+.0f} ({', '.join(ds0) or 'nothing'} / {', '.join(ds1) or 'nothing'})")
    print(f"knee torque: {torque(A0, PSI0, KG):.1f} kg.cm standing in a trot (two feet down, {KG:.2f} kg, sole {sp[0] - XK:.0f} mm out from the knee axis) against {RATED:.0f} (stock {STOCK['torque']})")
    print(f"lowest crouch: {cr['h']:.1f} mm overall, 5 mm under belly and brackets; thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}, knee torque {cr['tq']:.1f} kg.cm; rear stock legs checked in the same pose "
          f"(their tips {cr['rear']:+.1f} mm from the claws' floor). Grid 1 x 0.5 deg, solid check, candidate {cr['tried']} (stock {STOCK['crouch']})")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, {tl['h']:.0f} overall; thigh {tl['alpha']:+.0f}, shin {tl['psi']:.1f}, knee {tl['tq']:.1f} kg.cm (limit {RATED / 2:.1f}); candidate {tl['tried']} (stock belly {STOCK['tall']})")
    fmin, fo = R["fold"]
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm seen from above, {fo['h']:.0f} mm high, on the belly; hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f} "
          f"(stock {STOCK['folded'][0]} x {STOCK['folded'][1]} x {STOCK['folded'][2]}). Smallest rectangle {fmin['length']:.0f} x {fmin['width']:.0f} at {fmin['h']:.0f} high. "
          f"stock's fold search run on the claw leg with all four legs posed alike (the rectangle is the claw's, conservative for the rear); rear stock leg in the same poses: "
          f"{'clear' if not any(R['fold_rear']) else R['fold_rear']}")
    a_st = 0.0
    tip_far = XK + FEM + TIB
    print(f"reach: the sole gets {tip_far:.0f} mm from the hip axis with the leg stretched level (stock {XK + FEM + TIB:.0f}); highest touch with the thumb's tip, other three feet on the floor in the drawn stance: "
          + (f"{R['high']['z']:.0f} mm above the floor (thigh {R['high']['alpha']:+.0f}, shin {R['high']['psi']:+.0f}, candidate {R['high']['tried']})" if R["high"] else "no clear pose found"))
    st = [(n, M_thigh(0.0)) for n in ("link", "foot")]
    cl = st + [(n, M_shin(0.0, 0.0)) for n in CLAW_FIXED + CLAW_MOVING]
    sk_ = st + [(n, M_shin(0.0, 0.0)) for n in ("shin", "rail_shin", "boot")]
    lev_k = (sole_pt(0.0, 0.0)[0] - XK) / 10.0
    pay_c, pay_s = (RATED / 2 - own_moment(info, cl, XK)) / lev_k, (RATED / 2 - own_moment(info, sk_, XK)) / ((XK + FEM + TIB - XK) / 10.0)
    print(f"payload: {pay_c * 1000:.0f} g at the sole with the leg stretched level, knee at half its rating (the weakest joint here; lever {lev_k * 10:.0f} mm, the leg's own weight {own_moment(info, cl, XK):.2f} kg.cm). "
          f"Stock {pay_s * 1000:.0f} g. What the claw can lift by friction is separate (below)")
    print(f"tool mount: claw rail on the housing's outer face, standard dovetail {RZ1 - RZ0:.0f} mm long, {RZ0 + TIB:.1f}-{RZ1 + TIB:.1f} mm above the floor as stock, one M3 lock screw + captive nut "
          f"(nut slot opens to the shaft side, under the finger's arm: fit before the finger). One tool per claw leg plus the claw; rear legs and nose stock. Example: pod (PLACEHOLDER) on a claw rail, hook on a rear rail")
    print(f"per leg: front (claw) {front:.0f} g nylon in 5 pieces (coxa, link, cshin, cap, finger) + 2 TPU (shoe, finger pad); 1 pin joint (the finger: servo spline one side, printed journal in the cheek the other, no loose pin); "
          f"screws beyond stock: 2 x M2 ear + nuts, 2 x M2 cap + nuts, 2 small horn screws, 1 horn screw; extra: 1 micro servo and its 3-wire lead to the board. Rear: stock")
    lid = R["lid"]
    print(f"lid space: {lid[1] - lid[0]:.0f} x {2 * lid[2]:.0f} mm (X {lid[0]:+.0f} to {lid[1]:+.0f}) clear of everything the legs carry over the lid through the whole hip swing (front {h0:+.0f}..{h1:+.0f}, rear stock), "
          f"legs in the drawn posture; {legtop - (bhi[2]):.1f} mm of height above the lid to the leg top. The claw does not reach over the lid in the drawn posture, so this is stock's. "
          f"Tray drawn {2 * TRAY_HL:.0f} x {2 * TRAY_HW:.0f} x {TRAY_H:.0f}: {'fits' if lid[0] <= -TRAY_HL and lid[1] >= TRAY_HL and lid[2] >= TRAY_HW else 'DOES NOT FIT'}")
    tr = R["tray"]
    if tr:
        print(f"tray reach: yes. The front left claw holding the brick puts it {tr['over_rim']:.0f} mm above the rim at X {tr['centre'][0]:+.0f}, Y {tr['centre'][1]:+.0f}: hip {tr['theta']:+.0f}, thigh {tr['alpha']:+.0f}, "
              f"shin {tr['psi']:+.0f}, finger {tr['phi']:.0f} and free to open 25 deg more. {R['tray_n']} grid poses reach, candidate {tr['tried']} passed the solid check (chassis, tray, neighbouring legs). Geometry only")
    else:
        print(f"tray reach: NO clear pose found ({R.get('tray_n', 0)} grid poses put the brick over the tray, none of the 60 tried passed the solid check)")
    ga, gs, gbad = R["gripper_rear"]
    print(f"gripper: rear (stock) legs: {'yes, unchanged' if not gbad else 'no: ' + ', '.join(gbad)}; front legs: the claw is the gripper (the baseline finger gripper is not needed and was not checked on the claw rail)")
    # --- the claw itself
    lb, lo_, tipgap = lean_range()
    tipF = np.array([XM, -TIB + RSI])
    tipD = rot2(np.array([[XM, ZTD + 1.0]]), -ph_max, (PX, PZ))[0]
    tipD95 = rot2(np.array([[XM, ZTD + 1.0]]), -PHI_OPEN, (PX, PZ))[0]
    r_tip = math.dist((PX, PZ), (XM, ZTD + 1.0))
    po, po_stop = R["finger_own"]
    tipO = rot2(np.array([[XM, ZTD + 1.0]]), -po, (PX, PZ))[0]
    print(f"jaw opening: finger clear from 0 to {po:.0f} deg against its own leg (stops on {', '.join(po_stop) or 'nothing'}): pad tip to pad tip {np.linalg.norm(tipO - tipF):.0f} mm; "
          f"{np.linalg.norm(tipD95 - tipF):.0f} mm at {PHI_OPEN:.0f} deg. In the drawn standing pose it meets the hip bracket at {ph_max:.0f} deg ({', '.join(ph_stop) or 'nothing'}; tips {np.linalg.norm(tipD - tipF):.0f} mm apart): "
          f"open it after the leg reaches out. Pads {2 * JW - 1:.0f} mm wide; finger {r_tip:.0f} mm from pivot to tip")
    print(f"pinch force: {TQ / r_tip:.1f} N at the finger's tip, {TQ / math.dist((PX, PZ), (XM, (ZTD + 1.0 + ZPF) / 2)):.1f} N mid-pad, from {MTQ} kg.cm stall (half that held continuously); with friction {MU} on both pads "
          f"that lifts about {2 * MU * TQ / r_tip / 9.81 * 1000:.0f} g by friction alone")
    for obj, g in R["grasp"].items():
        if not g:
            print(f"    {obj}: NO grasp found in the plane of the claw")
            continue
        legs = (f"leg: thigh {g['alpha']:+.0f}, shin {g['psi']:+.0f} ({'in range' if g['in_range'] else 'OUT of range'}), object {g['u_obj']:.0f} mm out from the hip axis, solid check "
                f"{'clear' if not g['hits'] else g['hits']}, finger 15 deg wider {'clear' if not g['hits_open'] else g['hits_open']}") if g.get("alpha") is not None else "leg: out of reach at the drawn height"
        need = math.tan(math.radians(math.degrees(math.atan(MU)) - g["margin"]))
        print(f"    {obj}: {'HOLDS' if g['margin'] >= 3 else 'MARGINAL (at the friction limit)' if g['margin'] >= 0 else 'slips'} - shin leans {g['sig']:+.0f} deg, thumb {g['hz']:.1f} mm up, finger at {g['phi']:.0f} deg, friction margin {g['margin']:+.0f} deg "
              f"(cone {math.degrees(math.atan(MU)):.0f}, holds from friction {need:.2f}), contacts {'on both pads' if g['rubber'] else 'NOT both on rubber'} at {g['zc']:.1f} mm up, pinch {g['F']:.1f} N; {g['n_ok']} holding poses found. {legs}")
    print(f"walking with the claw shut and empty: finger tip {tipgap:.1f} mm above the floor with the shin plumb; the sole stays the only contact (finger 1 mm up) for shin lean from "
          f"{-lb:+.1f} deg (lower end in) to {lo_:+.1f} deg (lower end out). Sole {XSH - XM:.0f} x {2 * JW:.0f} mm, corners r {RS:.0f} outside, r {RSI:.0f} on the pad side (stock: 17 mm rubber ball)")
    print(f"walking clearance: finger tip {tipgap:.1f} mm, servo housing {HZ0 + TIB:.1f} mm, claw-rail pod {RZ0 + TIB:.1f} mm above the floor with the shin plumb; lowest exposed pin: the finger's pivot, {TIB + PZ:.0f} mm up")
    c0, m0 = R["com"]["stand"]
    print(f"three-leg stance: centre of mass X {c0[0]:+.1f}, Y {c0[1]:+.1f} standing; it sits {m0:+.1f} mm from the FR-RL diagonal (0 = on the edge of the support triangle when FL lifts)")
    if "pickup" in R["com"]:
        c1, m1 = R["com"]["pickup"]
        print(f"    with FL reaching for the brick: X {c1[0]:+.1f}, Y {c1[1]:+.1f}, {m1:+.1f} mm from the diagonal: shift the body {15 - m1:.0f} mm towards the rear right foot (square to the diagonal) for a 15 mm margin")
    if "tray" in R["com"]:
        c2, m2 = R["com"]["tray"]
        print(f"    with FL over the tray: {m2:+.1f} mm from the diagonal: shift {15 - m2:.0f} mm for 15 mm")
    print("against stock: see the report; leg sizes and servo hole positions are assumed, leads not drawn")
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("cshin", "cap", "finger", "shoe", "fpad", "tray"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image
    gb, gc, gs_ = R["grasp"]["brick"], R["grasp"]["capsule"], R["grasp"]["sock"]
    pick = (SPLAY, gb["alpha"], gb["psi"], gb["phi"])
    Mob = obj_matrix(gb)
    # 1: the whole robot: front left claw closing on a brick, pod on the front right claw rail, hook on a rear rail, tray on the lid
    tray_obj = [("quarter", Tr(-18.0, 0.0, DZ1 + 1.6 - FLOOR)), ("capsule", Tr(14.0, 0.0, DZ1 + 1.6 - FLOOR))]
    t = (10, 0, 40)
    r1 = lc.shot(f"{PRE}_r1.png", files, robot_items(fl=pick, held_l=("brick", Mob), extra=("tray",)) + tray_obj, cam=at(t, (0.78, 0.46, 0.50), 1000), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # 2: side view standing and lowest crouch; below: folded from above, and the brick held over the lid tray
    DS, DC = -165.0, 150.0
    two = robot_items(dx=DS, tools=False, hook=False) + robot_items(fl=(SPLAY, cr["alpha"], cr["psi"], 0.0), fr=(SPLAY, cr["alpha"], cr["psi"], 0.0), rear=(SPLAY, cr["alpha"], cr["psi"]),
                                                                    dx=DC, dz=-cr["floor"], tools=False, hook=False)
    t = (0, 0, 42)
    pa = lc.shot(f"{PRE}_r2a.png", files, two, cam=at(t, (0.0, -1.0, 0.16), 1620), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(1040, 390))
    fold = robot_items(fl=(fo["theta"], fo["alpha"], fo["psi"], 0.0), fr=(fo["theta"], fo["alpha"], fo["psi"], 0.0), rear=(fo["theta"], fo["alpha"], fo["psi"]), dz=-ZF0, tools=False, hook=False)
    t = (0, 0, 40)
    pb = lc.shot(f"{PRE}_r2b.png", files, fold, cam=at(t, (0.0, -0.12, 1.0), 720), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    if tr:
        drop = robot_items(fl=(tr["theta"], tr["alpha"], tr["psi"], tr["phi"]), held_l=("brick", Mob), extra=("tray",), hook=False)
        t = (20, 10, 70)
        pc = lc.shot(f"{PRE}_r2c.png", files, drop, cam=at(t, (0.55, -0.70, 0.60), 760), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    else:
        pc = lc.shot(f"{PRE}_r2c.png", files, robot_items(extra=("tray",), hook=False), cam=at((0, 0, 40), (0.0, -0.12, 1.0), 720), target=(0, 0, 40), fov=24, colours=COLOURS,
                     floor=0.0, spp=spp, size=(520, 390))
    im = Image.new("RGB", (1040, 780))
    im.paste(Image.open(pa).convert("RGB").resize((1040, 390)), (0, 0))
    im.paste(Image.open(pb).convert("RGB").resize((520, 390)), (0, 390))
    im.paste(Image.open(pc).convert("RGB").resize((520, 390)), (520, 390))
    r2 = os.path.join(TMP, f"{PRE}_r2.png")
    im.save(r2)
    # 3: one claw leg: shut with the pod on its rail; open over the brick; closed on the capsule; closed on the sock ball
    def claw_shot(fname, g, obj, phi=None, view=(0.10, -0.95, 0.30), dist=330, tool=False):
        sig, A = (g["sig"], (g["AX"], g["AZ"])) if g else (0.0, (0.0, TIB))
        Ws = Tr(A[0], 0, A[1]) @ Ry_up(sig)
        ph = g["phi"] if phi is None else phi
        it = [(n, Ws) for n in CLAW_FIXED] + [(n, Ws @ Rd(ph)) for n in CLAW_MOVING] + ([("pod", Ws)] if tool else [])
        if g and g.get("alpha") is not None:
            Wt = Ws @ np.linalg.inv(Tr(FEM, 0, 0) @ Ry_up(90.0 - g["psi"]))
            it += [(n, Wt) for n in ("link", "foot", "horn_foot")]
        if obj:
            it.append((obj, I4))
        tg = (0.0, 0.0, 36.0)
        return lc.shot(fname, files, it, cam=at(tg, view, dist), target=tg, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    walk = dict(sig=0.0, AX=0.0, AZ=TIB, phi=0.0, alpha=A0, psi=PSI0)
    q1 = claw_shot(f"{PRE}_r3a.png", walk, None, view=(0.45, -0.85, 0.32), tool=True)
    q2 = claw_shot(f"{PRE}_r3b.png", dict(gb, phi=PHI_OPEN), "brick", view=(0.30, -0.90, 0.35))
    q3 = claw_shot(f"{PRE}_r3c.png", gc, "capsule", view=(0.30, -0.90, 0.30))
    q4 = claw_shot(f"{PRE}_r3d.png", gs_, "sock", view=(0.30, -0.90, 0.30), dist=380)
    im = Image.new("RGB", (1040, 780))
    for k, q in enumerate((q1, q2, q3, q4)):
        im.paste(Image.open(q).convert("RGB").resize((520, 390)), ((k % 2) * 520, (k // 2) * 390))
    r3 = os.path.join(TMP, f"{PRE}_r3.png")
    im.save(r3)
    # 4: one claw leg pulled apart: leg servos and brackets stacked as stock, the claw's parts drawn out along their assembly directions
    Ms = M_shin(A0, PSI0)
    P0 = Tr(0, 0, -FLOOR)
    C = P0 @ Tr(60, 0, -10) @ Ms
    apart = [(n, P0) for n in ("hip", "horn_hip")] + [("coxa", P0 @ Tr(0, 0, 24)), ("knee", P0 @ Tr(0, 0, 60)), ("horn_knee", P0 @ Tr(0, 0, 60)),
             ("link", P0 @ Tr(30, 0, 66) @ M_thigh(A0)), ("foot", P0 @ Tr(30, 0, 96) @ M_thigh(A0)), ("horn_foot", P0 @ Tr(30, 0, 96) @ M_thigh(A0)),
             ("cshin", C), ("cap", C @ Tr(0, -46, 0)), ("micro", C @ Tr(0, -30, 0)), ("finger", C @ Tr(-6, 34, 0)), ("fpad", C @ Tr(6, 34, 0)),
             ("shoe", C @ Tr(0, 0, -22)), ("pod", C @ Tr(26, 0, 0))]
    t = (95, -8, 50)
    r4 = lc.shot(f"{PRE}_r4.png", files, apart, cam=at(t, (0.62, -0.68, 0.40), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    gbad = R["gripper_rear"][2]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 3, gripper leg: the front shins are crab claws, a thumb to walk on and one moving finger",
             [f"A micro servo lies in a head under the ankle. The finger turns on its spline and a printed journal {TIB + PZ:.0f} mm up: no pin near the floor, and walking loads never reach the micro servo.",
              f"Opens {np.linalg.norm(tipO - tipF):.0f} mm tip to tip ({po:.0f} deg), pinch {TQ / r_tip:.1f} N at the tip. Holds the brick and the capsule, the 45 mm ball only just, not a coin. +{g_claw - g_stock:.0f} g per front foot.",
              f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, crouch {cr['h']:.0f}, folded {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f}; ankle {j0:+.0f}..{j1:+.0f} deg (stock -119..+119). "
              f"Rear legs stock. Printed {grams_all:.0f} g nylon in {pieces} pieces. Servo holes assumed, leads not drawn."],
             [(r1, "Whole robot, review colours\nFL claw closes on a brick (body shift not drawn); pod on the FR claw rail, hook on a rear rail"),
              (r2, f"Side: standing {hi[2]:.0f} mm (left), lowest crouch {cr['h']:.0f} mm (right), claws shut\nBelow: folded, {fo['length']:.0f} x {fo['width']:.0f} mm from above; "
                   + ("a claw holding the brick over the lid tray" if tr else "lid tray (no clear drop pose)")),
              (r3, "One claw leg: micro servo on its side in the shin's head (leg servos as stock)\n"
                   f"Shut + pod | open {PHI_OPEN:.0f} deg over a brick | on the capsule | on the sock ball ({'holds' if gs_ and gs_['margin'] >= 3 else 'only just'})"),
              (r4, "One claw leg pulled apart\nHip, bracket, knee, thigh, foot servo (stock); claw shin, cap, micro servo, finger, pads, pod")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin / claw body", COLOURS["cshin"]),
              ("finger", COLOURS["finger"]), ("micro servo", COLOURS["micro"]), ("TPU / rubber", COLOURS["shoe"]), ("tool rails", COLOURS["rail_nose"]),
              ("tools, tray", COLOURS["pod"]), ("leg servos", COLOURS["hip"]), ("objects", COLOURS["brick"])], cols=2)
    print("sheet written")
