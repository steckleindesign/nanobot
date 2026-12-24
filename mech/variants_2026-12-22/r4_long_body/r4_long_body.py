"""Round-4 variant "r4_long_body" (2026-12-23): THE LONG BODY. The stacked-knee chassis stretched to 220 mm so that a real
basket sits between the front and rear hips; crab-claw front legs fill it. CONCEPT FOR REVIEW ONLY, nothing is ordered.

What the extra 41 mm buys
  - the boards move back against the rear pockets, which frees a 38 mm long bay right behind the front hips. The basket has a
    DEEP WELL that drops into that bay through the lid, down to the belly pan. The claws drop bricks at the front of the
    basket, and that is where the well is;
  - behind the well the basket floor lies on the lid over the boards. The rim stays under the top of the knee servos;
  - a cross wall between boards and well closes the longer tub in the middle.
Legs: front = ../stack_leg_claw (unchanged), rear = stock ../sprawl_stacked_knee (unchanged).
Tools: a rake (left) and a brush (right) lie in open troughs on the tub's sides, handles forward. A claw reaches back over its
own hip, slides its thumb under the handle, shuts its finger on it and lifts the tool out with the ankle. No latch: the
handle has two cheeks round the thumb and a stop at its tip, the finger's pinch holds it. The rake also pushes the pile to
the back of the basket, which the bare claw cannot reach.

ASSUMED: everything sprawl_stacked_knee and stack_leg_claw assume (servo case height, shaft offset, screw holes, micro servo
tower, friction 0.5 on TPU); boards 30 g each; 45 g of screws, nuts and leads at the chassis centre; no battery; the trough's
magnet (5 x 2 mm disc) and the steel screw in the tool are NOT drawn. Rake tines, bristles: PLACEHOLDER shapes.

Frames: as stack_leg_claw. Tools are modelled in the SHIN frame of the claw that holds them. Pictures: Z up from the floor.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python r4_long_body.py [spp | check]
  -> r4_long_body.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.optimize import fsolve
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../sprawl_stacked_knee"):
    sys.path.insert(0, os.path.join(HERE, p))
import r4_common as r4
import sprawl_stacked_knee as sk
STRETCH = 41.4                       # mm added between the hips
STK = dict(XH=sk.XH, XE=sk.XE, NX=sk.NX)
sk.XI += STRETCH / 2                 # the stock module reads its globals when a function is called, so this stretches it;
sk.XO, sk.XH, sk.XE, sk.NX = (v + STRETCH / 2 for v in (sk.XO, sk.XH, sk.XE, sk.NX))   # done BEFORE stack_leg_claw copies them
import stack_leg_claw as sc
from stack_leg_claw import (cc, lc, box, rbox, zc, yc, xc, Rz, Ry_up, Tr, mv, tf, vol, boxed, hits, sweep, extent, M_shin, M_thigh, XK, KZ, FEM, TIB, YH, XE, XO, XI,
                            XH, NX, YW, YG, ZF0, DZ0, DZ1, BZ, B2Z, SPLAY, A0, PSI0, FLOOR, RATED, NYLON, TPU, PX, PZ, XM, XSH, SOLE_X, Rd, leg_mats, claw_items,
                            claw_hits, at, I4, FR_M, RL_M, RR_M, WALK, TMP, GROUPS_C, GROUPS_S, CLAW_FIXED, CLAW_MOVING)
HC, YB, YIN, c, FLR = sk.HC, sk.YB, sk.YIN, sk.c, sk.FLR
SLUG, PRE = "r4_long_body", "rlb"
# ---- chassis ----
BX = -XI + 50.5                      # boards' centre: pushed back against the rear pockets
XB0, XB1 = BX + 51.0, BX + 53.0      # cross wall between boards and well
sk.POSTS = [(BX + sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
SCREWS = [(XE - 7.5, 0.0), (-(XE - 7.5), 0.0), (31.0, YW + 3.5), (31.0, -(YW + 3.5))]
QX0, QX1 = BX - 7.0, BX + 7.0        # the trough bracket's foot on the tub's side, between two windows
# ---- basket (chassis frame) ----
BW, BFL = 1.6, DZ1 + 0.2             # wall; underside of the basket's floor on the lid
RIM_F, RIM_R = 55.5, 64.5            # rim height at the front and rear end (leg frame; knee servos' top 65.5)
PLAN = [(74.0, 9.5), (60.0, 19.5), (54.0, 30.0), (12.0, 31.2), (-53.0, 38.5)]                     # half outline, outer; the sides leave room for the parked tools
WELL = [(XB1 + 1.5, 27.0), (52.0, 27.0), (58.5, 18.0), (66.5, 11.5)]                               # half outline of the well, outer
WZ = -3.0                            # the well's underside: 3.5 mm above the belly pan, room for the front hip leads
# ---- tools (shin frame) ----
HOLD = 14.0                          # finger angle on a handle
ZSTOP = -TIB - 0.4                   # the handle's stop under the sole
SX0, SX1, SY = -7.5, 1.5, 4.5        # shaft section
ZHEAD = -138.0                       # start of the working end
ZBR = -124.0                         # the brush is shorter: longer bristles met the rear hip bracket
TROUGH = (-122.0, -91.0)             # trough's span along the shaft
DOCK = (-6.0, 111.5, -95.5)         # hip, thigh, shin with a parked tool in the claw
OPEN = 42.0                          # finger angle for docking
sc.PRE = PRE

def both(half):                      # half outline (y > 0) -> closed outline
    return list(half) + [(x, -y) for x, y in reversed(half)]

def inset(half, w):                  # outline moved inwards by w
    from shapely.geometry import Polygon
    return [tuple(p) for p in list(Polygon(both(half)).buffer(-w, join_style=2).exterior.coords)[:-1]]

def prism(pts, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).polyline([tuple(map(float, p)) for p in pts]).close().extrude(z1 - z0)

def hull_solid(P):                   # convex polyhedron round some points
    P = np.asarray(P, float)
    h = ConvexHull(P)
    mid = P.mean(0)
    faces = []
    for t in h.simplices:
        a, b, d = P[t]
        if np.dot(np.cross(b - a, d - a), a - mid) < 0:
            b, d = d, b
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*q) for q in (a, b, d)], close=True)))
    return cq.Workplane(obj=cq.Solid.makeSolid(cq.Shell.makeShell(faces)))

# ---------------------------------------------------------------- chassis parts
def tub():                           # sprawl_stacked_knee.tub, longer, with the boards at the back and a cross wall
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))
    t = t.union(box(XB0, XB1, -YB - 0.5, YB + 0.5, ZF0 + 0.5, HC).cut(box(XB0 - 1, XB1 + 1, -YB - 1, -YB + 7, 24.0, HC + 1)).cut(box(XB0 - 1, XB1 + 1, YB - 7, YB + 1, 24.0, HC + 1))
                .cut(box(XB0 - 1, XB1 + 1, -12, 12, ZF0 + FLR, 3.0)))                            # leads pass under the well and over the wall's corners
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 1.0), sx * XE))
        t = t.union(rbox(x0, x1, -YG, YG, -3.0, 0.0, 4.0))
        x0, x1 = sorted((sx * (XE - 4.0), sx * XE))
        t = t.union(box(x0, x1, -YG, YG, 0, HC))
        x0, x1 = sorted((sx * XO, sx * (XE - 4.0)))
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, 0, HC))
        x0, x1 = sorted((sx * (XE - 11.0), sx * (XE - 4.0)))
        t = t.union(box(x0, x1, -4.5, 4.5, 0, HC))
    bx = SCREWS[2][0]
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(box(bx - 4.5, bx + 4.5, y0, y1, 12.0, HC))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0)).union(box(NX, NX + sk.RAIL_D, -sk.RAIL_F / 2, sk.RAIL_F / 2, -3.0, 0.5))
    for x, y in sk.POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))
    for x, y in sk.POSTS:
        t = t.cut(zc(x, y, 1.7, ZF0 - 1, BZ + 1)).cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.0).translate((x, y, ZF0 - 0.01)))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        t = t.cut(box(x0, x1, -(YIN - c - 3.0), YIN - c - 3.0, 4.0 if sx < 0 else 0.5, HC - 6.0))
        for sy in (1.0, -1.0):
            for z in (8.0, 24.0):
                for a, b in ((XI, XO), (XE - 4.0, XE)):
                    x0, x1 = sorted((sx * a - sx, sx * b + sx))
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, x0, x1))
        x = sx * (XE - 7.5)
        x0, x1 = sorted((x + sx * 2.9, x - sx * 5.0))
        t = t.cut(zc(x, 0, 1.7, 14.0, HC + 1)).cut(box(x0, x1, -2.9, 2.9, 23.0, 25.7))
    for sy in (1.0, -1.0):
        y = sy * (YW + 3.5)
        y0, y1 = sorted((y - sy * 2.9, y + sy * 5.0))
        t = t.cut(zc(bx, y, 1.7, 11.0, HC + 1)).cut(box(bx - 2.9, bx + 2.9, y0, y1, 23.0, 25.7))
        for x in (BX - 27.0, BX + 27.0):
            y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
            t = t.cut(rbox(x - 17.0, x + 17.0, y0, y1, 3.0, 21.0, 3.0, "|Y"))
        for z in (3.0, 17.0):                                                                 # trough bracket: 2 x M3 through the wall, nuts inside
            y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
            t = t.cut(yc(BX, z, 1.7, y0, y1))
    zl = HC / 2 + 1
    return t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))

def deck():
    d = rbox(-XO, XO, -YW, YW, DZ0, DZ1, 5.0).union(rbox(-XE, XE - 1, -YG, YG, DZ0, DZ1, 4.0))
    d = d.union(rbox(SCREWS[2][0] - 4.5, SCREWS[2][0] + 4.5, -YW - 7.0, YW + 7.0, DZ0, DZ1, 2.0))
    d = d.cut(rbox(BX - 38, BX + 38, -21, 21, DZ0 - 1, DZ1 + 1, 5.0))
    d = d.cut(prism(inset(WELL, -0.5), DZ0 - 1, DZ1 + 1))
    for x, y in SCREWS:
        d = d.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return d

def side_y(x):
    return float(np.interp(x, [p[0] for p in PLAN[::-1]], [p[1] for p in PLAN[::-1]]))

def rim_z(x):
    return RIM_F + (RIM_R - RIM_F) * (PLAN[0][0] - x) / (PLAN[0][0] - PLAN[-1][0])

def above_rim():                     # everything over the sloping rim, for cutting
    x0, x1 = -90.0, 110.0
    return cq.Workplane("XZ").polyline([(x0, rim_z(x0)), (x1, rim_z(x1)), (x1, 150), (x0, 150)]).close().extrude(160).translate((0, 80, 0))

def basket_inside():
    return prism(inset(PLAN, BW), BFL + BW, 80).cut(above_rim()).union(prism(inset(WELL, BW), WZ + BW, BFL + BW + 0.01))

def basket():
    b = prism(both(PLAN), BFL, 80).edges("|Z").fillet(3.0).union(prism(both(WELL), WZ, BFL + 0.5))
    b = b.cut(above_rim())
    lip = prism(inset(PLAN, -1.2), BFL, 80).edges("|Z").fillet(3.5).cut(above_rim()).cut(
          cq.Workplane("XZ").polyline([(-90, 0), (110, 0), (110, rim_z(110) - 2.6), (-90, rim_z(-90) - 2.6)]).close().extrude(160).translate((0, 80, 0)))
    b = b.union(lip).cut(basket_inside())
    for x in np.arange(-44.0, 48.0, 9.0):                                                     # slots, 4.5 mm: smaller than any brick
        for sy in (1.0, -1.0):
            y = side_y(x)
            b = b.cut(rbox(x - 2.25, x + 2.25, sy * y - 3, sy * y + 3, BFL + 5.0, rim_z(x) - 6.0, 2.0, "|Y"))
    for y in np.arange(-27.0, 28.0, 9.0):
        b = b.cut(rbox(PLAN[-1][0] - 3, PLAN[-1][0] + 3, y - 2.25, y + 2.25, BFL + 5.0, rim_z(PLAN[-1][0]) - 6.0, 2.0, "|X"))
    return b

# ---------------------------------------------------------------- tools and troughs
def handle():
    q = sc.rot2(np.array([[XM, -55.0], [XM, -76.5]]), -HOLD, (PX, PZ))                         # the finger pad's face when shut on the handle
    P = [(XM - 0.06, -55.0), (XM - 0.06, ZSTOP), (q[1][0] + 0.06, ZSTOP), (q[1][0] + 0.06, q[1][1]), (q[0][0] + 0.06, q[0][1])]
    h = sc.ext(np.array(P), -12.0, 12.0)
    h = h.union(box(-19.0, 7.0, -16.2, 16.2, ZSTOP - 3.0, ZSTOP))                              # stop plate under the sole
    for sy in (1.0, -1.0):                                                                     # cheeks beside the thumb, flared at the mouth
        y0, y1 = sorted((sy * 13.7, sy * 16.2))
        ck = box(-19.0, 5.0, y0, y1, ZSTOP - 0.1, -64.0)
        wedge = cq.Workplane("YZ").polyline([(sy * 13.6, -63.9), (sy * 15.8, -63.9), (sy * 13.6, -70.0)]).close().extrude(40).translate((-22, 0, 0))
        h = h.union(ck.cut(wedge))
    return h.union(box(SX0, SX1, -SY, SY, ZHEAD, ZSTOP - 2.0))

def rake():                          # PLACEHOLDER working end: tines both ways, so it rakes on the floor and pushes in the basket
    p = handle().union(box(-19.0, 13.0, -16.0, 16.0, ZHEAD - 3.2, ZHEAD))
    for y in np.arange(-10.0, 11.0, 6.7):
        p = p.cut(box(-20, SX0 - 2.5, y - 1.6, y + 1.6, ZHEAD - 5, ZHEAD + 1)).cut(box(SX1 + 2.5, 14, y - 1.6, y + 1.6, ZHEAD - 5, ZHEAD + 1))
    return p

def brush():
    return handle().cut(box(-30, 30, -30, 30, -200, ZBR - 1)).union(box(-9.0, 3.0, -16.0, 16.0, ZBR - 5.0, ZBR))

def bristles():                      # PLACEHOLDER
    return hull_solid([(x * k - 3, y * k, z) for z, k in ((ZBR - 5.0, 1.0), (ZBR - 17.0, 1.07)) for x in (-5, 5) for y in (-15, 15)])

M_DOCK = Tr(XH, YH, 0) @ Rz(DOCK[0]) @ M_shin(DOCK[1], DOCK[2])

def trough():                        # chassis frame, left side
    z0, z1 = TROUGH
    t = box(-3.0, SX1 + 3.0, -SY - 2.6, SY + 2.6, z0, z1)
    slot = cq.Workplane("XY").workplane(offset=z0 - 1).polyline([(SX1 + 0.3, -SY - 0.3), (SX1 + 0.3, SY + 0.3), (-1.0, SY + 0.3), (-3.1, SY + 2.0), (-3.1, -SY - 2.0), (-1.0, -SY - 0.3)]).close().extrude(z1 - z0 + 2)
    foot = box(QX0, QX1, YW + 0.1, YW + 3.1, -3.0, 23.0)
    P = [tuple(q) for q in mv(M_DOCK, np.array([(SX1 + 2.9, y, z) for y in (-SY - 2.5, SY + 2.5) for z in (z0 + 7, z1 - 7)] + [(SX1 + 1.0, y, z) for y in (-SY - 2.5, SY + 2.5) for z in (z0 + 7, z1 - 7)]))]
    arm = hull_solid(P + [(x, YW + 0.1 + d, z) for x in (QX0 + 2, QX1 - 2) for d, z in ((0, 21.0), (3, 21.0), (0, 8.0), (3, 8.0))])
    p = foot.union(arm).union(tf(t, M_DOCK)).cut(tf(slot, M_DOCK))
    for z in (3.0, 17.0):
        p = p.cut(yc(BX, z, 1.7, YW - 1, YW + 40))
        p = p.cut(yc(BX, z, 3.2, YW + 3.2, YW + 40))
    return p

# ---------------------------------------------------------------- build
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars", "basket", "trough", "trough_r")
sc.BODY = sk.BODY = BODY
OBJ = ("brick", "small brick", "cap", "wrapper")
O2 = {"brick": (15.8, 11.4), "small brick": (15.8, 11.4), "cap": (30.0, 12.0), "wrapper": (35.0, 20.0)}       # across the pinch, height
for n_, (w_, h_) in O2.items():
    sc.OBJ2D[n_], sc.OBJ_H[n_] = (sc.rounded(w_, h_, 6.0) if n_ == "wrapper" else sc.rect(-w_ / 2, w_ / 2, 0, h_)), h_
COLOURS = dict(sc.COLOURS, basket="#7fb2e5", trough="#e3b63c", trough_r="#e3b63c", rake="#f0562e", brush="#f0562e", bristles="#2b2b2b")
hexs = lambda c: "#%02x%02x%02x" % tuple(int(255 * v ** (1 / 1.0)) for v in c)
OBCOL = dict(red=hexs(r4.RED), yellow=hexs(r4.YELLOW), blue=hexs(r4.BLUE))
for k_, v_ in OBCOL.items():
    COLOURS["b_" + k_], COLOURS["s_" + k_] = v_, v_
    lc.ROUGH.update({"b_" + k_: 0.18, "s_" + k_: 0.18})
COLOURS.update(cap_=OBCOL["blue"], wrapper_=OBCOL["yellow"])
COLOURS.update({"brick": OBCOL["yellow"], "small brick": OBCOL["red"], "cap": COLOURS["cap"], "wrapper": OBCOL["yellow"]})

def build():
    turn = lambda s: s.rotate((0, 0, 0), (0, 0, 1), 90)                                        # long side across the pinch plane
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()),
             cshin=sc.cshin(), cap=sc.cap(), shoe=sc.shoe(), micro=sc.micro(), finger=sc.finger(), fpad=sc.fpad(),
             tub=tub(), rail_nose=sk.rail_nose(), deck=deck(), board=sk.board(BZ).translate((BX, 0, 0)), board2=sk.board(B2Z).translate((BX, 0, 0)), pillars=sk.pillars(),
             basket=basket(), trough=trough(), rake=rake(), brush=brush(), bristles=bristles())
    s["trough_r"] = s["trough"].mirror("XZ")
    s["brick"], s["small brick"], s["bcap"], s["wrapper"] = turn(r4.brick()), r4.small_brick(), r4.cap(), turn(r4.wrapper())
    for k in OBCOL:
        s["b_" + k], s["s_" + k] = r4.brick(), r4.small_brick()
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.04, 0.2)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"{PRE}_{name.replace(' ', '_')}.ply")
        lc.write_flat(files[name], V, F)
        cen = sol.val().Center()
        info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, info, pts
COLOURS["bcap"] = OBCOL["blue"]
SOL = {"cap": "bcap"}                # test object -> solid name ("cap" is the claw's servo cover)

# ---------------------------------------------------------------- stance: body moved, feet stay
def foot_goal(front):                # drawn foot point in the leg's own plan coordinates (from the hip axis) and its height
    p = sc.sole_pt(A0, PSI0) if front else mv(M_shin(A0, PSI0), np.array([[0, 0, -TIB]]))[0]
    a = math.radians(SPLAY)
    return np.array([p[0] * math.cos(a), p[0] * math.sin(a), p[2]])

def leg_ik(front, sx, sy, shift):    # leg angles with the body moved by shift = (dx, dy) and the foot left where it was
    g = foot_goal(front) - np.array([sx * shift[0], sy * shift[1], 0])
    r, th = math.hypot(g[0], g[1]), math.degrees(math.atan2(g[1], g[0]))
    tipx = SOLE_X if front else 0.0
    f = lambda q: (lambda p: (p[0] - r, p[2] - g[2]))(mv(M_shin(q[0], q[1]), np.array([[tipx, 0, -TIB]]))[0])
    q = fsolve(f, (A0, PSI0))
    assert max(abs(v) for v in f(q)) < 1e-6
    return float(th), float(q[0]), float(q[1])

def stance(shift):
    return dict(fr=leg_ik(True, 1, -1, shift) + (0.0,), rl=leg_ik(False, -1, 1, shift), rr=leg_ik(False, -1, -1, shift))

def scene(fl=WALK, st=None, shift=(0.0, 0.0), held=None, tool_l="parked", tool_r="parked"):
    """All parts with matrices in the body frame. held: (solid, shin matrix) in the left claw; tool_l: parked / held / None."""
    st = st or stance(shift)
    items = [(n, I4) for n in BODY]
    items += claw_items(I4, fl, False, held) + claw_items(FR_M, st["fr"], False)
    items += sc.stock_items(RL_M, st["rl"]) + sc.stock_items(RR_M, st["rr"])
    if tool_l:
        M = M_DOCK if tool_l == "parked" else leg_mats(*fl)["shin"]
        items.append(("rake", M))
    if tool_r:
        items += [("brush", FR_M @ M_DOCK), ("bristles", FR_M @ M_DOCK)]
    return items

def grams(n, info):
    if n in ("hip", "knee", "foot"):
        return r4.SERVO_G
    if n == "micro":
        return r4.MICRO_G
    if n in ("board", "board2"):
        return r4.BOARDS_G / 2
    if n in ("pillars",):
        return 6.0
    if n.startswith("horn"):
        return 0.0
    for o in OBJ:
        if n == SOL.get(o, o):
            return r4.MASS[o]
    if n == "bristles":
        return 1.5
    return info[n][0] / 1000 * (TPU if n in ("shoe", "fpad", "boot") else NYLON)
SCREWS_G = 45.0

def com_of(info, items, load=0.0):   # load: grams of bricks in the basket, at the middle of its volume
    it = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items]
    return r4.com(it + [(SCREWS_G, (0, 0, 12.0))] + ([(load, (18.0, 0.0, 38.0))] if load else []))

def feet_xy(shift, three=True):      # feet in the moved body's frame
    f, r = foot_goal(True), foot_goal(False)
    d = np.array(shift)
    out = [np.array([XH + f[0], -(YH + f[1])]) - d, np.array([-(XH + r[0]), YH + r[1]]) - d, np.array([-(XH + r[0]), -(YH + r[1])]) - d]
    return out if three else out + [np.array([XH + f[0], YH + f[1]]) - d]

def neighbours(s, st):               # the other legs and the parked tools, as placed solids
    g = sc.claw_groups(s, *st["fr"])
    out = {f"front right {n}": v[0].mirror("XZ") for k in g for n, v in g[k].items()}
    sc.use(GROUPS_S)
    out.update({f"rear left {n}": v[0].mirror("YZ") for k, d in sk.leg_placed(s, *st["rl"]).items() for n, v in d.items()})
    sc.use(GROUPS_C)
    return boxed(out)

def clean_self(h, held=None):        # contacts that are meant: the held object / tool on the pads
    return [x for x in h if not (held and held in x and ("shoe" in x or "fpad" in x))]

def lerp(a, b, n):
    return [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in np.linspace(0, 1, n + 1)[1:]]

# ---------------------------------------------------------------- the slow analysis
IN_POLY = np.array(inset(PLAN, BW))
def drop_search(s, body, PTS, others, g, back=False):
    """The front left claw with the brick of its grasp: poses that let it go inside the basket. The thumb is underneath there
    and must slope at least 32 deg (friction 0.5 = 27 deg) so the brick slides off. back: the farthest back instead of the
    one nearest the front third."""
    Mo = sc.obj_matrix(g)
    cb = mv(Mo, np.array([[0, 0, 5.7]]))
    Pc = np.vstack([PTS[n] for n in CLAW_FIXED] + [mv(Rd(g["phi"]), PTS[n]) for n in CLAW_MOVING] + [mv(Mo, PTS["brick"])])
    cands = []
    for th in np.arange(-4.0, 60.0, 4.0):
        for al in np.arange(80.0, 112.1, 4.0):
            for ps in np.arange(-111.0, -60.0, 4.0):
                M = Tr(XH, YH, 0) @ Rz(th) @ M_shin(al, ps)
                down = math.degrees(math.asin(M[2, 2]))
                ctr = mv(M, cb)[0]
                if down < 32.0 or not sc.pip(ctr[None, :2], np.array(both([(x, y - 9) for x, y in PLAN])))[0] or mv(M, Pc)[:, 2].min() < BFL + BW + 1:
                    continue
                cands.append((ctr[0] if back else abs(ctr[0] - 30.0) + 0.5 * abs(ctr[1]) + 0.3 * max(0.0, ctr[2] - 55), float(th), float(al), float(ps), ctr.tolist(), down))
    cands.sort()
    for n, (_, th, al, ps, ctr, down) in enumerate(cands[:80]):
        if clean_self(claw_hits(s, body, (th, al, ps, g["phi"]), others, held=("brick", Mo)), "brick"):
            continue
        if [h for h in claw_hits(s, body, (th, al, ps, g["phi"] + 30.0), others) if "finger" in h or "fpad" in h]:
            continue
        return dict(theta=th, alpha=al, psi=ps, centre=ctr, down=down, tried=n + 1, found=len(cands))
    return dict(found=len(cands), tried=min(80, len(cands)), theta=None)

def pick_path(g, dr):                # joint path floor -> basket
    a = (SPLAY, g["alpha"], g["psi"], g["phi"])
    e = (dr["theta"], dr["alpha"], dr["psi"], g["phi"])
    up = (SPLAY, 45.0, 62.0, g["phi"])
    top = (SPLAY, 95.0, 25.0, g["phi"])
    over = (dr["theta"], dr["alpha"], -60.0, g["phi"])
    return [a] + lerp(a, up, 4) + lerp(up, top, 3) + lerp(top, over, 4) + lerp(over, e, 3)

def dock_path():
    """Claw sliding onto the parked handle: the ankle follows the knee to hold the tilt, so only the thigh's arc makes it drift;
    farther out the ankle is at its -111 stop and the claw tilts. 1 mm steps along the handle's axis from 18 mm; last pose seated."""
    ank = lambda al: max(al - DOCK[1] + DOCK[2], -111.0)
    seat = mv(M_shin(DOCK[1], DOCK[2]), np.array([[XM, 0, -60.0]]))[0]
    d = M_shin(DOCK[1], DOCK[2])[:3, :3] @ np.array([0, 0, -1.0])
    out = []
    for k in range(18, -1, -1):
        def f(q):
            return float(np.dot(mv(M_shin(q[0], ank(q[0])), np.array([[XM, 0, -60.0]]))[0] - seat, d) + k)
        al = float(fsolve(f, DOCK[1] - k)[0])
        out.append((DOCK[0], al, ank(al)))
    return out

def analysis(s, body, PTS, info):
    R = {}
    st0 = stance((0, 0))
    others = neighbours(s, st0)
    parked = boxed({"parked rake": tf(s["rake"], M_DOCK), "parked brush": tf(s["brush"], M_DOCK).mirror("XZ"), "parked bristles": tf(s["bristles"], M_DOCK).mirror("XZ")})
    bodyT = dict(body, **parked)
    R["hip"] = sweep(lambda t: claw_hits(s, bodyT, (t, A0, PSI0, 0.0), others), SPLAY)
    sc.use(GROUPS_S)
    rb = boxed({n: v[0].mirror("YZ") for n, v in bodyT.items()})                               # the rear left leg = the stock front left leg in a mirrored chassis
    R["hip_rear"] = sweep(lambda t: sk.pose_hits(s, rb, t, A0, PSI0), SPLAY)
    rr = boxed({n: v[0].mirror("YZ").mirror("XZ") for n, v in bodyT.items()})                  # the rear right leg, beside the brush
    R["hip_rear_r"] = sweep(lambda t: sk.pose_hits(s, rr, t, A0, PSI0), SPLAY)
    sc.use(GROUPS_C)
    R["knee"] = sweep(lambda x: claw_hits(s, bodyT, (SPLAY, x, PSI0, 0.0)), A0)
    R["ankle"] = sweep(lambda x: claw_hits(s, {}, (SPLAY, 20.0, x, 0.0), pairs=(("thigh", "shin"), ("thigh", "finger"))), PSI0, span=235)
    kr, ar = R["knee"][:2], (max(R["ankle"][0], -120.0), min(R["ankle"][1], 120.0))
    print("ranges", R["hip"], R["hip_rear"], kr, ar, flush=True)
    R["grasp"] = {}
    for o in OBJ:
        g, n_ok = sc.best_grasp(o, 125.0, kr, ar)
        if g:
            g["alpha"], g["psi"], ok = sc.leg_for(g, kr, ar)
            g["hits"] = clean_self(claw_hits(s, bodyT, (SPLAY, g["alpha"], g["psi"], g["phi"]), others, held=(SOL.get(o, o), sc.obj_matrix(g))), SOL.get(o, o)) if ok else ["out of range"]
        R["grasp"][o] = g
        print(o, {k: g[k] for k in ("sig", "phi", "margin", "alpha", "psi", "hits")} if g else None, flush=True)
    gb = R["grasp"]["brick"]
    R["drop"], R["back"] = drop_search(s, bodyT, PTS, others, gb), drop_search(s, bodyT, PTS, others, gb, True)
    print("drop", R["drop"], "back", R["back"], flush=True)
    # --- body shift: smallest along the diagonal towards the rear right that gives 12 mm margin over the whole path
    if R["drop"]["theta"] is not None:
        path = pick_path(gb, R["drop"])
        R["path"] = [list(p) for p in path]
        for q in np.arange(0.0, 45.0, 1.0):
            sh = (-0.55 * q, -0.83 * q)
            st = stance(sh)
            ms = []
            for p in path:
                m, cm = com_of(info, scene(p, st, held=("brick", sc.obj_matrix(gb))))
                ms.append(r4.balance_margin(cm, feet_xy(sh)))
            if min(ms) >= 12.0:
                break
        R["shift"], R["margins"] = list(sh), ms
        full = R["load_g"] = 2.3 * R0["bricks"]
        R["margin_full"] = min(r4.balance_margin(com_of(info, scene(p, st), full)[1], feet_xy(sh)) for p in path)
        oth = neighbours(s, st)
        R["path_hits"] = [clean_self(claw_hits(s, bodyT, p, oth, held=("brick", sc.obj_matrix(gb))), "brick") for p in path]
        sc.use(GROUPS_S)
        R["stance_hits"] = sk.pose_hits(s, rb, *st["rl"]) + sk.pose_hits(s, rr, *st["rr"])
        sc.use(GROUPS_C)
        R["stance_hits"] += claw_hits(s, boxed({n: v[0].mirror("XZ") for n, v in bodyT.items()}), st["fr"])
        print("shift", R["shift"], [round(m, 1) for m in ms], R["path_hits"], R["stance_hits"], flush=True)
        # the other objects over the basket in the brick's drop pose
        R["obj_drop"] = {}
        for o in OBJ:
            g = R["grasp"][o]
            if g:
                p = (R["drop"]["theta"], R["drop"]["alpha"], R["drop"]["psi"], g["phi"])
                R["obj_drop"][o] = [clean_self(claw_hits(s, bodyT, q[:3] + (g["phi"],), oth, held=(SOL.get(o, o), sc.obj_matrix(g))), SOL.get(o, o)) for q in path[1:]]
    # --- tool swap: slide on, shut, lift out
    dk = dock_path()
    R["dock"] = [list(p) for p in dk]
    R["dock_hits"] = [claw_hits(s, bodyT, p + (OPEN,), others) for p in dk]
    G = Tr(XM, 0, -60.0)                                                                       # measured at the middle of the thumb pad
    R["dock_err"] = r4.insertion([leg_mats(*p)["shin"] @ G for p in dk], M_DOCK @ G)
    R["dock_side"] = [float((np.linalg.inv(M_DOCK) @ leg_mats(*p)["shin"] @ G)[0, 3] - XM) for p in dk]
    # how far the open claw may be off at each step before it touches the handle: solids, 0.5 mm steps, each way
    R["dock_room"] = []
    for i in (3, 6, 9, 12, 15, 17):
        P, row = np.linalg.inv(M_DOCK) @ leg_mats(*dk[i])["shin"], []
        for dx, dy in ((0, 1), (0, -1), (-1, 0), (1, 0)):
            q = 0.0
            while q < 10 and not any(vol(tf(s[n], Tr(dx * (q + 0.5), dy * (q + 0.5), 0) @ P @ (Rd(OPEN) if n in CLAW_MOVING else I4)), s["rake"]) > 0.5 for n in ("shoe", "cshin", "finger", "fpad")):
                q += 0.5
            row.append(q)
        R["dock_room"].append([R["dock_err"][i][0]] + row)
    print("room (to go, +y, -y, thumb up, thumb down)", R["dock_room"], flush=True)
    nor = {k: v for k, v in bodyT.items() if k != "parked rake"}
    R["shut_hits"] = clean_self(claw_hits(s, nor, DOCK + (HOLD,), others, held=("rake", I4)), "rake")
    lift = [(DOCK[0], DOCK[1], DOCK[2] + k, HOLD) for k in range(0, 45, 3)] + lerp((DOCK[0], DOCK[1], DOCK[2] + 42, HOLD), (DOCK[0], 104.0, -20.0, HOLD), 3) \
        + lerp((DOCK[0], 104.0, -20.0, HOLD), (SPLAY, 95.0, 20.0, HOLD), 3) + lerp((SPLAY, 95.0, 20.0, HOLD), (SPLAY, 25.0, 45.0, HOLD), 5)
    R["lift"] = [list(p) for p in lift]
    R["lift_hits"] = [clean_self(claw_hits(s, nor, p, others, held=("rake", I4)), "rake") for p in lift]
    print("dock", R["dock_err"], R["dock_hits"], "shut", R["shut_hits"], "lift", R["lift_hits"], flush=True)
    # misalignment the docking stands: the open claw moved off its seated-minus-8 mm pose until it touches the handle
    # --- rake in the basket: the farthest back its blade gets with its lower edge within 14 mm of the floor
    cands = []
    blade = np.array([[x, y, z] for x in (-19, 13) for y in (-16, 16) for z in (ZHEAD - 3.2, ZHEAD)], float)
    for th in np.arange(0.0, 50.0, 4.0):
        for al in np.arange(84.0, 112.1, 4.0):
            for ps in np.arange(-111.0, -50.0, 3.0):
                M = Tr(XH, YH, 0) @ Rz(th) @ M_shin(al, ps)
                B = mv(M, blade)
                if sc.pip(B[:, :2], IN_POLY).all() and BFL + BW + 0.5 < B[:, 2].min() < BFL + BW + 14:
                    cands.append((float(B[:, 0].min()), float(th), float(al), float(ps), float(B[:, 2].min() - BFL - BW)))
    cands.sort()
    R["rake_back"] = None
    for cnd in cands[:60]:
        if not clean_self(claw_hits(s, nor, cnd[1:4] + (HOLD,), others, held=("rake", I4)), "rake"):
            R["rake_back"] = cnd
            break
    print("rake", len(cands), R["rake_back"], flush=True)
    # --- the rake on the floor in front of the robot, shaft leaning out: farthest clear pose
    R["rake_floor"] = None
    Pk = PTS["rake"]
    best = []
    for sig in np.arange(35.0, 76.0, 2.5):
        low = mv(Ry_up(sig), Pk)[:, 2].min()
        sa = (FLOOR + 0.3 - low - KZ) / FEM
        if abs(sa) < 1:
            al = math.degrees(math.asin(sa))
            pose = (SPLAY, al, al + 90 - sig, HOLD)
            tip = mv(leg_mats(*pose)["shin"], Pk)
            if kr[0] <= al <= kr[1] and ar[0] <= pose[2] <= ar[1]:
                best.append((float(np.hypot(tip[:, 0] - XH, tip[:, 1] - YH).max()), pose))
    for far, pose in sorted(best, reverse=True):
        if not clean_self(claw_hits(s, nor, pose, others, held=("rake", I4)), "rake"):
            R["rake_floor"] = [far, list(pose)]
            break
    sh = R["shift"]
    st = stance(sh)
    R["swap_margins"] = [r4.balance_margin(com_of(info, scene(tuple(p) + (OPEN,), st))[1], feet_xy(sh)) for p in dk] + \
        [r4.balance_margin(com_of(info, scene(tuple(p), st, tool_l="held"))[1], feet_xy(sh)) for p in lift + ([tuple(R["rake_floor"][1])] if R["rake_floor"] else [])]
    print("rake floor", R["rake_floor"], "swap margin", min(R["swap_margins"]), flush=True)
    KG = R0["mass"] / 1000
    R["crouch"] = sc.stance_search(s, body, PTS, info, kr, ar, "crouch", KG)
    R["tall"] = sc.stance_search(s, body, PTS, info, kr, ar, "tall", KG)
    R["fold"] = sk.fold_search(s, bodyT, PTS, kr, ar)
    hi = []
    for al in np.arange(kr[0], kr[1] + 0.01, 2.0):
        for ps in np.arange(ar[0], ar[1] + 0.01, 3.0):
            hi.append((-mv(M_shin(al, ps), np.array([[SOLE_X, 0, -TIB]]))[0, 2], float(al), float(ps)))
    hi.sort()
    R["high"] = next(((-z - FLOOR, a, p) for z, a, p in hi[:60] if not claw_hits(s, bodyT, (SPLAY, a, p, 0.0), others)), None)
    sc.STOCK["hip"] = (51, 115)
    R["lid"] = sc.lid_space(s, R["hip"][:2], R["hip_rear"][:2])
    return R

# ---------------------------------------------------------------- the cost of length
def section_I(sol, x):               # second moment (mm4, about the level neutral axis) and area of a slice at x, from a 0.25 mm raster of the solid
    sl = sol.intersect(box(x - 0.05, x + 0.05, -80, 80, -40, 60))
    p = cq.Workplane(obj=sl.val())
    A = p.val().Volume() / 0.1
    zc_ = p.val().Center().z
    M = np.array(cq.Shape.matrixOfInertia(p.val()))                                            # integral of (y2 + z2) etc. about the centre of mass
    Iyy, Ixx, Izz = M[1][1], M[0][0], M[2][2]
    return (Iyy + Ixx - Izz) / 2 / 0.1, A, zc_                                                 # integral z^2 dA

def bending(tubs, decks, xh, foot, W_N, xs):
    """Midspan sag of tub + lid acting separately (no shear between them), all weight at the middle, held at the feet. E 1500 MPa ASSUMED."""
    Imin = min(section_I(tubs, x)[0] for x in xs)
    L = 2 * xh
    return Imin, W_N / 2 * (xh + foot), W_N * L ** 3 / (48 * 1500 * Imin)

def reach_study():
    """How far inwards from the hip axis the thumb's tip gets with the thumb sloping >= 32 deg and its tip over the rim, for longer legs."""
    out = {}
    for name, f, t in (("as drawn", 0, 0), ("thigh +20", 20, 0), ("shin +20", 0, 20), ("both +20", 20, 20)):
        best = 0
        for al in np.arange(60, 112.1, 2):
            for down in np.arange(32, 70, 1):
                if al - 180 - down < -111:
                    continue
                a, d = math.radians(al), math.radians(180 + down)
                x = XK + (FEM + f) * math.cos(a) + (TIB + t) * math.cos(d)
                z = KZ + (FEM + f) * math.sin(a) + (TIB + t) * math.sin(d)
                if z >= 52.0:
                    best = max(best, -x)
        out[name] = best
    return out

R0 = {}
PRINTED = (("tub", 1), ("deck", 1), ("basket", 1), ("trough", 2), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2), ("rake", 1), ("brush", 1))

def bricks_in(count=15, seed=5):    # bricks for the pictures: random turns, each lowered to the lowest place where its box touches nothing (no physics)
    rng = np.random.default_rng(seed)
    P_up, P_well = np.array(inset(PLAN, BW + 0.3)), np.array(inset(WELL, BW + 0.3))
    Rx = lambda a: np.array([[1, 0, 0, 0], [0, math.cos(math.radians(a)), -math.sin(math.radians(a)), 0], [0, math.sin(math.radians(a)), math.cos(math.radians(a)), 0], [0, 0, 0, 1.0]])
    placed, out = [], []
    def apart(A, B):                 # separating axis test, boxes as (centre, axes, half sizes)
        d = B[0] - A[0]
        ax = [*A[1].T, *B[1].T] + [np.cross(u, v) for u in A[1].T for v in B[1].T]
        return any(abs(d @ n) > sum(abs(X[1][:, i] @ n) * X[2][i] for X in (A, B) for i in range(3)) for n in ax if n @ n > 1e-6)
    for i in range(count):
        small = i % 5 == 3
        h = np.array([8.0 if small else 16.0, 8.0, 5.8])
        best = None
        for _ in range(130):
            x, y = (rng.uniform(36, 66), rng.uniform(-20, 20)) if i < 5 else (rng.uniform(-50, 62), rng.uniform(-32, 32))
            M = Rz(rng.uniform(0, 360)) @ Rx(rng.choice([0, 0, 90, 90 if i < 5 else 0, 180 if i > 9 else 0]))
            cor = np.array([[a * h[0], b * h[1], c_ * h[2]] for a in (-1, 1) for b in (-1, 1) for c_ in (-1, 1)]) @ M[:3, :3].T
            if not sc.pip(cor[:, :2] + (x, y), P_up).all():
                continue
            inwell = sc.pip(cor[:, :2] + (x, y), P_well).all()
            z = (WZ + BW if inwell else BFL + BW) + 0.2 - cor[:, 2].min()
            while not all(apart((np.array([x, y, z]), M[:3, :3], h), q) for q in placed):
                z += 1.0
            if best is None or z < best[0]:
                best = (z, x, y, M)
        z, x, y, M = best
        placed.append((np.array([x, y, z]), M[:3, :3], h))
        out.append((("s_" if small else "b_") + ("red", "blue", "yellow")[i % 3], Tr(x, y, z) @ M @ Tr(0, 0, -5.7)))
    return out

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    sc.use(GROUPS_C)
    s, files, info, PTS = build()
    print("solids", {n: len(s[n].solids().vals()) for n in ("tub", "deck", "basket", "trough", "rake", "brush")}, flush=True)
    body = boxed({n: s[n] for n in BODY})
    vb = basket_inside().val().Volume() / 1000
    bn = r4.basket_numbers(0, 0, 0, vb)
    items0 = scene()
    mass, com0 = com_of(info, items0)
    R0.update(mass=mass, bricks=bn["bricks"])
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split('R0 = {}')[0]).encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) else {}
    if R.get("key") != key:
        flat = boxed({n: tf(s[n], M_DOCK) for n in ("rake",)})
        bad = hits({k: body[k] for k in ("basket", "trough")}, {k: v for k, v in body.items() if k not in ("basket", "trough", "trough_r")}) + hits({"basket": body["basket"]}, {"trough": body["trough"]}) + hits(flat, body)
        print("chassis, basket, trough, parked rake against each other:", bad or "none", flush=True)
        R = analysis(s, body, PTS, info)
        R["body_bad"], R["key"] = bad, key
        json.dump(R, open(cache, "w"), default=float)
    h, hr, k, j = R["hip"], R["hip_rear"], R["knee"], R["ankle"]
    KG = mass / 1000
    stand = [(n, Tr(0, 0, -FLOOR) @ M) for n, M in items0]
    legs_only = [q for q in stand if q[0] not in ("rake", "brush", "bristles")]
    lo, hi = extent(PTS, legs_only)
    lt, ht = extent(PTS, stand)
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY if n not in ("trough", "trough_r")])
    legtop = info["coxa"][2][2] - FLOOR if info["coxa"][2][2] > info["knee"][2][2] else info["knee"][2][2] - FLOOR
    ff, fr_ = foot_goal(True), foot_goal(False)
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm without tools; with rake and brush parked {ht[0] - lt[0]:.0f} x {ht[1] - lt[1]:.0f} x {ht[2]:.0f}")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + cc.OFF):.0f} x {DZ1 - ZF0:.1f} mm (basket rim {rim_z(PLAN[-1][0]) - ZF0:.1f})")
    print(f"stance: {XH * 2 + ff[0] + fr_[0]:.0f} x {2 * (YH + ff[1]):.0f} mm")
    print(f"belly: {ZF0 - FLOOR:.1f} mm")
    print(f"body top: lid {DZ1 - FLOOR:.1f} mm, basket rim {rim_z(PLAN[0][0]) - FLOOR:.0f} front to {rim_z(PLAN[-1][0]) - FLOOR:.0f} rear")
    print(f"leg top: {legtop:.1f} mm; a parked tool's handle reaches {ht[2]:.0f}")
    cr, tl = R["crouch"], R["tall"]
    print(f"lowest crouch: {cr['h']:.1f} mm without tools (thigh {cr['alpha']:+.0f}, shin {cr['psi']:.1f}); with tools parked {info['rake'][0] * 0 + mv(M_DOCK, PTS['rake'])[:, 2].max() - cr['floor']:.0f}")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, knee {tl['tq']:.1f} kg.cm (thigh {tl['alpha']:+.0f}, shin {tl['psi']:.1f})")
    tot = pcs = 0
    for n, q in PRINTED:
        v = info[n][0] + (info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0)
        tot, pcs = tot + q * v / 1000 * NYLON, pcs + q
        print(f"    {n:7s} {v / 1000 * NYLON:5.1f} g x{q}")
    tpu = sum(q * grams(n, info) for n, q in (("shoe", 2), ("fpad", 2), ("boot", 2)))
    print(f"printed: {tot:.0f} g nylon in {pcs} pieces (basket, 2 troughs, 2 tools included), TPU {tpu:.0f} g in 6")
    print(f"hip swing: front {SPLAY - h[0]:.0f} forward / {h[1] - SPLAY:.0f} backward (stops {h[2]} / {h[3]}); rear {SPLAY - hr[0]:.0f} / {hr[1] - SPLAY:.0f} (stops {hr[2]} / {hr[3]}), beside the brush {SPLAY - R['hip_rear_r'][0]:.0f} / {R['hip_rear_r'][1] - SPLAY:.0f} ({R['hip_rear_r'][3]}), tools parked")
    print(f"knee range: {k[0]:+.0f} to {k[1]:+.0f}   ankle range: front {j[0]:+.0f} to {j[1]:+.0f}, rear stock -119 to +119")
    print(f"knee torque: {sc.torque(A0, PSI0, KG):.1f} kg.cm in a trot at {KG:.2f} kg, {sc.torque(A0, PSI0, KG + R['load_g'] / 1000):.1f} with a full basket, of {RATED:.0f}")
    print(f"leg height: {legtop:.1f} mm, floor to the top of the knee servo (stock)")
    fo = R["fold"][1]
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm, all four legs posed alike, on the belly, tools parked during the check (hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f})")
    print(f"reach: {XK + FEM + TIB:.0f} mm from the hip axis; highest touch {R['high'][0]:.0f} mm; with the rake on the floor {R['rake_floor'][0]:.0f} mm from the hip axis" if R["high"] and R["rake_floor"] else f"reach: {XK + FEM + TIB:.0f}; high {R['high']}, rake {R['rake_floor']}")
    cl = [(n, M_thigh(0.0)) for n in ("link", "foot")] + [(n, M_shin(0.0, 0.0)) for n in CLAW_FIXED + CLAW_MOVING]
    lev = (sc.sole_pt(0, 0)[0] - XK) / 10
    print(f"payload: {(RATED / 2 - sc.own_moment(info, cl, XK)) / lev * 1000:.0f} g at the tip, leg level, knee at half rating; the claw's friction grip is the lower limit, {2 * sc.MU * sc.TQ / 50.4 / 9.81 * 1000:.0f} g")
    print(f"tool mount: claw jaws (cheeks and stop on the tool's handle), plus the 22 mm rail on every shin and the nose rail; one jaw tool and one rail tool per front leg")
    print(f"per leg: front {sum(grams(n, info) for n in ('coxa', 'link', 'cshin', 'cap', 'finger')):.0f} g nylon in 5 + 2 TPU, 1 micro servo; rear {sum(grams(n, info) for n in ('coxa', 'link', 'shin', 'rail_shin')):.0f} g in 3")
    ld = R["lid"]
    print(f"lid space: {ld[1] - ld[0]:.0f} x {2 * ld[2]:.0f} mm clear of the drawn-posture sweep (before the basket goes on); {legtop - DZ1 + FLOOR:.1f} mm high")
    ins = basket_inside().val().BoundingBox()
    print(f"basket: {ins.xmax - ins.xmin:.0f} long x {2 * (PLAN[2][1] - BW):.0f}-{2 * (PLAN[-1][1] - BW):.0f} wide x {rim_z(PLAN[0][0]) - BFL - BW:.0f}-{rim_z(PLAN[-1][0]) - BFL - BW:.0f} deep mm, {BFL + BW - WZ - BW:.0f} more in the well; "
          f"{vb:.0f} ml (well {prism(inset(WELL, BW), WZ + BW, BFL + BW).val().Volume() / 1000:.0f}), {bn['bricks']} bricks loose (volume x 0.45 / 5.73); lifts out by hand; rim {rim_z(PLAN[-1][0]) - FLOOR:.0f} mm above the floor. "
          f"stack_leg_claw's tray {(2 * sc.TRAY_HL - 3.2) * (2 * sc.TRAY_HW - 3.2) * (sc.TRAY_H - 1.6) / 1000:.0f} ml")
    d_, bk = R["drop"], R["back"]
    print(f"pick to basket: front claws. Drop: hip {d_['theta']:.0f}, thigh {d_['alpha']:.0f}, shin {d_['psi']:.0f}; brick centre X {d_['centre'][0]:+.0f} Y {d_['centre'][1]:+.0f}, {d_['centre'][2] - BFL - BW:.0f} mm above the floor of the basket, thumb slopes {d_['down']:.0f} deg. "
          f"Shift {-R['shift'][0]:.0f} back, {-R['shift'][1]:.0f} to the right ({math.hypot(*R['shift']):.0f} mm); margin {min(R['margins']):.1f} mm least of {len(R['margins'])} poses, {R['margin_full']:.1f} with {R['load_g']:.0f} g in the basket. "
          f"Clashes {[x for x in R['path_hits'] if x] or 'none'}; stance legs {R['stance_hits'] or 'clear'}")
    for o in OBJ:
        g = R["grasp"][o]
        if g:
            print(f"    {o}: finger {g['phi']:.0f} deg, friction margin {g['margin']:+.0f} deg, floor pose {g['hits'] or 'clear'}, path to the basket {[x for x in R['obj_drop'][o] if x] or 'clear'}")
    print(f"    farthest back a bare claw drops a brick: centre X {bk['centre'][0]:+.0f}; the basket ends at X {PLAN[-1][0] + BW:.0f}. Rake blade gets to X {R['rake_back'][0] if R['rake_back'] else float('nan'):.0f}, {R['rake_back'][4] if R['rake_back'] else 0:.0f} mm above the basket floor", flush=True)
    print("    longer front legs, thumb tip inwards from the hip axis:", {a: round(b) for a, b in reach_study().items()})
    print("tool swap: chassis parts, basket and parked rake against each other:", R["body_bad"] or "none")
    for e, sd, hh in zip(R["dock_err"], R["dock_side"], R["dock_hits"]):
        print(f"    {e[0]:4.0f} mm to go: off {sd:+5.2f} mm (plus = thumb clear below the handle), tilt {e[2]:.1f} deg, twist {e[3]:.1f}, {hh or 'clear'}")
    print("    room before the open claw touches the handle [to go, +y, -y, finger side, thumb side]:", R["dock_room"])
    print(f"    shut on the handle: {R['shut_hits'] or 'clear'}; lift-out {len(R['lift'])} poses: {[x for x in R['lift_hits'] if x] or 'clear'}; margin in the whole swap {min(R['swap_margins']):.1f} mm")
    hd = sum(grams("rake", info) for _ in (0,))
    zc_t = info["rake"][3][2]
    print(f"    rake {hd:.0f} g, its centre {zc_t:.0f} along the shaft, trough {TROUGH[0]:.0f} to {TROUGH[1]:.0f}: {'rests in the trough by itself' if TROUGH[0] < zc_t < TROUGH[1] else 'NOT balanced on the trough: needs the magnet'}; brush centre {info['brush'][3][2]:.0f}")
    print("tools carried: 2 in troughs on the sides (rake left, brush right), any rail tools extra")
    print("servos: 12 bus + 2 micro (MG90S / MG92B class), each on its own 3-wire PWM lead from the main board")
    print(f"mass: {mass:.0f} g with empty basket, rake and brush, no battery; centre of mass X {com0[0]:+.1f} Y {com0[1]:+.1f}")
    # --- cost of the length
    R_long = max(np.hypot(*mv(M, PTS[n])[:, :2].T).max() for n, M in legs_only)
    def shifted(M):
        M = M.copy(); M[0, 3] -= math.copysign(STRETCH / 2, M[0, 3]); return M
    R_st = max(np.hypot(*mv(shifted(M), PTS[n])[:, :2].T).max() for n, M in legs_only if n not in BODY)
    tl_, dl_ = s["tub"], s["deck"]
    long_ = (tl_, dl_)
    save = {q: getattr(sk, q) for q in ("XI", "XO", "XH", "XE", "NX", "POSTS")}
    for q in ("XI", "XO", "XH", "XE", "NX"):
        setattr(sk, q, save[q] - STRETCH / 2)
    sk.POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
    st_tub, st_deck = sk.tub(), sk.deck()
    for q, v in save.items():
        setattr(sk, q, v)
    W_ = KG * 9.81
    bl = bending(tl_, dl_, XH, fr_[0], W_, (BX - 27, BX, BX + 27, 45, 52))
    bs = bending(st_tub, st_deck, STK["XH"], fr_[0], W_, (-26, 0, 26))
    g_ = lambda q: q.val().Volume() / 1000 * NYLON
    print(f"cost of length: tub + lid {g_(tl_) + g_(dl_):.0f} g against stock {g_(st_tub) + g_(st_deck):.0f}; basket {grams('basket', info):.0f} g, troughs {2 * grams('trough', info):.0f}, tools {grams('rake', info) + grams('brush', info) + 1.5:.0f}")
    print(f"    turning on the spot sweeps a {2 * R_long:.0f} mm circle against {2 * R_st:.0f} (same legs on the stock length)")
    print(f"    bending, all weight at the middle, feet as supports: {bl[1]:.0f} N.mm against {bs[1]:.0f}; tub alone, weakest slice I {bl[0]:.0f} mm4 against {bs[0]:.0f}; sag {bl[2]:.3f} mm against {bs[2]:.3f} (E 1500 MPa ASSUMED; stress {bl[1] * 30 / bl[0]:.1f} MPa). Twist in a trot is NOT computed")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- pictures
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "basket", "trough", "rake", "brush", "cshin", "cap", "finger", "shoe", "fpad", "coxa", "link", "shin"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    from PIL import Image
    def mesh(name, sol, col):
        vs, ts = sol.val().tessellate(0.1, 0.3)
        files[name] = os.path.join(TMP, f"{PRE}_{name}.ply")
        lc.write_flat(files[name], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
        COLOURS[name] = col
    out_ = box(-XE, NX, -YW, YW, 0.1, 0.5).cut(box(-XE + 2, NX - 2, -YW + 2, YW - 2, 0, 1))
    mesh("ghost_out", out_, "#d6249f")
    W0 = lambda it, sh=(0, 0): [(n, Tr(sh[0], sh[1], -FLOOR) @ M) for n, M in it]
    load = [(n, M) for n, M in bricks_in()]
    gb = R["grasp"]["brick"]
    Mob = sc.obj_matrix(gb)
    path = [tuple(p) for p in R["path"]]
    sh = R["shift"]
    st = stance(sh)
    small = lambda f, it, cam, t, dist, size, fov=24: lc.shot(f"{PRE}_{f}.png", files, it, cam=at(t, cam, dist), target=t, fov=fov, colours=COLOURS, floor=0.0, spp=spp, size=size, extra=key_left(t) if cam[1] < 0 else None)
    def key_left(t):                  # cameras on the robot's right: the key light moves to its left, or it stands in the picture
        o = [t[0] + 220, t[1] + 260, t[2] + 520]
        return {"key": {"type": "rectangle", "to_world": lc.T().look_at(origin=o, target=list(map(float, t)), up=[0, 0, 1]) @ lc.T().scale([220, 220, 1]),
                        "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.2, 4.1, 3.9]}}}}
    floor_b = [("b_yellow", Tr(245, 150, 0) @ Rz(30)), ("b_blue", Tr(205, -15, 0) @ Rz(-50)), ("s_red", Tr(232, 60, 0) @ Rz(15))]
    want = [int(a[1:]) for a in sys.argv if a[0] == "p" and a[1:].isdigit()] or [1, 2, 3, 4]
    def pair(name, a, b):
        im = Image.new("RGB", (1040, 780), "white")
        im.paste(Image.open(a).convert("RGB").resize((1040, 387)), (0, 0)); im.paste(Image.open(b).convert("RGB").resize((1040, 387)), (0, 393))
        f = os.path.join(TMP, f"{PRE}_{name}.png"); im.save(f); return f
    r1, r2, r3, r4_ = (os.path.join(TMP, f"{PRE}_r{q}.png") for q in (1, 2, 3, 4))
    rf = R["rake_floor"][1]
    if 1 in want:
        small("r1", W0(scene(tuple(rf), st, tool_l="held") + load, sh) + floor_b, (0.80, -0.42, 0.66), (42, 34, 36), 1080, (1040, 780))
    if 2 in want:
        a = small("r2a", W0(scene(path[0], st, held=("brick", Mob)) + load, sh) + [("ghost_out", I4)], (0.72, -0.42, 0.62), (40, 26, 44), 1120, (1040, 387), 30)
        b = small("r2b", W0(scene(path[-1], st, held=("brick", Mob)) + load, sh) + [("ghost_out", I4)], (0.22, -0.72, 0.62), (22, 14, 72), 800, (1040, 387), 30)
        pair("r2", a, b)
    if 3 in want:
        dkp = tuple(R["dock"][0]) + (OPEN,)
        a = small("r3a", W0(scene(dkp, st), sh), (0.22, 0.90, 0.42), (2, 40, 104), 980, (1040, 387), 30)
        b = small("r3b", W0(scene(tuple(R["lift"][13]), st, tool_l="held"), sh), (0.22, 0.90, 0.42), (2, 40, 104), 980, (1040, 387), 30)
        pair("r3", a, b)
    if 4 in want:
        P = lambda x, y, z: Tr(x, y, z - FLOOR)
        ap = [(n, P(0, 0, 0)) for n in ("tub", "rail_nose")] + [(n, P(0, 0, 42)) for n in ("board", "board2", "pillars")] + [("deck", P(0, 0, 72)), ("basket", P(0, 0, 112))]
        ap += [("trough", P(0, 28, 0)), ("rake", P(0, 58, 14) @ M_DOCK), ("trough_r", P(0, -28, 0)), ("brush", P(0, -58, 14) @ FR_M @ M_DOCK), ("bristles", P(0, -58, 14) @ FR_M @ M_DOCK)]
        Lm = leg_mats(*WALK)
        D = lambda x, y, z: P(95 + x, 5 + y, z) @ Tr(XH, YH, 0) @ Rz(-60) @ Tr(-XH, -YH, 0)
        ap += [(n, D(-10, 0, 0) @ Lm["fixed"]) for n in ("hip", "horn_hip")] + [("coxa", D(-10, 0, 40) @ Lm["coxa"])] + [(n, D(-10, 0, 72) @ Lm["coxa"]) for n in ("knee", "horn_knee")]
        ap += [("link", D(30, 30, 30) @ Lm["thigh"])] + [(n, D(30, 30, 62) @ Lm["thigh"]) for n in ("foot", "horn_foot")]
        C = D(55, 40, 0) @ Lm["shin"]
        ap += [("cshin", C), ("shoe", C), ("cap", C @ Tr(0, -20, 0)), ("micro", C @ Tr(0, -46, 0)), ("finger", C @ Tr(-34, 0, 0)), ("fpad", C @ Tr(-28, 0, 0))]
        small("r4", ap, (0.42, 0.90, 0.42), (68, 10, 88), 1180, (1040, 780))
    print("rendered", want)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Long body: 41 mm more between the hips makes room for a real basket with a deep well",
             [f"Basket {vb:.0f} ml, about {bn['bricks']} loose LEGO 2x4 bricks (the round-3 lid tray: 2), lifts out by hand. The well sits right where the claws let go. Rim below the knee servos.",
              f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, {mass / 1000:.2f} kg. Turning circle {2 * R_long:.0f} mm (stock length {2 * R_st:.0f}). Parked tool handles stand {ht[2] - legtop:.0f} mm above the knees.",
              f"Each front claw takes its own tool from the side: rake left, brush right. The rake also pushes the pile to the back, {abs(bk['centre'][0] - R['rake_back'][0]) if R['rake_back'] else 0:.0f} mm beyond a bare claw."],
             [(r1, "Raking bricks into reach, basket loaded\nLeft claw holds the rake, brush parked on the right; 15 bricks placed by a script, not a drop test"),
              (r2, f"Pick: floor to basket, body shifted {math.hypot(*sh):.0f} mm\nAbove: claw shut on the yellow brick; magenta = body before the shift. Below: the brick over the well"),
              (r3, f"Tool swap, by itself: above, open claw {R['dock'] and R['dock_err'][0][0]:.0f} mm short of the parked rake\nBelow: finger shut, rake lifted out of its trough with the ankle"),
              (r4_, "Pulled apart: tub, boards, lid, basket with its well, troughs with rake and brush\nand one claw leg")],
             [("tub", COLOURS["tub"]), ("lid", COLOURS["deck"]), ("basket", COLOURS["basket"]), ("tool troughs, rails", COLOURS["trough"]), ("tools", COLOURS["rake"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]),
              ("shin / claw", COLOURS["cshin"]), ("finger", COLOURS["finger"]), ("micro servo", COLOURS["micro"]), ("rubber", COLOURS["shoe"]), ("leg servos", COLOURS["hip"])], cols=2)
    print("sheet written")
