"""Geometry of r4_tail_basket (parts, frames, constants, scene). Importing it builds nothing.
CODE FRAME: +X points to the robot's TAIL, +Y left of somebody looking along +X, z = 0 the underside of the hip servos, floor at z = FLOOR.
So the claw legs, which are the robot's REAR legs, sit where ../stack_leg_claw has its front legs and its functions work unchanged.
Code "front left" (+X, +Y) = the robot's rear right leg; code "front right" = its rear left; the nose is at -X."""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.optimize import fsolve
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../sprawl_stacked_knee", "../r4_front_loader"):
    sys.path.insert(0, os.path.join(HERE, p))
import r4_common as r4
import sprawl_stacked_knee as sk
import stack_leg_claw as sc
from stack_leg_claw import (cc, lc, box, rbox, zc, yc, xc, Rz, Ry_up, Tr, mv, tf, vol, boxed, hits, sweep, extent, M_shin, M_thigh, XK, KZ, FEM, TIB, YH, XE, XO, XI, XH, NX,
                            YW, YG, ZF0, DZ0, DZ1, BZ, B2Z, SPLAY, A0, PSI0, FLOOR, RATED, NYLON, TPU, PX, PZ, XM, SOLE_X, Rd, leg_mats, claw_items, claw_hits, at, I4,
                            FR_M, RL_M, RR_M, WALK, TMP, GROUPS_C, GROUPS_S, CLAW_FIXED, CLAW_MOVING)
HC, RAIL_D = sk.HC, sk.RAIL_D
SLUG, PRE = "r4_tail_basket", "rtb"
sc.PRE = PRE
# ---- chassis changes
YG2 = 24.0                           # tail end only: the hip pocket's end wall and the lid stop here instead of at 29, so the hip bracket can turn past straight back
# ---- basket
BW = 1.6
X0 = 97.6                            # outside of the basket's front wall; the slide block in front of it reaches the tub's tail face
PLAN = [(X0, 21.0), (107.0, 30.5), (118.0, 35.0), (130.0, 40.0), (177.0, 40.0), (186.0, 33.0)]              # half outline, outer
ZB = ZF0                             # underside: level with the belly pan
XS, ZS2 = 138.0, 14.0                # the floor rises from here to ZS2 at the far end, so bricks slide towards the body
RIM0, RIM1 = 53.0, 47.0              # rim height at the body and at the far end
# ---- tool rack on the lid
TD = 15.0                            # hip angle at the rack
DOCK = (TD, 111.5, -95.5)            # hip, thigh, shin with a parked tool in the claw (the pose r4_long_body found)
HOLD, OPEN = 14.0, 42.0              # finger angle on a handle; open for docking
ZSTOP = -TIB - 0.4                   # the handle's stop, just past the sole
SX0, SX1, SY = -7.5, 1.5, 4.5        # shaft section
ZHEAD = -100.0                       # start of the working end
TROUGH = (-97.5, -83.9)
HEADW = 11.0                         # half width of the working ends
RX = -13.0                           # rack's centre line
# ---- mast
MX, MZ, TILT = 66.0, 104.0, 40.0     # post, camera centre height, camera looks down by
SCREWS_G, CAM_G = 45.0, 4.0          # ASSUMED

def both(half):
    return list(half) + [(x, -y) for x, y in reversed(half)]
def inset(half, w):
    from shapely.geometry import Polygon
    return [tuple(p) for p in list(Polygon(both(half)).buffer(-w, join_style=2).exterior.coords)[:-1]]
def prism(pts, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).polyline([tuple(map(float, p)) for p in pts]).close().extrude(z1 - z0)
def xz(pts, y0, y1):
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(-(y1 - y0)).translate((0, y0, 0))
def hull_solid(P):
    P = np.asarray(P, float); h = ConvexHull(P); mid = P.mean(0); faces = []
    for t in h.simplices:
        a, b, d = P[t]
        if np.dot(np.cross(b - a, d - a), a - mid) < 0:
            b, d = d, b
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*q) for q in (a, b, d)], close=True)))
    return cq.Workplane(obj=cq.Solid.makeSolid(cq.Shell.makeShell(faces)))

# ---------------------------------------------------------------- chassis
def notch():
    n = None
    for sy in (1, -1):
        y0, y1 = sorted((sy * YG2, sy * (YG + 1)))
        b = box(XE - 4.3, XE + 1, y0, y1, -5.0, DZ1 + 1)
        n = b if n is None else n.union(b)
    return n
def tub():                           # stock tub + a second slide block at the nose end - the two pocket corners at the tail
    zl = HC / 2 + 1
    n = rbox(-NX, -XE + 1, -15, 15, -3.0, HC + 3.0, 2.0).union(box(-NX - RAIL_D, -NX, -sk.RAIL_F / 2, sk.RAIL_F / 2, -3.0, 0.5))
    n = n.cut(xc(0, zl, 1.7, -NX - 1, -XE - 1)).cut(box(-NX + 2.0, -NX + 4.7, -2.9, 2.9, zl - 2.9, HC + 4))
    return sk.tub().union(n).cut(notch())
def deck():
    d = sk.deck().cut(notch()).cut(box(-XE - 1, -XE + 1.0, -40, 40, DZ0 - 1, DZ1 + 1))
    for y in (27.0, -27.0):          # rack screws
        d = d.cut(zc(RX, y, 1.7, DZ0 - 1, DZ1 + 1))
    return d.cut(zc(MX - 7.0, 0, 1.7, DZ0 - 1, DZ1 + 1))
def mast():                          # one print: foot on the tail deck screw (longer M3) and one more, post, camera plate
    m = rbox(52.0, 82.0, -7.0, 7.0, DZ1 + 0.1, DZ1 + 3.1, 2.0).union(rbox(MX - 4, MX + 4, -5, 5, DZ1 + 1, MZ - 9.7, 1.5))
    m = m.union(xz([(54, DZ1 + 3), (MX, DZ1 + 3), (MX, DZ1 + 22)], -1.6, 1.6))
    m = m.union(xz([(MX - 4, MZ - 16), (MX - 1, MZ - 10), (MX + 7, MZ + 1.0), (MX + 4, MZ + 4.0), (MX - 4, MZ - 6)], -3, 3))
    pl = box(-2.6, 0, -12.5, 12.5, -12.0, 12.0).edges("|X").fillet(2.0)
    m = m.union(pl.rotate((0, 0, 0), (0, 1, 0), TILT).translate((MX + 9, 0, MZ)))
    for x in (sk.TOPSCREWS[0][0], MX - 7.0):
        m = m.cut(zc(x, 0, 1.7, DZ1 - 1, DZ1 + 4))
    return m
def camera():                        # PLACEHOLDER: 25 x 24 mm camera board with a lens
    k = box(0.1, 1.6, -12, 12, -11.5, 11.5).union(box(1.6, 6.0, -5, 5, -5, 5)).union(xc(0, 0, 3.8, 6.0, 9.0))
    return k.rotate((0, 0, 0), (0, 1, 0), TILT).translate((MX + 9, 0, MZ))

# ---------------------------------------------------------------- basket
def rim_z(x):
    return float(np.interp(x, [X0, PLAN[-1][0]], [RIM0, RIM1]))
def floor_z(x, up=0.0):              # underside of the floor; up = 1 gives its inside
    return (ZB if x <= XS else ZB + (ZS2 - ZB) * (x - XS) / (PLAN[-1][0] - XS)) + up * BW
def under(up):                       # everything below the floor's underside / inside surface
    x1 = PLAN[-1][0] + 5
    s = (ZS2 - ZB) / (PLAN[-1][0] - XS)
    k = BW * up * math.hypot(1, s) if up else 0.0
    xk = XS - (k - BW * up) / s if up else XS
    return xz([(80, -60), (x1, -60), (x1, ZB + s * (x1 - XS) + k), (xk, ZB + BW * up), (80, ZB + BW * up)], -60, 60)
def above(d=0.0):
    x0, x1 = 80.0, 200.0
    s = (RIM1 - RIM0) / (PLAN[-1][0] - X0)
    return xz([(x0, RIM0 + s * (x0 - X0) - d), (x1, RIM0 + s * (x1 - X0) - d), (x1, 150), (x0, 150)], -60, 60)
def cavity():
    return prism(inset(PLAN, BW), -30, 80).cut(under(1)).cut(above())
def side_y(x):
    return float(np.interp(x, [p[0] for p in PLAN], [p[1] for p in PLAN]))
def basket():
    b = prism(both(PLAN), -30, 80).edges("|Z").fillet(4.0).cut(under(0))
    b = b.union(prism(inset(PLAN, -1.4), 20, 80).edges("|Z").fillet(4.5).cut(cq.Workplane(obj=box(80, 200, -60, 60, -60, 160).cut(above(3.0)).val())))
    b = b.cut(above()).cut(cavity())
    b = b.union(rbox(NX + 0.3, X0 + 1.0, -12.5, 12.5, 0.7, HC + 6.0, 1.0))                     # slide block: drops onto the tail rail from above
    b = b.cut(cc.slot_x(NX, 0, 0, HC + 3.4)).cut(xc(0, HC / 2 + 1, 1.7, NX, X0 + 3))          # M3 lock through the basket's wall (optional)
    for x in np.arange(135.5, 175.0, 8.8):
        for sy in (1.0, -1.0):
            b = b.cut(rbox(x - 2.4, x + 2.4, sy * 40 - 3, sy * 40 + 3, floor_z(x) + 6.0, rim_z(x) - 8.0, 2.2, "|Y"))
    for y in np.arange(-25.8, 26.0, 8.6):
        b = b.cut(rbox(PLAN[-1][0] - 3, PLAN[-1][0] + 3, y - 2.4, y + 2.4, ZS2 + 5.0, RIM1 - 8.0, 2.2, "|X"))
    return b

# ---------------------------------------------------------------- tools and rack (tools in the shin frame of the claw that holds them)
def handle():                        # as r4_long_body: two cheeks round the thumb, a stop at its tip; the finger's pinch holds it
    q = sc.rot2(np.array([[XM, -55.0], [XM, -76.5]]), -HOLD, (PX, PZ))
    h = sc.ext(np.array([(XM - 0.06, -55.0), (XM - 0.06, ZSTOP), (q[1][0] + 0.06, ZSTOP), (q[1][0] + 0.06, q[1][1]), (q[0][0] + 0.06, q[0][1])]), -12.0, 12.0).cut(box(-30, 5, -7.0, 7.0, -76.0, -59.0))   # window: keeps the weight over the trough
    h = h.union(box(-14.0, 7.0, -17.1, 17.1, ZSTOP - 3.0, ZSTOP))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 14.6, sy * 17.1))
        ck = box(-14.0, 5.0, y0, y1, ZSTOP - 0.1, -64.0)
        h = h.union(ck.cut(cq.Workplane("YZ").polyline([(sy * 14.5, -63.9), (sy * 16.7, -63.9), (sy * 14.5, -70.0)]).close().extrude(40).translate((-22, 0, 0))))
    return h.union(box(SX0, SX1, -SY, SY, ZHEAD, ZSTOP - 2.0))
def rake():                          # PLACEHOLDER working end
    p = handle().union(box(-17.0, 11.0, -HEADW, HEADW, ZHEAD - 9.0, ZHEAD))
    for y in (-6.0, 0.0, 6.0):
        p = p.cut(box(-20, SX0 - 2.0, y - 1.5, y + 1.5, ZHEAD - 10, ZHEAD + 1)).cut(box(SX1 + 2.0, 14, y - 1.5, y + 1.5, ZHEAD - 10, ZHEAD + 1))
    return p
def brush():
    return handle().union(box(-13.0, 7.0, -HEADW, HEADW, ZHEAD - 8.0, ZHEAD))
def bristles():                      # PLACEHOLDER
    return hull_solid([(x * k - 3, y * k, z) for z, k in ((ZHEAD - 8.0, 1.0), (ZHEAD - 13.0, 1.0)) for x in (-8, 8) for y in (-HEADW + 1, HEADW - 1)])
M_DOCK = Tr(XH, YH, 0) @ Rz(TD) @ M_shin(DOCK[1], DOCK[2])
def rack():                          # code frame, one print: base strip across the lid, two inclined troughs, two M3
    z0, z1 = TROUGH
    r = rbox(RX - 7, RX + 7, -31.5, 31.5, DZ1 + 0.1, DZ1 + 3.1, 2.0)
    t = box(-3.0, SX1 + 3.0, -SY - 2.6, SY + 2.6, z0, z1)
    slot = cq.Workplane("XY").workplane(offset=z0 - 1).polyline([(SX1 + 0.3, -SY - 0.3), (SX1 + 0.3, SY + 0.3), (-1.0, SY + 0.3), (-3.1, SY + 2.0), (-3.1, -SY - 2.0), (-1.0, -SY - 0.3)]).close().extrude(z1 - z0 + 2)
    P = mv(M_DOCK, np.array([(x, y, z) for x in (SX1 + 1.0, SX1 + 2.9) for y in (-SY - 2.5, SY + 2.5) for z in (z0 + 2, z1 - 4)]))
    mid = P.mean(0)
    foot = [(RX + dx, mid[1] + dy, z) for dx in (-4, 6) for dy in (-7, 7) for z in (DZ1 + 0.2, DZ1 + 3.0)]
    one = hull_solid(list(map(tuple, P)) + foot).union(tf(t, M_DOCK)).cut(tf(slot, M_DOCK))
    r = r.union(one).union(one.mirror("XZ"))
    for y in (27.0, -27.0):
        r = r.cut(zc(RX, y, 1.7, DZ1 - 1, DZ1 + 60)).cut(zc(RX, y, 3.2, DZ1 + 3.1, DZ1 + 60))
    return r

# ---------------------------------------------------------------- build
BODY = ("tub", "rail_tail", "rail_front", "deck", "board", "board2", "pillars", "basket", "rack", "mast", "camera")
sc.BODY = sk.BODY = BODY
OBJ = ("brick", "small brick", "cap", "wrapper")
for n_, (w_, h_) in {"brick": (15.8, 11.4), "small brick": (15.8, 11.4), "cap": (30.0, 12.0), "wrapper": (35.0, 20.0)}.items():
    sc.OBJ2D[n_], sc.OBJ_H[n_] = (sc.rounded(w_, h_, 6.0) if n_ == "wrapper" else sc.rect(-w_ / 2, w_ / 2, 0, h_)), h_
SOL = {"cap": "bcap"}                # test object -> solid name ("cap" is the claw's servo cover)
hexs = lambda c: "#%02x%02x%02x" % tuple(int(255 * v) for v in c)
OBCOL = dict(red=hexs(r4.RED), yellow=hexs(r4.YELLOW), blue=hexs(r4.BLUE))
COLOURS = dict(sc.COLOURS, basket="#7fb2e5", rack="#e3b63c", rail_tail=sc.COLOURS["rail_nose"], rail_front=sc.COLOURS["rail_nose"], rake="#f0562e", brush="#f0562e", bristles="#2b2b2b",
               mast="#cfcac0", camera="#1d6a3f", brick=OBCOL["red"], bcap=OBCOL["blue"], wrapper=OBCOL["yellow"])
COLOURS["small brick"] = OBCOL["red"]
for k_, v_ in OBCOL.items():
    COLOURS["b_" + k_], COLOURS["s_" + k_] = v_, v_
    lc.ROUGH.update({"b_" + k_: 0.18, "s_" + k_: 0.18})
MOVED = ("rake", "brush", "bristles")
PRINTED = (("tub", 1), ("deck", 1), ("basket", 1), ("rack", 1), ("mast", 1), ("coxa", 4), ("link", 4), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2), ("rake", 1), ("brush", 1))

def reg(files, info, pts, name, sol, tol=0.04):
    vs, ts = sol.val().tessellate(tol, 0.2)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    files[name] = os.path.join(TMP, f"{PRE}_{name.replace(' ', '_')}.ply")
    lc.write_flat(files[name], V, F)
    cen = sol.val().Center()
    info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z]))
    pts[name] = V[ConvexHull(V).vertices]

def build():
    turn = lambda s: s.rotate((0, 0, 0), (0, 0, 1), 90)                                        # long side across the pinch plane
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()),
             cshin=sc.cshin(), cap=sc.cap(), shoe=sc.shoe(), micro=sc.micro(), finger=sc.finger(), fpad=sc.fpad(),
             tub=tub(), rail_tail=sk.rail_nose(), rail_front=sk.rail_nose().mirror("YZ"), deck=deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(),
             basket=basket(), rack=rack(), mast=mast(), camera=camera(), rake=rake(), brush=brush(), bristles=bristles())
    s["brick"], s["small brick"], s["bcap"], s["wrapper"] = turn(r4.brick()), r4.small_brick(), r4.cap(), turn(r4.wrapper())
    for k in OBCOL:
        s["b_" + k], s["s_" + k] = r4.brick(), r4.small_brick()
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        reg(files, info, pts, name, sol)
    return s, files, info, pts

# ---------------------------------------------------------------- stance: body moved, feet stay
def foot_goal(front):
    p = sc.sole_pt(A0, PSI0) if front else mv(M_shin(A0, PSI0), np.array([[0, 0, -TIB]]))[0]
    a = math.radians(SPLAY)
    return np.array([p[0] * math.cos(a), p[0] * math.sin(a), p[2]])
LEG = dict(FL=(True, 1, 1), FR=(True, 1, -1), RL=(False, -1, 1), RR=(False, -1, -1))           # code names; FL / FR are the claws at the tail
def leg_ik(name, shift):
    front, sx, sy = LEG[name]
    g = foot_goal(front) - np.array([sx * shift[0], sy * shift[1], 0])
    r, th = math.hypot(g[0], g[1]), math.degrees(math.atan2(g[1], g[0]))
    f = lambda q: (lambda p: (p[0] - r, p[2] - g[2]))(mv(M_shin(q[0], q[1]), np.array([[SOLE_X if front else 0.0, 0, -TIB]]))[0])
    q = fsolve(f, (A0, PSI0))
    assert max(abs(v) for v in f(q)) < 1e-6
    return (float(th), float(q[0]), float(q[1]))
def stance(shift):
    return {n: leg_ik(n, shift) + ((0.0,) if LEG[n][0] else ()) for n in LEG}
def scene(st=None, held=None, tool_l="parked", tool_r="parked", **legs):
    """All parts with matrices in the body frame. legs: FL=pose ... replaces that leg's pose. held: (solid, shin matrix) in the FL claw."""
    st = dict(st or stance((0, 0)), **legs)
    items = [(n, I4) for n in BODY]
    items += claw_items(I4, st["FL"], False, held) + claw_items(FR_M, st["FR"], False) + sc.stock_items(RL_M, st["RL"]) + sc.stock_items(RR_M, st["RR"])
    if tool_l:
        items.append(("rake", M_DOCK if tool_l == "parked" else leg_mats(*st["FL"])["shin"]))
    if tool_r:
        items += [("brush", FR_M @ M_DOCK), ("bristles", FR_M @ M_DOCK)]
    return items
def grams(n, info):
    if n in ("hip", "knee", "foot"): return r4.SERVO_G
    if n == "micro": return r4.MICRO_G
    if n in ("board", "board2"): return r4.BOARDS_G / 2
    if n == "pillars": return 6.0
    if n == "camera": return CAM_G
    if n == "bristles": return 1.0
    if n.startswith("horn"): return 0.0
    for o in OBJ:
        if n == SOL.get(o, o): return r4.MASS[o]
    return info[n][0] / 1000 * (TPU if n in ("shoe", "fpad", "boot") else NYLON)
def centre(info, items, load=0.0, at_=None):
    it = [(grams(n, info), mv(M, info[n][3][None])[0]) for n, M in items] + [(SCREWS_G, (0, 0, 12.0))]
    return r4.com(it + ([(load, at_)] if load else []))
def feet(shift, without=()):         # feet in the moved body's frame
    out = []
    for n, (front, sx, sy) in LEG.items():
        if n not in without:
            f = foot_goal(front)
            out.append(np.array([sx * (XH + f[0]), sy * (YH + f[1])]) - np.array(shift))
    return out
