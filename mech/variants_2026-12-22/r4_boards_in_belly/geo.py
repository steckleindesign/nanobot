"""Geometry of r4_boards_in_belly (parts, frames, constants). Imported by the main script and the free-space adapter; importing builds nothing.
Frames: stack_leg_claw's. Chassis X forward, Y left, z = 0 the underside of the hip servos, floor at z = FLOOR."""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../stack_leg_claw", "../r4_claw_basket"):
    sys.path.insert(0, os.path.join(HERE, p))
import r4_claw_basket as b           # the reference design: handle, stance solver, drop search, object solids
import r4_common as r4
d, sk, cc, lc = b.d, b.sk, b.cc, b.lc
from stack_leg_claw import box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, boxed, hits, KZ, XK, FEM, TIB, XH, YH, NX, XE, XO, XI, YG, DZ0, DZ1, RAIL_D, RAIL_F, SPLAY, NYLON, TPU, FR_M, RL_M, RR_M
HC, c, YIN = cc.HC, cc.c, sk.YIN

# ---- stance: thighs 20 deg down instead of 10. Same leg parts; lifts the body 9.4 mm, which the deeper pan uses up
A0 = -20.0
PSI0 = 90.0 + A0
FLOOR = KZ + FEM * math.sin(math.radians(A0)) - TIB
WALK = (SPLAY, A0, PSI0, 0.0)
# ---- what stands under the basket, from below (mm)
PANF, UNDER, PCB, GAP, OVER, AIR, WT = 2.0, 3.0, 1.6, 12.0, 6.0, 0.4, 1.6
#   pan floor; pin tails and 2.5 mm bottom parts; board; between the boards (10 mm capacitors + 2); parts on the upper board (ASSUMED); air; basket floor
ZP = -17.5                           # underside of the pan (stock -8.5)
BZ = ZP + PANF + UNDER
B2Z = BZ + PCB + GAP
ZBU = B2Z + PCB + OVER + AIR         # underside of the basket
ZIN = ZBU + WT                       # inside floor of the basket
RIM = sk.KZ + sk.W / 2               # level with the knee servos' tops
DEPTH = RIM - ZIN
ZSP = -8.6                           # split between the pan (boards screwed to it) and the tub
PY = 33.0                            # half width of the pan
TW = 2.5                             # tub wall round the basket
LX = XI - 0.4                        # half length of the basket below the hip clamps
SH = DZ1 + 0.1                       # underside of the basket's shoulder, which rests on the hip clamps
POSTS = sk.POSTS
# ---- tool dock on the nose rail: two tapered sockets open DOWNWARDS, one per front claw. The tool's taper is pushed up into it (magnet holds it)
TH_D = -4.0                          # hip angle that puts the claw over its tool's grip
GSIG, GAL = 10.0, 3.5                # shin lean and thigh angle with the tool seated (ankle 83.5 deg: the claw's ankle stops near 85)
GRIP_U = None                        # set below from the grasp: grip centre from the hip axis
SR, ST = 42.0, -27.0                 # taper axis from the hip axis: radial, tangential (towards the nose)
CONE, TAN, SLK = 11.0, math.tan(math.radians(10)), 0.15   # taper height, half angle 10 deg, seated clearance per side
CT = 7.5                             # half width of the taper at the socket's mouth
GW, GT0, GT1, GHT = 12.0, -19.0, 11.0, 15.0   # grip block: across the pinch, along the jaws (from .. to), height
HZT = 2.0                            # thumb tip this far above the grip's underside
ARM0_, ARM1_ = 6.0, 14.0             # the tool's arm, above the grip's underside

for m in (sk, d, b):                 # the imported functions read these from their own globals
    m.A0, m.PSI0, m.FLOOR, m.WALK, m.RIM, m.ZF0 = A0, PSI0, FLOOR, WALK, RIM, ZP
b.PRE = "bib"
BODY = ("tub", "pan", "deck", "rail_nose", "board", "board2", "parts", "parts2", "pillars", "basket", "handle", "pivots", "bar", "wand", "magtip", "brush", "bristle")
sk.BODY = d.BODY = BODY

# ---------------------------------------------------------------- basket and tub
def lift(w, z0, z1):
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - w.Center().z))
def low(t, z0, z1):                  # outline below the hip clamps, moved OUT by t
    w = b.outline().intersect(box(-LX, LX, -60, 60, -1, 2)).faces(">Z").val().outerWire()
    if t:
        w = w.offset2D(t)[0]
    return lift(w, z0, z1)
up = lambda t, z0, z1: b.plan(-t, z0, z1)
_P = {}
def poly(kind, t):                   # outline points, moved IN by t
    if (kind, t) not in _P:
        w = (low if kind == "low" else up)(-t, 0, 1).faces("<Z").val().outerWire()
        _P[kind, t] = np.array([[p.x, p.y] for p in (w.positionAt(u) for u in np.linspace(0, 1, 300, endpoint=False))])
    return _P[kind, t]
def cavity(top=RIM):
    return low(-WT, ZIN, SH + WT + 0.1).union(up(-WT, SH + WT, top))
SLOTS = (-27.0, -20.3, -13.6, -6.9, 6.9, 13.6, 20.3, 27.0)
def basket():
    k = low(0, ZBU, SH + 0.1).union(up(0, SH, RIM)).cut(cavity(RIM + 1))
    for x in SLOTS:
        for z0, z1 in ((14.0, 29.0), (SH + 5.0, RIM - 9.0)):
            k = k.cut(rbox(x - 2.2, x + 2.2, -60, 60, z0, z1, 2.0, "|Y"))
    for y in (-5.0, 0.0, 5.0):
        k = k.cut(rbox(-60, 60, y - 1.6, y + 1.6, SH + 5.0, RIM - 9.0, 1.5, "|X"))
    return k.cut(yc(0, b.PIVZ, 1.7, -60, 60))
def tub():
    zs0 = ZBU - 2.6
    t = rbox(-XO, XO, -PY, PY, ZSP, ZBU - 0.3, 5.0)
    t = t.union(low(0.3 + TW, zs0, HC))                                                       # wall round the basket
    t = t.cut(box(-XI, XI, -PY + 2.5, PY - 2.5, ZSP - 1, zs0)).cut(low(0.3, zs0 - 1, HC + 1)) # board bay, basket well
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * XI, sx * XO))
        t = t.union(box(x0, x1, -YG, YG, ZSP, HC))                                            # bay-side wall of the hip pockets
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
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 46.0, sy * 53.5))
        t = t.union(box(-4.5, 4.5, y0, y1, 18.0, HC))                                         # deck screw boss
        y0, y1 = sorted((sy * (PY - 1.0), sy * 40.5))
        t = t.union(box(-4.5, 4.5, y0, y1, ZSP, zs0 + 0.5))                                   # pan screw boss
        t = t.cut(zc(0, sy * 37.0, 1.7, ZSP - 1, 5.0))
        y0, y1 = sorted((sy * 34.1, sy * 42.0))
        t = t.cut(box(-2.9, 2.9, y0, y1, -3.0, -0.3))
        y0, y1 = sorted((sy * 46.9, sy * 55.0))
        t = t.cut(zc(0, sy * 50.0, 1.7, 17.0, HC + 1)).cut(box(-2.9, 2.9, y0, y1, 23.0, 25.7))
        for x in (-21.0, 21.0):                                                               # windows: see the bricks, lighter
            y0, y1 = sorted((sy * 40.0, sy * 50.0))
            t = t.cut(rbox(x - 12.0, x + 12.0, y0, y1, 13.0, 29.0, 3.0, "|Y"))
        for x in (-25.0, 25.0):                                                               # PLACEHOLDER: plugs leave the main board sideways
            y0, y1 = sorted((sy * (PY - 4), sy * (PY + 1)))
            t = t.cut(rbox(x - 17.0, x + 17.0, y0, y1, ZSP - 5, zs0 - 3.0, 2.0, "|Y"))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0)).union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        t = t.cut(box(x0, x1, -4.4, 4.4, 0.3, ZBU - 1.0))                                     # hip leads into the bay, under the basket
        for sy in (1.0, -1.0):
            for z in (8.0, 24.0):
                for a, e in ((XI, XO), (XE - 4.0, XE)):
                    x0, x1 = sorted((sx * a - sx, sx * e + sx))
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, x0, x1))
        x = sx * (XE - 7.5)
        x0, x1 = sorted((x + sx * 2.9, x - sx * 5.0))
        t = t.cut(zc(x, 0, 1.7, 14.0, HC + 1)).cut(box(x0, x1, -2.9, 2.9, 23.0, 25.7))
        t = t.cut(zc(sx * (XO + 5.0), 0, 1.7, -4, 1))                                         # pan end screws, nuts on the pocket floor
    zl = HC / 2 + 1
    return t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
def pan():                           # carries both boards; drops off downwards, four M3
    p = rbox(-XO, XO, -PY, PY, ZP, ZSP - 0.1, 5.0).edges("<Z").fillet(1.8).cut(box(-XI, XI, -PY + 2.5, PY - 2.5, ZP + PANF, ZSP + 1))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 2.0), sx * (XO + 9.0)))
        p = p.union(box(x0, x1, -5, 5, ZSP - 3.1, ZSP - 0.1)).union(zc(sx * (XO + 5.0), 0, 4.0, ZSP - 0.2, -3.05))
        p = p.cut(zc(sx * (XO + 5.0), 0, 1.7, ZP, 0))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (PY - 1.0), sy * 40.5))
        p = p.union(box(-4.5, 4.5, y0, y1, ZSP - 3.1, ZSP - 0.1)).cut(zc(0, sy * 37.0, 1.7, ZP, 0))
        for x in (-25.0, 25.0):
            y0, y1 = sorted((sy * (PY - 4), sy * (PY + 1)))
            p = p.cut(box(x - 17.0, x + 17.0, y0, y1, BZ + 1.0, ZSP + 1))
    for x, y in POSTS:
        p = p.union(zc(x, y, 3.5, ZP + PANF - 0.1, BZ)).cut(zc(x, y, 1.7, ZP - 1, BZ + 1)).cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.2).translate((x, y, ZP - 0.01)))
    return p
def deck():                          # one ring: clamps the hip servos, stiffens the tub's edge, the basket hangs on it
    k = low(0.3 + TW, DZ0, DZ1).union(rbox(-XE, XE - 1, -YG, YG, DZ0, DZ1, 4.0)).union(rbox(-4.5, 4.5, -53.5, 53.5, DZ0, DZ1, 2.0)).cut(low(0.3, DZ0 - 1, DZ1 + 1))
    for x, y in ((XE - 7.5, 0), (-(XE - 7.5), 0), (0, 50.0), (0, -50.0)):
        k = k.cut(zc(x, y, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((x, y, DZ1 + 0.01)))
    return k
def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(GAP).translate((x, y, BZ + PCB))
        p = k if p is None else p.union(k)
    return p
def parts():                         # PLACEHOLDER parts on the main board: five 8 x 10 mm capacitors, coils, chip, board-to-board connector
    z, p = BZ + PCB, None
    for q in [zc(x, 14, 4.0, z, z + 10.2) for x in (-34, -24, -14, 12, 24)] + [box(x, x + 13, -16, -3, z, z + 5) for x in (-36, -20)] + [box(4, 18, -12, 2, z, z + 1.6), box(26, 32, -14, 12, z, B2Z)]:
        p = q if p is None else p.union(q)
    return p
def parts2():
    z = B2Z + PCB
    return box(-30, -14, -8, 8, z, z + 2).union(box(4, 9, -14, 12, z, z + OVER)).union(box(20, 30, -18, -8, z, z + 5.5)).union(box(-42, -34, 6, 20, z, z + 4.5))

# ---------------------------------------------------------------- tool dock and tools
# Tool frame: x radial (across the pinch), y tangential, z up; origin = hip axis' plane line at the grip's underside, i.e. grip centre at (GRIP_U, 0)
d.OBJ2D["grip"], d.OBJ_H["grip"] = d.rect(-GW / 2, GW / 2, 0, GHT), GHT
GR = d.grasp("grip", GSIG, HZT, 120.0)
ZG = FEM * math.sin(math.radians(GAL)) + KZ - GR["AZ"]             # grip's underside when seated
GRIP_U = XK + FEM * math.cos(math.radians(GAL)) - GR["AX"]
ZS = ZG + ARM1_                      # socket mouth
def frust(h0, h1, z0, z1):           # square frustum, half widths h0 at z0, h1 at z1
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft()
def M_TOOL(sy=1):                    # seated, tool frame -> chassis
    return Tr(XH, sy * YH, 0) @ Rz(sy * TH_D) @ Tr(0, 0, ZG)
def side(sol, sy):
    return sol if sy > 0 else sol.mirror("XZ")
def socket_cut():                    # tool frame
    z0 = ARM1_
    return frust(CT + SLK + TAN, CT + SLK - (CONE + 0.5) * TAN, z0 - 1.0, z0 + CONE + 0.5).translate((SR, ST, 0))
def bar():
    zl = HC / 2 + 1
    k = rbox(NX + 0.2, NX + 8.5, -12, 12, 0.8, 30.0, 2.0)
    q = mv(M_TOOL(), np.array([[SR, ST, 0]]))[0]
    x1, y1 = q[0] + 11.0, q[1] + 11.0
    top = ZS + CONE + 3.0
    k = k.union(rbox(NX + 0.2, x1, -y1, y1, ZS + 0.3, top, 4.0)).cut(box(NX - 1, NX + RAIL_D + 0.4, -8, 8, ZS - 1, 0.8))
    for x in (NX + 9.0,):                                                                      # two ribs up to the slider
        for y in (-9.0, 6.0):
            k = k.union(cq.Workplane("XZ").polyline([(NX + 7, top - 0.5), (x1 - 4, top - 0.5), (NX + 7, 24.0)]).close().extrude(-3.0).translate((0, y, 0)))
    for sy in (1, -1):
        k = k.cut(tf(side(socket_cut(), sy), M_TOOL(sy)))
        k = k.cut(tf(side(zc(SR, ST, 3.1, ARM1_ + CONE, ARM1_ + CONE + 2.4), sy), M_TOOL(sy)))   # magnet pocket, 6 x 2 disc
    return k.cut(cc.slot_x(NX, 0, 0, 31)).cut(xc(0, zl, 1.7, NX, NX + 13)).cut(xc(0, zl, 3.2, NX + 6.0, NX + 13))
def tool_body(sy=1):
    g = box(GRIP_U - GW / 2, GRIP_U + GW / 2, GT0, GT1, 0, GHT).edges("|Z").fillet(1.0)
    P = np.array([(SR - 8, ST - 8), (SR + 8, ST - 8), (SR - 8, ST + 8), (SR + 8, ST + 8), (GRIP_U + 6, GT0 - 6), (GRIP_U + 6, GT0 + 3), (GRIP_U - 6, GT0 + 3)])
    from scipy.spatial import ConvexHull
    h = [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]
    a = cq.Workplane("XY").polyline(h).close().extrude(ARM1_ - ARM0_).edges("|Z").fillet(1.5).translate((0, 0, ARM0_))
    return side(g.union(a).union(frust(CT, CT - CONE * TAN, ARM1_, ARM1_ + CONE).translate((SR, ST, 0))), sy)
def magtip():                        # three disc magnets under the arm: picks up screws, staples, pins
    p = None
    for t_ in (0.0, 0.5, 1.0):
        x, y = SR + t_ * (GRIP_U - 14 - SR), ST + t_ * 3.0
        q = zc(x, y, 5.5, 1.0, ARM0_)
        p = q if p is None else p.union(q)
    return p
def bristle():                       # dust brush under the other tool's arm
    a, e = np.array([SR - 5, ST]), np.array([GRIP_U + 3, ST + 4.0])
    u = (e - a) / np.linalg.norm(e - a)
    n = np.array([-u[1], u[0]]) * 3.5
    return side(cq.Workplane("XY").polyline([tuple(v) for v in (a - n, e - n, e + n, a + n)]).close().extrude(ARM0_ - 0.3).translate((0, 0, 0.3)), -1)

def body_items(out=()):              # (name, matrix) of everything fixed to the body, in the chassis frame
    I = np.eye(4)
    m = {n: I for n in BODY}
    m["wand"] = m["magtip"] = M_TOOL(1)
    m["brush"] = m["bristle"] = M_TOOL(-1)
    return [(n, m[n]) for n in BODY if n not in out]

# ---------------------------------------------------------------- building
def build():
    d.use(d.GROUPS_C)
    s, files, info, pts = d.build()
    new = dict(tub=tub(), pan=pan(), deck=deck(), board=sk.board(BZ), board2=sk.board(B2Z), parts=parts(), parts2=parts2(), pillars=pillars(), basket=basket(), handle=b.handle(),
               pivots=b.pivots(), bar=bar(), wand=tool_body(), magtip=magtip(), brush=tool_body(-1), bristle=bristle(), **b.obj_solids(), b_red=r4.brick(), b_yellow=r4.brick(), b_blue=r4.brick())
    s.update(new)
    for n, sol in new.items():
        b.reg(files, info, pts, n, sol)
    for n, M in body_items():         # the searches read the body's extents from here: seated places
        V = mv(M, np.array(np.meshgrid(*zip(info[n][1], info[n][2]))).reshape(3, -1).T) if "tip" in n or n in ("wand", "brush", "bristle") else None
        if V is not None:
            info[n] = (info[n][0], V.min(0), V.max(0), info[n][3])
    return s, files, info, pts
