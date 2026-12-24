"""Geometry of r4_forward_reach: hips at the nose corners turned forward, front claw shins EXT and front thighs DFEM mm longer, camera between them.
Imported by r4_forward_reach.py and by the free-space adapter; importing it builds nothing.
Rear half, side pods with the boards on edge, basket, docks and tools come from ../r4_boards_on_edge/geo.py; the claw from ../stack_leg_claw.
Frames as there: X forward, Y left, z = 0 the underside of the hip servos. CLAW frame = stack_leg_claw's shin frame, now hung EXT below the ankle."""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.optimize import fsolve
HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("..", "../r4_boards_on_edge", "../r4_claw_basket", "../stack_leg_claw"):
    sys.path.insert(0, os.path.join(HERE, p))
import stack_leg_claw as d
from stack_leg_claw import sk, cc, lc, box, rbox, zc, yc, xc, Tr, Rz, Ry_up, mv, tf, boxed, hits, KZ, XK, FEM, TIB, FR_M, RL_M, RR_M, NYLON, TPU
EXT, DFEM = 25.0, 14.0                # front shin longer by EXT (stock ankle -> floor 80); front thigh longer by DFEM (stock 56): a pick needs a
FEF = FEM + DFEM                     # nearly plumb shin (22 deg lean at most), so on the floor the SHIN adds little reach, the thigh adds all of its length
_M0 = d.M_shin
M_ankle = _M0                        # stock shin frame, ankle at the origin
d.M_shin = lambda al, ps: d.M_thigh(al) @ Tr(FEF, 0, 0) @ Ry_up(90.0 - ps) @ Tr(0, 0, -EXT)                   # claw frame -> leg frame; patched BEFORE the dock is laid out from it
import r4_common as r4
import r4_claw_basket as b
import geo as g0                     # r4_boards_on_edge
c, HC, W, L, OFF, HY = cc.c, cc.HC, cc.W, cc.L, cc.OFF, cc.HY
PODX, YWI, YWO, HWO, COVT, PT, RT, ZF0, DZ0, DZ1, RIM, ZB, WT, BZ0, HXC, HYC, ZC0, ZC1, SCX = (getattr(g0, k) for k in "PODX YWI YWO HWO COVT PT RT ZF0 DZ0 DZ1 RIM ZB WT BZ0 HXC HYC ZC0 ZC1 SCX".split())
XHR, YH, YG, YIN = g0.XH, sk.YH, sk.YG, sk.YIN                             # rear hips as r4_boards_on_edge (86), sideways 42
XO, XI, XE = g0.XO, g0.XI, g0.XE
# ---- front hips: servo lies ALONG the body behind its shaft, so the leg swings evenly to both sides of straight ahead ----
PW = 3.0
XHF = PODX + 0.1 + PW + c + (L - OFF)                                      # pocket right in front of the side pods
XPF = XHF - 13.0                                                           # the pocket ends here, the bracket arms turn outside (as stock)
YPI, YPO = YH - W / 2 - c, YH + W / 2 + c                                  # pocket faces
NXF, NHW = 77.0, 15.0                                                      # nose: front face, half width (the hip brackets sweep to y = 17)
# ---- camera, PLACEHOLDER: Raspberry Pi AI Camera size class 25 x 24 x 12 mm; field 66.3 x 52.3 deg (catalogue) ----
HFOV, VFOV = 66.3, 52.3
CAMZ, CAMX = 6.0, NXF + 13.0                                               # lens centre: height (chassis z), front glass. Axis level, straight ahead
PADZ = ZF0 - 2.5                                                           # rubber pads the robot SITS on
CHX = 93.0                                                                 # a chin under the camera carries the foremost pads: the two arms put the weight far forward
PADS = ((89.0, 5.5), (89.0, -5.5), (73.6, 20.0), (73.6, -20.0), (71.5, 50.5), (71.5, -50.5), (-44.0, 44.0), (-44.0, -44.0))
# ---- stance ----
FLOOR = d.FLOOR                                                            # drawn standing height, as stock
SPF, SIGF = 35.0, 16.0                                                     # front legs: turned out from straight ahead; shin's lean (beyond 17 the finger's tip touches the floor)
WORK = -24.0                                                               # floor height when it lowers its body to work: the level camera then sees the claws' floor
SPR, AR, PR = d.SPLAY, d.A0, d.PSI0                                        # rear legs: stock
CX, CZ = d.XSH - d.RS, -TIB + d.RS                                         # centre of the sole's outer corner arc, claw frame: the leaning shin stands on it
def contact(al, ps):                 # radius from the hip axis and height of the sole's lowest point, 0..90 deg lean
    p = mv(d.M_shin(al, ps), np.array([[CX, 0, CZ]]))[0]
    return p[0], p[2] - d.RS
def front_at(sig, zf):               # thigh and ankle angles for a lean and a floor height
    f = lambda a: contact(a[0], a[0] + 90 - sig)[1] - zf
    a = float(fsolve(f, 5.0)[0])
    return a, a + 90 - sig
AF, PF = front_at(SIGF, FLOOR)
WALKF = (SPF, AF, PF, 0.0)
WALKR = (SPR, AR, PR)
def front_ik(r, z, guess=None):
    q, _, ok, msg = fsolve(lambda q: np.subtract(contact(*q), (r, z)), guess or (AF, PF), full_output=True)
    return (float(q[0]), float(q[1])) if ok == 1 and np.abs(np.subtract(contact(*q), (r, z))).max() < 1e-4 else None

H_F = Tr(XHF, YH, 0)
def leg_mats(theta, al, ps, phi=0.0):                                      # front left leg
    Mc = H_F @ Rz(theta)
    m = dict(fixed=H_F, coxa=Mc, thigh=Mc @ d.M_thigh(al), shin=Mc @ d.M_shin(al, ps))      # hip servo's body points backwards
    m["finger"] = m["shin"] @ d.Rd(phi)
    return m
d.leg_mats = leg_mats

# ---------------------------------------------------------------- docks: r4_boards_on_edge's arc slot, new radius
AD, SIGD = 92.0, -62.0               # RC near 75: the mast stands clear of the basket handle's pivot
PSID = AD + 90 - (SIGD + 360)
THD, PHG = 8.0, g0.PHG
M_D = d.M_shin(AD, PSID)
_t = mv(M_D, np.array([[-8.0, 0, -66.0]]))[0]
RC, ZC_ = -_t[0], _t[2]
M_DOCK = H_F @ Rz(THD) @ M_D
_nx = XHF - RC * math.cos(math.radians(THD))
g0.AD, g0.PSID, g0.THD, g0.M_D, g0.RC, g0.ZC_, g0.M_DOCK = AD, PSID, THD, M_D, RC, ZC_, M_DOCK
NOTCH = g0.NOTCH = (_nx - 9.0, _nx + 14.0, 47.0)
def mirror_y(s): return s.mirror("XZ")
def cover():
    g0.XH = XHF                      # the dock belongs to the FRONT hip
    try:
        return g0.cover(True)
    finally:
        g0.XH = XHR
def low_wire_solid(t, z0, z1):       # the well's outline: r4_boards_on_edge's, less the two front hip pockets
    s = g0.scallop(box(-g0.HXB, g0.HXB, -g0.HYB, g0.HYB, 0, 1), -1, 2)
    for sy in (1, -1):
        s = s.cut(box(PODX - 3.4, 100, *sorted((sy * (YPI - PW - 0.45), sy * 60)), -1, 2))
    s = s.edges("|Z").fillet(2.4)
    w = s.faces(">Z").val().outerWire()
    if t:
        w = w.offset2D(-t)[0]
    zf = w.Center().z
    return cq.Workplane(obj=cq.Solid.extrudeLinear(w, [], cq.Vector(0, 0, z1 - z0))).translate((0, 0, z0 - zf))
g0.low_wire_solid = low_wire_solid
def basket():
    k = g0.basket()
    x0, x1, y0 = NOTCH               # the same notch on the right for the second dock
    return k.union(box(x0 - WT, x1 + WT, -HYC + 0.3, -y0 + WT, ZC1, RIM)).cut(box(x0, x1, -HYC - 1, -y0, ZC0 - 1, RIM + 1))
handle, cavity, rake, wand = g0.handle, g0.cavity, g0.rake, g0.wand

# ---------------------------------------------------------------- chassis
def tub():
    t = rbox(-XO, XO, -YWO, YWO, ZF0, HC, 4.0)
    for sy in (1, -1):
        t = t.cut(box(PODX, XO + 1, *sorted((sy * (YPI - PW), sy * 60)), ZF0 - 1, HC + 1))     # the front hip servos stand here
    for sy in (1, -1):
        y = lambda a, e: sorted((sy * a, sy * e))
        t = t.union(box(-PODX, PODX, *y(YWI, HWO - COVT), ZF0, ZF0 + 2)).union(box(-PODX, PODX, *y(YWI, YWO), ZF0, PT))
        for sx in (1, -1):
            t = t.union(box(*sorted((sx * (PODX - 1.6), sx * PODX)), *y(YWI, HWO - COVT), ZF0, PT))
    t = t.cut(box(-XI, XI, -YWI, YWI, ZF0 + 2, HC + 1))
    # rear: two pockets across the body, as stock
    X = lambda a, e: sorted((-a, -e))
    t = t.union(rbox(*X(XO - 1, XE), -YG, YG, -3.0, 0.0, 4.0)).union(box(*X(XE - 4, XE), -YG, YG, 0, HC))
    for sy in (1.0, -1.0):
        t = t.union(box(*X(XO, XE - 4), *sorted((sy * (YIN - c - 3), sy * (YIN - c))), 0, HC))
    for x0 in (XO, XE - 11.0):
        t = t.union(box(*X(x0, x0 + 7.0), -4.4, 4.4, 0, HC))
        t = t.cut(zc(-(x0 + 3.5), 0, 1.7, 14, HC + 1)).cut(box(*X(x0 + 0.6, x0 + 6.4), -2.9, 9.0 if x0 == XO else 2.9, 23, 25.7))
    t = t.cut(box(*X(XI - 1, XO + 5), 10.0, 20.0, ZF0 + 2, 4.0)).cut(box(*X(XI - 1, XO + 5), -20.0, -10.0, ZF0 + 2, 4.0))
    for sy in (1.0, -1.0):
        for z in (8.0, 24.0):
            t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, *X(XE - 5, XE + 1)))
    # nose with the camera's rail
    t = t.union(rbox(XO - 1, NXF, -NHW, NHW, ZF0, DZ0, 2.0)).union(rbox(XO - 1, CHX, -11.0, 11.0, PADZ + 1.3, PADZ + 3.3, 1.5))
    t = t.cut(box(XI - 1, NXF + 1, -9, 9, ZF0 + 2, -2.0))                                                 # camera ribbon goes straight into the body
    zl = ZLK
    t = t.cut(xc(0, zl, 1.7, NXF - 9, NXF + 1)).cut(box(NXF - 4.7, NXF - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
    # front: two pockets along the body, outside the well
    for sy in (1.0, -1.0):
        y = lambda a, e: sorted((sy * a, sy * e))
        p = rbox(PODX + 0.1, XPF, *y(YPI - PW, YPO + PW), -3.0, HC, 3.5).union(box(PODX - 0.3, PODX + 3, *y(YWI, HWO - COVT - 0.4), -3.0, HC))
        p = p.union(box(PODX - 0.3, XPF, *y(YPI - PW, YPI), ZF0, HC)).union(box(PODX - 0.3, XPF, *y(YPI - 9.4, YPI - PW + 0.5), ZF0, ZF0 + 2))
        p = p.cut(box(XHF - (L - OFF) - c, XPF + 1, *y(YPI, YPO), 0, HC + 1))
        p = p.union(box(XPF - 6.3, XPF, *y(NHW - 1, YPI - PW + 0.5), ZF0, HC))                                    # column: screw of the front hip cap, ties the pocket to the nose
        t = t.union(p)
        t = t.cut(zc(XPF - 3.2, sy * 20.0, 1.7, 14, HC + 1)).cut(box(XPF - 6.0, XPF + 1, sy * 20 - 2.9, sy * 20 + 2.9, 23, 25.7))
        for z in (8.0, 24.0):                                                                                  # ASSUMED screws into the servo's case, from outside
            t = t.cut(yc(XHF - 25.0, z, 1.15, *y(YPO - 1, YPO + PW + 1)))
        t = t.cut(rbox(XPF - 16, XPF - 4.5, *y(YPO - 1, YPO + PW + 1), 11, 21, 3.0, "|Y"))                     # lighter, and the hip plug can be reached
        t = t.cut(box(XHF - (L - OFF) + 2, XHF - (L - OFF) + 10, *y(YPI - PW - 1, YPI + 1), 1.0, 7.0))         # lead into the well's floor space
        for x, z in SCX:
            t = t.union(yc(x, z, 3.5, *y(YWO - 0.1, g0.YB0))).cut(yc(x, z, 1.7, *y(YWI - 1, g0.YB0 + 1)))
            n = cq.Workplane("XZ").polygon(6, 6.6).extrude(2.5).translate((x, 2.5, z))
            t = t.cut(n.translate((0, YWI - 0.1, 0)) if sy > 0 else n.translate((0, -YWI - 2.4, 0)))
        for x in (-22.0, 22.0):
            t = t.cut(box(x - 9, x + 9, *y(YWI - 1, YWO + 0.5), ZF0 + 2, ZF0 + 5))
        t = t.cut(rbox(*sorted((-(PODX - 3), -(PODX + 1))), *y(g0.YB1 + 1, HWO - COVT - 1.5), 2.0, 28.0, 2.0, "|X"))
    return t
ZLK = 26.0
def rail_nose(): return cc.dovetail_x(NXF, 0, 19.5, DZ0).cut(xc(0, ZLK, 1.7, NXF - 1, NXF + 6))      # standard section, only 12.5 mm long: the camera sits under it
def hipcap_f():
    p = rbox(XPF - 6.3, NXF - 0.2, -NHW, NHW, DZ0, DZ1, 2.0)
    for sy in (1, -1):
        p = p.union(rbox(PODX + 0.2, XPF - 0.5, *sorted((sy * (YPI - PW), sy * (YPO + PW))), DZ0, DZ1, 3.0)).union(box(XPF - 6.3, XPF - 0.5, *sorted((sy * (NHW - 3), sy * (YPI + 1))), DZ0, DZ1))
    for sy in (1, -1):
        p = p.cut(zc(XPF - 3.2, sy * 20.0, 1.7, DZ0 - 1, DZ1 + 1)).cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(1.7).loft().translate((XPF - 3.2, sy * 20.0, DZ1 + 0.01)))
    return p
def pads():                          # TPU, screwed or glued: what the robot sits on
    p = None
    for x, y in PADS:
        q = zc(x, y, 3.1, PADZ, PADZ + 1.3) if x > 80 else zc(x, y, 4.5 if x < 0 else 3.1, PADZ, ZF0) if abs(y) < 48 else zc(x, y, 4.5, PADZ, -3.0)
        p = q if p is None else p.union(q)
    return p
def campod():                        # camera housing, hangs on the short nose rail
    x1 = NXF + 13.2
    p = rbox(NXF + 0.3, x1, -14.5, 14.5, CAMZ - 13.4, CAMZ + 13.4, 4.0, "|X").union(rbox(NXF + 0.3, x1 - 3, -11, 11, CAMZ + 6, DZ0 + 0.5, 3.0, "|X"))
    p = p.cut(box(NXF, NXF + 9.0, -12.7, 12.7, CAMZ - 12.2, CAMZ + 12.2))                                       # the camera's board and body, open at the back
    p = p.cut(cc.slot_x(NXF, 0, 19.0, 60)).cut(xc(0, CAMZ, 7.4, NXF + 7, x1 + 1))
    return p.cut(xc(0, ZLK, 1.7, NXF, NXF + 20)).cut(xc(0, ZLK, 3.1, NXF + 8.0, NXF + 20))
def camera():                        # PLACEHOLDER
    return box(NXF + 1.0, NXF + 3.0, -12.5, 12.5, CAMZ - 12, CAMZ + 12).union(box(NXF + 3, NXF + 8.5, -7, 7, CAMZ - 7, CAMZ + 7)).union(xc(0, CAMZ, 7.0, NXF + 8, CAMX - 0.5)).union(xc(0, CAMZ, 4.2, CAMX - 0.6, CAMX))
LENS = np.array([CAMX + 0.3, 0.0, CAMZ])

# ---------------------------------------------------------------- the longer claw shin
def cshin():
    """stack_leg_claw's claw body from its cross bar down, unchanged; its rings go up by EXT on a windowed box neck."""
    s = d_cshin0().cut(box(-40, 40, -40, 40, -d.BAR0 + 0.01, 30))
    PY0, PY1, NK = d.PY0, d.PY1, d.NECK
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, EXT, 11.0, y0, y1)).union(box(-NK, NK, y0, y1, -d.BAR1 if sy < 0 else d.PZ + d.HUB_R + 0.4, EXT))
        if sy > 0:
            s = s.union(d.ext(d.hull2(d.circ(0, 0, 9.0), d.circ(d.PX, d.PZ, d.HUB_R)), y0, y1).cut(yc(d.PX, d.PZ, d.BOSS_R + 0.3, y0 - 1, y1 + 1)))
    nk = box(-NK, NK, -PY1, d.HY1, -d.BAR1, EXT - d.BAR0).union(box(-NK, NK, 0, PY1, d.PZ + d.HUB_R + 0.4, EXT - d.BAR0))
    s = s.union(nk.cut(rbox(-NK - 1, NK + 1, -PY0 + 3.5, PY0 - 3.5, -d.BAR0 + 0.5, EXT - d.BAR0 - 4.0, 4.0, "|X")))
    s = d.disc_holes_y(s, 0, EXT, -PY1 - 1, PY1 + 1)
    return s
d_cshin0 = d.cshin
d.cshin = cshin

def link_f(front=True):              # stock thigh and foot servo, stretched: the stock functions read these globals
    keep = (sk.FEM, sk.UE, sk.U0)
    sk.FEM, sk.UE, sk.U0 = (v + DFEM for v in keep)
    try:
        return sk.link(), sk.servo_foot(), sk.discs_y(sk.FEM, 0)
    finally:
        sk.FEM, sk.UE, sk.U0 = keep
d.GROUPS_C["thigh"] = ("link_f", "foot_f", "horn_foot_f")
def spad():                          # TPU pad on the thumb's side facing the other claw: two shut claws press an object between these, clear of the micro servo's cover
    return box(d.XFJ + 0.5, d.XT1 - 0.5, -17.8, -d.JW, -74.0, -46.0).edges("<Y").chamfer(1.2)
d.CLAW_FIXED = d.CLAW_FIXED + ("spad",)
d.GROUPS_C["shin"] = d.GROUPS_C["shin"] + ("spad",)

BODY = ("tub", "rail_nose", "campod", "camera", "pads", "cap_f", "cap_r", "cover", "cover2", "board", "board2", "parts", "parts2")
BASKET = ("basket", "handle", "pivots")
sk.BODY = d.BODY = BODY
PRINTED = (("tub", 1), ("campod", 1), ("cap_f", 1), ("cap_r", 1), ("cover", 1), ("cover2", 1), ("basket", 1), ("handle", 1), ("coxa", 4), ("link", 2), ("link_f", 2), ("shin", 2), ("cshin", 2), ("cap", 2), ("finger", 2))
CK = ("b_red", "b_yellow", "b_blue")
BALL_R = 32.5                        # `ball`: tennis-ball size, 65 mm, 58 g
BAG = (80.0, 35.0, 20.0)             # `snack bag`: long, soft, placeholder block; same cross section as `wrapper`
def solids():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(), foot=sk.servo_foot(),
             horn_foot=sk.discs_y(FEM, 0), shin=sk.shin(), rail_shin=sk.rail_shin(), boot=sk.from_cc_shin(cc.boot()), cshin=cshin(), cap=d.cap(), shoe=d.shoe(),
             micro=d.micro(), finger=d.finger(), fpad=d.fpad(), spad=spad())
    s.update(tub=tub(), rail_nose=rail_nose(), campod=campod(), camera=camera(), pads=pads(), cap_f=hipcap_f(), cap_r=g0.hipcap(-1.0), cover=cover(), board=g0.board(), parts=g0.parts(),
             basket=basket(), handle=handle(), pivots=b.pivots(), rake=rake(), wand=wand())
    for n in ("board", "parts", "cover"):
        s[n + "2"] = mirror_y(s[n])
    s["link_f"], s["foot_f"], s["horn_foot_f"] = link_f()
    s.update(b.obj_solids())
    s["ball"] = cq.Workplane("XY").sphere(BALL_R)
    s["bag"] = cq.Workplane("XY").box(BAG[1], BAG[0], BAG[2], centered=(True, True, False)).edges().fillet(6)
    s.update({n: r4.brick() for n in CK})
    return s
