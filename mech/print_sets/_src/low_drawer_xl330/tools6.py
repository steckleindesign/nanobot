"""The six tools of the 2026-12-24 tool set for the three low_drawer print sets (the same file sits in each set's _src folder).

basket          = the drawer (host script).
scoop           = the drawer's own dustpan lip (host script); no extra part.
gripper_chassis = hangs on the drawer's header bar in front of the mouth: one MG92B, shaft down, one moving finger against a fixed jaw wall.
mop_chassis     = hangs on the same header bar: a shoe in front of the mouth, below the belly plane, with a hook-and-loop pad.
gripper_leg, duster, mop_leg = on the front left ankle socket (the door's dovetail), tongue up into the socket, kept by one M3 whose shank
                  lies over the socket's top (nut in a slot of the tool's ear).
The nose mount ("nose rail" of this design): a tab under the drawer header + a plate on its front face, one M3 x 8/10 from below through the
tab into a nut dropped into a hex pocket in the header's top (host drawer gets hole, pocket and, where the header is narrow, a boss).

Frames: leg tools are modelled in the host's parked tool frame L (the frame its tongue() is drawn in: x along the level shin, outward;
socket on the -y side; z up). Nose tools are modelled in the chassis frame. Head frame h of a gripper: shaft axis = z through the origin,
z = 0 on the floor, servo long end towards -x, jaws towards +x, fixed jaw on +y.
Everything MG92B is the owner's measurement as used in low_drawer_mg92b.py."""
import os, sys, math
import numpy as np
import cadquery as cq
from OCP.gp import gp_Trsf

# ---- MG92B (measured by the owner; same constants as low_drawer_mg92b.py) ----
SL, SW, SH = 22.5, 12.0, 25.0
EO, EAR_T, EAR_DROP = 4.25, 2.0, 2.5
HOLE_A, HOLE_B = -20.25, 7.75
OFF = 5.0
TOWER_R, TOWER_H, SPL_R, SPL_TOP = 5.9, 4.0, 2.4, 9.0
HUB_R, HUB_H, ARM_T, HORN_LEN, ROOT_W, TIP_W, HUB_PROUD = 3.5, 5.0, 2.0, 16.5, 6.0, 3.5, 0.5
HUB_Z0 = SPL_TOP + 0.3 - HUB_H       # ASSUMED as in the host
ARM_Z0 = HUB_Z0 + HUB_H - HUB_PROUD - ARM_T
HEAD_H = 1.5                         # ASSUMED horn screw head
FIT, c = 0.30, 0.3
MICRO_G = 13.8
NYLON = 1.01
# ---- gripper head ----
ZC = HUB_Z0 + HUB_H + HEAD_H + 1.0   # servo case top above the floor, shaft down: the horn screw's head is 1.0 above the floor (11.8)
RZ0 = ZC + EAR_DROP + EAR_T          # ring underside = the ears' far face (16.3)
RZ1 = RZ0 + 3.4                      # ring top (19.7): plain M2 nuts sit on it
FZ0, FZ1 = ZC - (ARM_Z0 + ARM_T + 0.15), ZC - (TOWER_H + c)     # finger hub plate, between the horn arm and the tower (2.85 .. 7.5)
J0 = 8.0                             # fixed jaw face, from the shaft axis
GRIP = 15.8                          # the blade is parallel to the jaw at this gap (a 2x4 brick's width)
BT = 3.0                             # blade thickness
FLEN = 48.0                          # blade and jaw reach from the shaft axis
JZ0, JZ1 = 1.0, 11.0                 # jaw wall beyond the ring; blade 1.5 .. 11.0
OPEN, SHUT = -30.0, 12.0             # finger angles about the shaft (0 = parallel at GRIP)
PADT = 3.0                           # ASSUMED: microfibre pad with its hook-and-loop backing, lightly pressed
DL = 62.0                            # duster paddle reach beyond the foot tip
MPL, MPW = 34.0, 40.0                # leg mop pad plate
MW = 28.0                            # chassis mop shoe, along the body


def box(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def zc(x, y, r, z0, z1): return cq.Workplane("XY").center(x, y).circle(r).extrude(z1 - z0).translate((0, 0, z0))
def xc(y, z, r, x0, x1): return cq.Workplane("YZ").center(y, z).circle(r).extrude(x1 - x0).translate((x0, 0, 0))
def hexz(x, y, af, z0, z1): return cq.Workplane("XY").center(x, y).polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((0, 0, z0))
def prism(pts, z0, z1): return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))
def Tr(x, y, z): M = np.eye(4); M[:3, 3] = (x, y, z); return M
def Rz(d):
    a = math.radians(d); M = np.eye(4); M[0, 0] = M[1, 1] = math.cos(a); M[0, 1] = -math.sin(a); M[1, 0] = math.sin(a); return M
def tf(sol, M):
    t = gp_Trsf(); t.SetValues(*[float(v) for v in np.asarray(M)[:3].ravel()])
    return cq.Workplane("XY").newObject([sol.val().moved(cq.Location(t))])
def bb(s):
    b = s.val().BoundingBox(); return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
def vol(a, b):
    try: return a.intersect(b).val().Volume()
    except Exception: return 0.0
def boxed(parts): return [(n, p) + bb(p) for n, p in parts]
def hits(moving, static, tol=0.2):
    out = []
    for na, a in moving:
        lo, hi = bb(a)
        for nb, b, blo, bhi in static:
            if np.all(lo < bhi) and np.all(blo < hi) and vol(a, b) > tol: out.append(f"{na}/{nb}")
    return out
def keyhole(cl):
    r2 = TIP_W / 2 + cl; d = HORN_LEN + cl - r2; x0 = math.sqrt(HUB_R ** 2 - (ROOT_W / 2) ** 2) - 0.8
    return [(x0, -ROOT_W / 2 - cl)] + [(d + r2 * math.cos(a), r2 * math.sin(a)) for a in np.linspace(-math.pi / 2, math.pi / 2, 13)] + [(x0, ROOT_W / 2 + cl)]


# ---------------------------------------------------------------- gripper head (head frame)
def servo_down():                    # MG92B, shaft down, with its horn hub and screw head (the arm is inside the finger)
    s = box(OFF - SL, OFF, -SW / 2, SW / 2, -SH, 0).union(box(OFF - SL - EO, OFF + EO, -SW / 2, SW / 2, -EAR_DROP - EAR_T, -EAR_DROP))
    s = s.union(zc(0, 0, TOWER_R, 0, TOWER_H)).union(zc(0, 0, SPL_R, TOWER_H, SPL_TOP))
    s = s.union(zc(0, 0, HUB_R, HUB_Z0, HUB_Z0 + HUB_H)).union(zc(0, 0, 2.3, HUB_Z0 + HUB_H, HUB_Z0 + HUB_H + HEAD_H))
    for x in (HOLE_A, HOLE_B):       # ear screws M2 x 6, heads on the shaft side
        s = s.union(zc(x, 0, 1.9, -EAR_DROP, -EAR_DROP + 1.6))
    return tf(s, Tr(0, 0, ZC) @ np.diag([1.0, -1.0, -1.0, 1.0]))

def finger():
    """Moving finger, head frame at angle 0. The stock single-arm horn lies in the pocket under the hub (the owner's femur-plate fit),
    the horn screw clamps horn and finger to the spline."""
    yb = J0 - GRIP                   # blade's inner face
    f = zc(0, 0, 7.5, FZ0, FZ1).union(box(0, 18.5, -3.7, 4.3, FZ0, FZ1)).union(box(5.0, 18.5, yb - BT, -3.6, FZ0, FZ1))   # +y side 4.3: 1.2 or more beside the horn pocket (was 3.7 -> 0.9)
    f = f.union(box(8.0, FLEN, yb - BT, yb, 1.5, JZ1))
    f = f.cut(zc(0, 0, HUB_R + FIT, FZ0 - 1, FZ1 + 1)).cut(prism(keyhole(FIT), FZ0 - 0.01, FZ0 + ARM_T + 0.3))
    return f

def head(wx0, wx1, wt, lipcut=None):
    """Ring the ears sit under (servo pushed up from below, two M2 x 6 from below into plain nuts on the ring), and the wall that is the
    fixed jaw. wx0 .. wx1: the wall's extent along the head; wt: its thickness."""
    r = box(-24.0, 11.5, -7.9, J0 + wt, RZ0, RZ1).cut(box(OFF - SL - c, OFF + c, -SW / 2 - c, SW / 2 + c, RZ0 - 1, RZ1 + 1))
    for x in (HOLE_A, HOLE_B): r = r.cut(zc(x, 0, 1.2, RZ0 - 1, RZ1 + 1))
    w = box(wx0, wx1, J0, J0 + wt, JZ0, RZ1).cut(box(13.0, wx1 + 1, J0 - 1, J0 + wt + 1, JZ1, RZ1 + 1))
    tie = box(-17.0, -5.0, -13.9, -7.8, RZ0, RZ1).cut(box(-13.5, -8.5, -11.9, -9.7, RZ0 - 1, RZ1 + 1))   # lug with a cable-tie slot for the lead, on the ring's outer side
    return r.union(w).union(tie)


# ---------------------------------------------------------------- leg tools (frame L)
def leg_numbers(k):
    YP1 = k.SK1 - 0.3; YP0 = YP1 - k.TPT
    PZ0 = max(k.ZFL + 1.0, k.ZT0 - 3.0)
    ZE = k.ZST + 0.2 + 1.7           # keeper screw axis: the shank lies 0.2 above the socket's top
    yE = getattr(k, "YEC", None) or (YP0 + k.YE1) / 2      # YEC: set where the nut slot opens sideways (towards the shin) instead of upwards
    XE0, XE1 = k.XS1 + 0.4, k.XS1 + 6.8
    return dict(YP0=YP0, YP1=YP1, PZ0=PZ0, ZE=ZE, yE=yE, XE0=XE0, XE1=XE1, YG=YP0 - J0)

def mount(k):
    """Plate on the socket's mouth face with the host's tongue, and the ear at the socket's outer end with the keeper screw."""
    n = leg_numbers(k); YP0, YP1, ZE, yE, XE0, XE1 = n["YP0"], n["YP1"], n["ZE"], n["yE"], n["XE0"], n["XE1"]
    p = box(k.XS0 + 1.0, XE1, YP0, YP1, n["PZ0"], k.ZT1).union(k.tongue)
    side = getattr(k, "YEC", None) is not None; top = ZE + (4.45 if side else 3.5)
    p = p.union(box(XE0, XE1, YP0, YP1, k.ZT1 - 1.0, top)).union(box(XE0, XE1, YP0, k.YE1, ZE - 4.45, top))
    p = p.cut(xc(yE, ZE, 1.7, XE0 - 1, XE1 + 1))                                                                         # M3 clearance
    if side: return p.cut(box(XE0 + 1.8, XE0 + 4.6, yE - 3.3, k.YE1 + 1, ZE - 2.85, ZE + 2.85))                          # nut slot open towards the shin: nut put in before the tool goes on
    return p.cut(box(XE0 + 1.8, XE0 + 4.6, yE - 3.3, yE + 3.3, ZE - 2.85, ZE + 4.5))                                     # nut slot open on top

def keeper(k):                       # M3 x 12 pan head with its nut, for the clash checks
    n = leg_numbers(k)
    return xc(n["yE"], n["ZE"], 1.5, n["XE1"] - 12.0, n["XE1"]).union(xc(n["yE"], n["ZE"], 2.8, n["XE1"], n["XE1"] + 2.0))

def gripper_leg(k):
    n = leg_numbers(k)
    return mount(k).union(tf(head(k.XS0 + 1.0 - k.XG, FLEN, k.TPT), Tr(k.XG, n["YG"], k.ZFL)))

def duster(k):
    n = leg_numbers(k); YP0 = n["YP0"]; z0 = n["PZ0"]; h = min(14.0, k.ZT1 - z0)
    p = mount(k).union(box(n["XE1"] - 0.1, k.TIP + DL, YP0, YP0 + 2.4, z0, z0 + h))
    for x0 in (k.TIP + 10.0, k.TIP + 36.0):                                # slots: a strip of microfibre is threaded through, or a sleeve tied on
        p = p.cut(box(x0, x0 + 20.0, YP0 - 1, YP0 + 3.4, z0 + h / 2 - 2.0, z0 + h / 2 + 2.0))
    return p

def fluff(k):                        # bought: microfibre sleeve or chenille head on the paddle (a soft block here)
    n = leg_numbers(k); YP0 = n["YP0"]; z0 = n["PZ0"]
    return box(k.TIP + 6.0, k.TIP + DL + 4.0, YP0 - 6.0, YP0 + 8.4, max(k.ZFL + 0.3, z0 - 5.0), z0 + 19.0)

def mop_leg(k):
    n = leg_numbers(k); YP0 = n["YP0"]; z0 = k.ZFL + PADT
    p = mount(k).union(box(n["XE1"] - 0.1, k.TIP + 3.0 + MPL, YP0, YP0 + 2.4, z0, max(z0 + 8.0, n["PZ0"] + 6.0)))
    return p.union(box(k.TIP + 3.0, k.TIP + 3.0 + MPL, YP0, YP0 + MPW, z0, z0 + 2.4))

def pad_leg(k):
    n = leg_numbers(k)
    return box(k.TIP + 3.0, k.TIP + 3.0 + MPL, n["YP0"], n["YP0"] + MPW, k.ZFL, k.ZFL + PADT)


# ---------------------------------------------------------------- nose mount and nose tools (chassis frame)
def nose_lock(drawer, k):
    """Host drawer + the lock: M3 clearance hole down through the header, hex pocket for the nut in its top, and a boss where the header is narrow."""
    if k.BOSS: drawer = drawer.union(box(k.BOSS[0], k.BOSS[1], k.YL - 5.5, k.YL + 5.5, k.BOSS[2], k.HTOP))
    return drawer.cut(zc(k.XLK, k.YL, 1.7, k.TZ - 1, k.HTOP + 1)).cut(hexz(k.XLK, k.YL, 5.8, k.HTOP - 2.7, k.HTOP + 0.1))

def clamp(k, y0, y1, zbot):
    tab = box(k.XLK - 5.0, k.XF + 0.4, k.YL - 6.0, k.YL + 6.0, k.TZ - 3.0, k.TZ - 0.2).cut(zc(k.XLK, k.YL, 1.7, k.TZ - 4, k.TZ + 1))   # TZ: underside of the header (or of its boss) at the lock
    return tab.union(box(k.XF + 0.3, k.XF + 3.0, min(y0, k.YL - 7.0), max(y1, k.YL + 7.0), zbot, k.HTOP))

def lock_screw(k):                   # M3 from below, pan head under the tab
    L = k.LOCKLEN
    return zc(k.XLK, k.YL, 1.5, k.TZ - 3.0, k.TZ - 3.0 + L).union(zc(k.XLK, k.YL, 2.8, k.TZ - 5.0, k.TZ - 3.0))

def lipcut(k):                       # room for a dustpan lip that stands out in front of the mouth
    return box(k.XF - 1, k.XF + k.LIPX + 0.5, -200, 200, k.ZF - 50, k.ZF + k.LIPZ + 0.4) if k.LIPX > 0 else None

def gripper_chassis(k):
    XGC = k.XF + 3.0 + 24.0
    zb = k.ZF + (k.LIPZ + 0.4 if k.LIPX > 0 else JZ0)
    p = clamp(k, -7.9, J0 + 2.4, zb).union(tf(head(-24.1, FLEN, 2.4), Tr(XGC, 0, k.ZF)))
    lc_ = lipcut(k)
    return p.cut(lc_) if lc_ is not None else p

def mop_chassis(k):
    zs0 = k.ZB - k.MOPB - 1.0 + PADT                                     # shoe underside: the pad's face is 1 mm below the floor of the mop stance (pressed)
    XSH = k.XF + (k.LIPX + 0.8 if k.LIPX > 0 else 0.3)
    zl = k.ZF + k.LIPZ + 0.5 if k.LIPX > 0 else zs0
    p = clamp(k, -12.0, 12.0, zl).union(box(k.XF + 0.3, XSH + 2.7, -12.0, 12.0, zl, zl + 3.0)).union(box(XSH, XSH + 2.7, -12.0, 12.0, zs0, zl + 3.0))
    p = p.union(box(XSH, XSH + MW, -k.MY, k.MY, zs0, zs0 + 2.4)).union(box(XSH, XSH + 2.7, -k.MY, k.MY, zs0, zs0 + 8.0))
    for y in (-11.9, 9.5):                                               # gussets
        p = p.union(cq.Workplane("XZ").polyline([(XSH + 2.6, zs0 + 2.3), (XSH + MW - 4.0, zs0 + 2.3), (XSH + 2.6, zs0 + 16.0)]).close().extrude(-2.4).translate((0, y, 0)))
    return p

def pad_chassis(k):
    zs0 = k.ZB - k.MOPB - 1.0 + PADT; XSH = k.XF + (k.LIPX + 0.8 if k.LIPX > 0 else 0.3)
    return box(XSH, XSH + MW, -k.MY, k.MY, zs0 - PADT, zs0)


# ---------------------------------------------------------------- all of it
LEG_TOOLS = dict(gripper_leg=("gripper_leg", "gl_servo", "gl_finger", "keeper"), duster=("duster", "keeper", "fluff"), mop_leg=("mop_leg", "keeper", "pad_leg"))
NEW = (("gripper_chassis", 1), ("gripper_leg", 1), ("gripper_finger", 2), ("duster", 1), ("mop_chassis", 1), ("mop_leg", 1))
WHAT = dict(
    gripper_chassis=("chassis gripper body: tab and plate on the drawer header, ring for one MG92B (shaft down), fixed jaw wall, tie lug", "upside down, ring on the bed"),
    gripper_leg=("leg gripper body: tongue and plate for the front left ankle socket, keeper ear, ring for one MG92B, fixed jaw wall", "jaw wall on the bed"),
    gripper_finger=("moving finger of either gripper: hub with the horn pocket, blade", "hub's top face on the bed, pocket up"),
    duster=("duster holder: tongue plate, keeper ear, slotted paddle for a microfibre strip or sleeve", "flat on the paddle's outer face"),
    mop_chassis=("chassis mop: tab and plate on the drawer header, shoe for a hook-and-loop microfibre pad", "shoe's underside on the bed"),
    mop_leg=("leg mop: tongue plate, keeper ear, pad plate beyond the foot", "plate's outer face on the bed, supports under the pad plate"))
COL = dict(gripper_chassis="#e0407b", gripper_leg="#e0407b", gripper_finger="#ff9fc4", gl_finger="#ff9fc4", gc_finger="#ff9fc4", gl_servo="#2b2d31", gc_servo="#2b2d31",
           duster="#2f7fd6", fluff="#f3d23c", mop_chassis="#19a7a0", mop_leg="#19a7a0", pad_leg="#6fd0e8", pad_chassis="#6fd0e8", keeper="#9a9da3", lock="#9a9da3",
           brick="#cc140f", brick2="#f2b80d")

def build(k, brick):
    """Returns the tool solids. Leg tools and their bought parts in frame L, nose tools in the chassis frame."""
    n = leg_numbers(k); T = {}
    HL = Tr(k.XG, n["YG"], k.ZFL); HC_ = Tr(k.XF + 27.0, 0, k.ZF)
    T["gripper_leg"] = gripper_leg(k); T["duster"] = duster(k); T["mop_leg"] = mop_leg(k); T["keeper"] = keeper(k)
    T["fluff"] = fluff(k).cut(T["duster"]); T["pad_leg"] = pad_leg(k)
    f = finger(); sv = servo_down(); T["gripper_finger"] = f
    T["gl_servo"] = tf(sv, HL); T["gc_servo"] = tf(sv, HC_)
    for nm, a in (("", 0.0), ("_open", OPEN), ("_shut", SHUT)):
        T["gl_finger" + nm] = tf(f, HL @ Rz(a)); T["gc_finger" + nm] = tf(f, HC_ @ Rz(a))
    T["gripper_chassis"] = gripper_chassis(k); T["mop_chassis"] = mop_chassis(k); T["pad_chassis"] = pad_chassis(k); T["lock"] = lock_screw(k)
    B = Tr(FLEN - 12.5, J0 - GRIP / 2, 0)                                # a 2x4 brick held: 23 mm of its length between the jaws
    T["gl_brick"] = tf(brick, HL @ B); T["gc_brick"] = tf(brick, HC_ @ B)
    return T

def grams(T):
    return {nm: T[nm].val().Volume() / 1000 * NYLON for nm, _ in NEW}

def opening():
    a = math.radians(-OPEN); yb = J0 - GRIP
    tip = FLEN * math.sin(-a) + yb * math.cos(a)                          # blade's inner face at the tip, opened
    a2 = math.radians(SHUT); tip2 = FLEN * math.sin(a2) + yb * math.cos(a2)
    return J0 - tip, J0 - tip2


# ---------------------------------------------------------------- checks
def check(H, T, P=print):
    """H: the host's adaptor (see each host script). Returns numbers; prints every finding."""
    k = H.cfg; n = leg_numbers(k); N = {}; nb = 0
    g = grams(T); N["grams"] = g
    for nm, q in NEW:
        lo, hi = bb(T[nm]); sol = T[nm].val()
        P(f"    {nm:16s} x{q} {g[nm]:5.1f} g  {' x '.join('%.0f' % v for v in hi - lo)}  one solid {len(T[nm].solids().vals()) == 1}, valid {sol.isValid()}")
        nb += 0 if (len(T[nm].solids().vals()) == 1 and sol.isValid()) else 1
    op, sh = opening(); N["open"] = op; N["shut"] = sh
    P(f"grippers: jaws {op:.1f} mm apart at the tip opened ({OPEN:.0f} deg), parallel at {GRIP} mm (0 deg), {sh:.1f} mm at the tip shut ({SHUT:+.0f} deg); blade and jaw {JZ1 - 1.5:.1f} mm high, reaching {FLEN:.0f} mm from the shaft")
    body = H.body(); bodyb = boxed(body); door = boxed(H.door())
    # ---- chassis gripper, robot sitting on its belly
    sit = boxed(H.legs(H.SIT))
    grp = [(q, T[q]) for q in ("gripper_chassis", "gc_servo", "gc_finger", "gc_finger_open", "gc_finger_shut", "lock")]
    bad = hits(grp, bodyb + sit) + hits(grp[1:5], boxed(grp[:1])) + hits(grp[2:5], boxed(grp[1:2])) + hits([("brick", T["gc_brick"])], boxed(grp[:3]) + bodyb, 0.5)
    lo, hi = bb(T["gripper_chassis"]); top = max(hi[2], bb(T["gc_servo"])[1][2]) - k.ZF
    N["gc_top"] = top; N["gc_reach"] = bb(T["gc_finger"])[1][0] - k.XF
    P(f"gripper_chassis on the drawer header, robot sitting on its belly, legs in the sit pose, finger open / at a brick / shut, brick in the jaws on the floor: {sorted(set(bad)) or 'no clash'}; "
      f"top {top:.1f} mm above the floor (working height {H.work_h:.1f}: adds {max(0.0, top - H.work_h):.1f}); jaws reach {N['gc_reach']:.0f} mm ahead of the mouth; underside {min(lo[2], bb(T['gc_finger'])[0][2]) - k.ZF:.1f} mm above the floor")
    nb += len(set(bad))
    # ---- chassis mop, robot in the mop stance and standing
    mp = [(q, T[q]) for q in ("mop_chassis", "pad_chassis", "lock")]
    bad = hits(mp, bodyb + boxed(H.legs(H.MOP))) + hits(mp, boxed(H.legs(H.STAND)))
    lo, hi = bb(T["pad_chassis"]); N["mop_area"] = (hi[0] - lo[0]) * (hi[1] - lo[1]) / 100; N["mop_below"] = k.ZB - lo[2]
    P(f"mop_chassis on the drawer header, robot in the mop stance (shoe drawn for a belly {k.MOPB:.1f} mm up) and standing: {sorted(set(bad)) or 'no clash'}; pad {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} mm = {N['mop_area']:.0f} cm2, "
      f"its face {N['mop_below']:.1f} mm below the belly (1 mm of press in the mop stance); top below the lid: adds 0 to the height; the robot cannot sit flat on its belly with it on")
    nb += len(set(bad))
    # ---- leg tools on the front left socket, robot sitting
    THS = (75.0, 60.0, 45.0, 30.0, 15.0, 0.0, -15.0, -30.0, -45.0, -60.0)
    N["leg"] = {}
    for tool, names in LEG_TOOLS.items():
        extra = ("gl_finger_open", "gl_finger_shut") if tool == "gripper_leg" else ()
        soft = ("fluff", "pad_leg")
        clear, cleard, stops, tops = [], [], {}, []
        for th in THS:
            okp, okd = True, True
            for al in (H.AL_P, H.al_lift(15.0)):
                M = H.tool_M(th, al); mv_ = [(q, tf(T[q], M)) for q in names + extra]
                st = boxed(H.legs(H.work(th, al)))
                b = hits(mv_, bodyb + st)
                bd = hits(mv_, door)
                if b: okp = False; stops[th] = sorted(set(b))[:3]
                if b or bd: okd = False
                if al == H.AL_P: tops.append(max(bb(p)[1][2] for q, p in mv_ if q not in soft) - k.ZF)
            if okp: clear.append(th)
            if okd: cleard.append(th)
        # the tool's own parts against each other (frame L)
        own = [(q, T[q]) for q in names + extra if q not in soft]
        b = []
        for i in range(len(own)):
            for j in range(i + 1, len(own)):
                if {own[i][0], own[j][0]} <= {"gl_finger", "gl_finger_open", "gl_finger_shut"}: continue
                b += hits([own[i]], boxed([own[j]]))
        if tool == "gripper_leg": b += hits([("brick", T["gl_brick"])], boxed(own[:3]), 0.5)
        nb += len(b) + (0 if clear else 1)
        N["leg"][tool] = dict(clear=clear, cleard=cleard, top=max(tops), stops=stops)
        P(f"{tool} on the front left socket, robot sitting, leg level at the door's height and 15 mm up, hip at {', '.join('%.0f' % t for t in THS)}: "
          f"no clash at hip {', '.join('%.0f' % t for t in clear) or 'NONE'}; with the door parked in the mouth as well: {', '.join('%.0f' % t for t in cleard) or 'none'}; "
          f"first stops {dict(list(stops.items())[:2]) or 'none'}; own parts: {sorted(set(b)) or 'no clash'}; top {max(tops):.1f} mm above the floor (adds {max(0.0, max(tops) - H.work_h):.1f})")
    # ---- fitting: the tool comes up from below onto the socket, then the keeper screw goes in along the shin
    M = H.tool_M(45.0, H.al_lift(20.0)); fl = boxed(H.legs({H.FL: H.work(45.0, H.al_lift(20.0))[H.FL]}))
    bad = []
    for tool in LEG_TOOLS:
        for d in np.arange(0.0, k.ZT1 - k.ZT0 + 3.1, 1.0):
            bad += [f"{tool} {d:.0f}:{h}" for h in hits([(tool, tf(T[tool], M @ Tr(0, 0, -d)))], fl, 0.05)]
    P(f"fitting: each leg tool raised onto the socket from {k.ZT1 - k.ZT0 + 3:.0f} mm below, 1 mm steps, against the front left leg: {sorted(set(h.split(':', 1)[1] for h in bad)) or 'free'}"); nb += len(bad)
    drv = xc(n["yE"], n["ZE"], 2.2, n["XE1"] + 2.0, n["XE1"] + 42.0); bad = []
    for tool, names in LEG_TOOLS.items():
        bad += [f"{tool}:{h}" for h in hits([("driver", tf(drv, M))], boxed([(q, tf(T[q], M)) for q in names if q not in ("keeper", "fluff")]) + fl, 0.05)]
    P(f"keeper screw: 4.4 mm driver, 40 mm long, along the shin from the foot end: {bad or 'clear on all three'}"); nb += len(bad)
    P(f"nose lock: M3 x {k.LOCKLEN:.0f} from below through the tab into the nut in the header's top ({k.HTOP - 2.7 - k.TZ:.1f} mm of header under the nut); the drawer is slid out to fit a nose tool, so the driver path is free")
    # ---- reach
    N["duster_reach"] = DL; N["mopleg_area"] = MPL * MPW / 100
    P(f"duster: paddle {DL:.0f} mm beyond the foot tip, 2.4 mm thick, two 20 x 4 mm slots; mop_leg: pad {MPL:.0f} x {MPW:.0f} mm = {N['mopleg_area']:.1f} cm2 beyond the foot, on the floor with the leg level at the door's height")
    # ---- mass and torque with the heaviest tools on: both grippers
    gc = g["gripper_chassis"] + g["gripper_finger"] + MICRO_G + 2.5; gl = g["gripper_leg"] + g["gripper_finger"] + MICRO_G + 2.5
    N["gc_g"], N["gl_g"] = gc, gl
    N["mopc_g"] = g["mop_chassis"] + 6.0; N["mopl_g"] = g["mop_leg"] + 3.0; N["dust_g"] = g["duster"] + 6.0
    heavy = gc + gl; N["heavy"] = heavy
    P(f"tool masses fitted (print + MG92B 13.8 + 2.5 screws, horn, lead ASSUMED): gripper_chassis {gc:.1f} g, gripper_leg {gl:.1f} g; mop_chassis {N['mopc_g']:.1f} g with a 6 g pad (ASSUMED); "
      f"mop_leg {N['mopl_g']:.1f} g with pad; duster {N['dust_g']:.1f} g with a 6 g cloth (ASSUMED)")
    N["torque"] = H.torque(heavy); t = N["torque"]
    P(f"heaviest set, both grippers on (+{heavy:.0f} g, robot {t['kg']*1000:.0f} g): knee {t['knee']:.2f} kg.cm standing in a trot = {100*t['knee']/t['stall_knee']:.0f} % of {t['stall_knee']} stall "
      f"({'under' if t['knee'] <= t['stall_knee'] / 2 else 'OVER'} half); ankle {t['ankle']:.2f} = {100*t['ankle']/t['stall_ankle']:.0f} % of {t['stall_ankle']}; with a full drawer as well: knee {t['knee_full']:.2f}")
    N["mop_torque"] = H.mop_torque(N["mopc_g"]); t = N["mop_torque"]
    P(f"mop stance with mop_chassis (+{N['mopc_g']:.0f} g), trot: knee {t['knee']:.2f} of {t['stall_knee']/2:.2f} allowed, ankle {t['ankle']:.2f} of {t['stall_ankle']/2:.2f} ({'under' if t['knee'] <= t['stall_knee']/2 and t['ankle'] <= t['stall_ankle']/2 else 'OVER'} half of stall; "
      f"the pad's own drag and the weight it carries are not in this)")
    # the level leg holding a leg tool off the floor: ankle and knee moment
    arm = (k.XG + FLEN / 2 - k.XA) / 10; N["hold"] = gl * arm / 1000
    P(f"front left leg holding gripper_leg level off the floor: ankle {N['hold']:.2f} kg.cm, knee {gl * (arm + H.FEM / 10) / 1000:.2f} kg.cm (tool only; {gl:.0f} g at {arm*10:.0f} mm from the ankle axis)")
    N["nb"] = nb
    P(f"TOOL clash and solid findings: {nb}")
    return N


# ---------------------------------------------------------------- PARTS.md section
def md_tools(H, N):
    k = H.cfg; g = N["grams"]; L = N["leg"]; t = N["torque"]; m = N["mop_torque"]
    cl = lambda tool: (f"clear at hip {', '.join('%.0f' % a for a in L[tool]['clear'])}" + (f"; with the door parked in the mouth only at {', '.join('%.0f' % a for a in L[tool]['cleard'])}" if L[tool]['cleard'] != L[tool]['clear'] else "; the same with the door parked in the mouth"))
    o = ["## Tools (2026-12-24: exactly these six)", "",
         "| Tool | What it is here | Where it mounts | How fitted | Height with it fitted | Changes itself? |", "|---|---|---|---|---|---|",
         f"| `basket` | the drawer | drawer bay, on the pan's ledges | slid in from the front by hand | working height {H.work_h:.1f} mm, unchanged | no: emptied by hand |",
         f"| `scoop` | the drawer's own dustpan lip, with the drawer door as the blade that pushes things over it | front edge of the drawer, on the floor when the robot sits on its belly | part of the drawer; the door is picked up by the front left leg | {H.work_h:.1f} mm, unchanged | the leg takes and leaves the door by itself (re-checked) |",
         f"| `gripper_chassis` | fixed jaw + one finger on an MG92B, shaft down, jaws {N['open']:.0f} mm open, {N['gc_reach']:.0f} mm ahead of the mouth, on the floor | drawer header bar (this design's nose mount) | drawer out, one M3 x {k.LOCKLEN:.0f} from below into the nut in the header, drawer back in; door left off | top {N['gc_top']:.1f} mm above the floor: adds {max(0.0, N['gc_top'] - H.work_h):.1f} mm | no (screwed; lead plugged by hand) |",
         f"| `mop_chassis` | shoe with a {N['mop_area']:.0f} cm2 hook-and-loop pad in front of the mouth, face {N['mop_below']:.1f} mm below the belly | drawer header bar, in place of the gripper | the same M3 | adds 0 above; the robot walks it in the mop stance ({H.mop_h:.1f} mm overall) and cannot sit flat with it on | no |",
         f"| `gripper_leg` | the same jaw, finger and servo on a tongue plate, jaws beyond the foot | front left ankle socket (the door's dovetail) | pushed up into the socket from below, one M3 x 12 keeper along the shin, nut in the ear's slot{' (put in from the shin side before the tool goes on)' if getattr(k, 'YEC', None) else ''} | {L['gripper_leg']['top']:.1f} mm with the leg level: adds {max(0.0, L['gripper_leg']['top'] - H.work_h):.1f} | no |",
         f"| `duster` | slotted paddle {DL:.0f} mm beyond the foot for a microfibre strip or sleeve (bought) | front left ankle socket | as the leg gripper | {L['duster']['top']:.1f} mm: adds {max(0.0, L['duster']['top'] - H.work_h):.1f} | no |",
         f"| `mop_leg` | pad plate {MPL:.0f} x {MPW:.0f} mm beyond the foot, pad on the floor with the leg level | front left ankle socket | as the leg gripper | {L['mop_leg']['top']:.1f} mm: adds {max(0.0, L['mop_leg']['top'] - H.work_h):.1f} | no |", "",
         "- **The old sweeper blade is kept only because it is the drawer's door** (it shuts the basket and is what pushes things over the scoop lip). File renamed to say so. No other old tool is in this set. The tail rail on the pan stays as an empty mount.",
         "- **Scoop**: no separate part. A wider funnel was not drawn: the front hips stand on both sides of the mouth, so a funnel only gets wider than the drawer some 50 mm ahead of it, and it would lie in the door's sweep.",
         "- **Nose mount**: this design has no nose rail (the leg sweeps across the nose). The drawer's header bar is the mount: tab under it, plate on its front, one M3 and nut. One nose tool at a time; with one on, the door is taken off by hand and the mouth is partly shut, so the robot does not collect.",
         "- **Leg tools**: one at a time on the front left socket, in place of the door. The door's own fit (tongue up, held by weight and taper) holds nothing that is lifted, so these three have a keeper screw, and that is why the robot cannot change them itself. Only the door is self-changed.",
         f"- **Grippers**: finger on the stock single-arm horn in a pocket (0.30 clearance), held on the horn side only (no far pivot). Jaws: {N['open']:.1f} mm open, parallel at {GRIP}, {N['shut']:.1f} mm shut at the tip. The chassis gripper closes on a 2x4 brick lying lengthwise on the floor ahead of the nose while the robot SITS ON ITS BELLY (no joint torque needed). "
         "Leads: tied at the slotted lug on the ring's outer side; the chassis gripper's lead runs back over the lid edge into the board bay through the pan's lead notch, the leg gripper's along the thigh with the ankle lead. Lead length is not modelled.",
         f"- **Checked with solids**: each nose tool against chassis and all four legs (gripper: sitting, finger open / on a brick / shut; mop: mop stance and standing); each leg tool on the leg at ten hip angles, level and 15 mm up, against chassis, drawer and all legs: gripper_leg {cl('gripper_leg')}; duster {cl('duster')}; mop_leg {cl('mop_leg')}. "
         "Fitting from below and the keeper's driver path: free. The door's docking, sweep and swing checks were re-run with the changed drawer (see the printout).",
         f"- **Mass**: gripper_chassis {N['gc_g']:.0f} g and gripper_leg {N['gl_g']:.0f} g fitted (servo included), mop_chassis {N['mopc_g']:.0f} g, mop_leg {N['mopl_g']:.0f} g, duster {N['dust_g']:.0f} g. Both grippers on: robot {t['kg']*1000:.0f} g, knee {t['knee']:.2f} kg.cm standing in a trot = {100*t['knee']/t['stall_knee']:.0f} % of stall "
         f"({'under' if t['knee'] <= t['stall_knee'] / 2 else 'OVER'} half), {t['knee_full']:.2f} with a full drawer too; ankle {t['ankle']:.2f} kg.cm = {100*t['ankle']/t['stall_ankle']:.0f} %. Mop stance with mop_chassis: knee {m['knee']:.2f} of {m['stall_knee']/2:.2f}, ankle {m['ankle']:.2f} of {m['stall_ankle']/2:.2f} kg.cm allowed.",
         f"- **Thinnest sections** (designed, not probed): finger blade 3.0, hub roof over the horn pocket {FZ1 - FZ0 - ARM_T - 0.3:.2f}; ring rails beside the servo 1.6; 1.25 mm between each ear screw hole and the servo window (fixed by the MG92B's own ear); jaw wall 2.4 (chassis) / {k.TPT} (leg); tie lug 1.8 beside its slot; duster paddle 2.4; pad plates 2.4; tab under the header 2.8; nut slot walls 1.6 to 1.8. Every part is over 2 x 2 x 10 mm.",
         "- **Not checked / unproven**: stiffness of the header tab (one M3 carries a nose tool), of the 2.4 mm paddle and pad plates, and of a finger held on the horn only; grip force; whether the MG92B's lead reaches; the pad thickness (3 mm ASSUMED) and with it the mop heights; walking with the mop down; nothing printed.",
         f"- **Mop stance**: {H.mop_note}", ""]
    return "\n".join(o)

FASTEN = [("MG92B micro servo with its single-arm horn and horn screw", "2", "one in each gripper"),
          ("M2 x 6 pan head machine screw + M2 hex nut", "4 + 4", "gripper servo ears, from below into plain nuts on the ring"),
          ("M3 x 12 pan head machine screw + M3 hex nut", "3 + 3", "keeper of each leg tool (only one tool is on the leg at a time)"),
          ("M3 pan head machine screw (length in the Tools section) + M3 hex nut", "2 + 1", "nose tools onto the drawer header; the nut stays in the header"),
          ("hook-and-loop microfibre pad, about 3 mm", "2", "cut to the chassis shoe and to the leg pad plate"),
          ("microfibre strip or chenille sleeve", "1", "duster paddle"), ("small cable ties", "2", "gripper leads at the tie slots")]


# ---------------------------------------------------------------- picture
def project(p, cam, target, fov, size):
    cam = np.asarray(cam, float); f = np.asarray(target, float) - cam; f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r); u = np.cross(r, f)
    d = np.asarray(p, float) - cam; s = (size[0] / 2) / math.tan(math.radians(fov) / 2)
    return size[0] / 2 + s * (d @ r) / (d @ f), size[1] / 2 - s * (d @ u) / (d @ f)

class Painter:
    """Meshes solids once, renders panels with lc.shot and writes name labels with leader lines on them."""
    def __init__(self, lc, tmp, pre):
        self.lc, self.tmp, self.pre, self.files, self.cols, self.k = lc, tmp, pre, {}, {}, 0
    def key(self, name, sol, col):
        kk = f"{name}_{id(sol)}"
        if kk not in self.files:
            vs, ts = sol.val().tessellate(0.05, 0.2)
            V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
            self.files[kk] = os.path.join(self.tmp, f"{self.pre}_{len(self.files)}.ply"); self.lc.write_flat(self.files[kk], V, F); self.cols[kk] = col
            if name in ("fluff", "pad_leg", "pad_chassis"): self.lc.ROUGH[kk] = 0.6
        return kk
    def shot(self, items, target, direction, dist, fov, floor, spp, labels=(), size=(1040, 780)):
        """items: [(name, solid, 4x4 or None, colour)]; labels: [(text, 3D point, (dx, dy) of the text box in pixels)]"""
        from PIL import Image, ImageDraw
        d = np.asarray(direction, float); cam = tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
        its = [(self.key(nm, sol, col), np.eye(4) if M is None else M) for nm, sol, M, col in items]
        self.k += 1
        path = self.lc.shot(f"{self.pre}_p{self.k}.png", self.files, its, cam=cam, target=target, fov=fov, colours=self.cols, floor=floor, spp=spp, size=size)
        im = Image.open(path).convert("RGB"); dr = ImageDraw.Draw(im); fnt = self.lc.font(21, True)
        for text, p, off in labels:
            x, y = project(p, cam, target, fov, size); tx, ty = x + off[0], y + off[1]
            w = dr.textlength(text, font=fnt)
            tx = min(max(tx, w / 2 + 10), size[0] - w / 2 - 10); ty = min(max(ty, 20), size[1] - 20); bx = (tx - w / 2 - 6, ty - 15, tx + w / 2 + 6, ty + 15)
            ax = min(max(x, bx[0]), bx[2]); ay = bx[3] if y > bx[3] else bx[1] if y < bx[1] else ty
            dr.line((x, y, ax, ay), fill="#111111", width=3); dr.ellipse((x - 5, y - 5, x + 5, y + 5), fill="#111111")
            dr.rectangle(bx, fill="#fffbe6", outline="#111111", width=2); dr.text((tx - w / 2, ty - 12), text, fill="#111111", font=fnt)
        out = os.path.join(self.tmp, f"{self.pre}_l{self.k}.png"); im.save(out)
        return out

def centre(sol, M=None):
    lo, hi = bb(sol if M is None else tf(sol, M)); return (lo + hi) / 2

def render(H, T, N, out, title, sub, spp, lc, tmp, pre):
    """Six panels: basket + scoop + door at work; both grippers; chassis mop walking; leg mop; duster; every printed piece laid flat."""
    k = H.cfg; Pt = Painter(lc, tmp, pre); ZF = k.ZF
    tl = lambda names, M: [(q, T[q], M, COL[q.replace("_open", "").replace("_shut", "")]) for q in names]
    cen = lambda q, M=None: centre(T[q], M)
    panels = []
    # 1: collecting
    its, lab = H.scene_sweep()
    panels.append((Pt.shot(its, (H.XM + 25, 10, ZF + 8), (0.80, -0.36, 0.55), 0.9 * H.DIST, 24, ZF, spp, lab),
                   "basket + scoop: sitting on its belly, the front left leg wipes bricks over the lip\nBasket = the drawer, scoop = its dustpan lip. The pink blade is the drawer's door; the leg takes it by itself."))
    # 2: both grippers
    th = 12.0; M = H.tool_M(th, H.AL_P)
    its = H.scene(H.work(th, H.AL_P)) + tl(("gripper_chassis", "gc_servo", "gc_finger"), None) + [("brick", T["gc_brick"], None, COL["brick"])]
    its += tl(("gripper_leg", "gl_servo", "gl_finger_open", "keeper"), M) + [("brick2", T["gl_brick"], M, COL["brick2"])]
    lab = [("gripper_chassis", cen("gc_servo") + [0, 0, 14], (90, -215)), ("gripper_leg", cen("gl_servo", M) + [0, 0, 14], (130, -160)), ("basket", H.P_BASKET, (-230, -40))]
    panels.append((Pt.shot(its, (H.XM + 55, 35, ZF + 8), (0.80, -0.30, 0.55), 0.8 * H.DIST, 24, ZF, spp, lab),
                   f"gripper_chassis + gripper_leg: sitting on its belly, jaws {N['open']:.0f} mm open\nOne MG92B each. Chassis gripper: on the drawer header (one M3). Leg gripper: on the front left ankle socket."))
    # 3: chassis mop, walking low
    zf = k.ZB - k.MOPB
    its = H.scene(H.MOP) + tl(("mop_chassis", "pad_chassis"), None)
    lab = [("mop_chassis", cen("mop_chassis") + [8, 0, 0], (-40, -190)), ("basket", H.P_BASKET, (-240, -60))]
    panels.append((Pt.shot(its, (H.XM, 0, zf + 22), (0.84, -0.40, 0.36), 0.9 * H.DIST, 24, zf, spp, lab),
                   f"mop_chassis: walking in the mop stance, belly {k.MOPB:.0f} mm up\nShoe on the drawer header; {N['mop_area']:.0f} cm2 hook-and-loop pad pressed on the floor ahead of the nose."))
    # 4: leg mop
    th = 15.0; M = H.tool_M(th, H.AL_P)
    its = H.scene(H.work(th, H.AL_P), door="parked") + tl(("mop_leg", "pad_leg", "keeper"), M)
    lab = [("mop_leg", cen("pad_leg", M) + [0, 0, 6], (-60, -170)), ("scoop (lip) + door", H.P_LIP, (-250, 90))]
    panels.append((Pt.shot(its, (H.XM + 75, 55, ZF + 8), (0.80, -0.30, 0.55), 0.85 * H.DIST, 24, ZF, spp, lab),
                   f"mop_leg: sitting, the front left leg wipes an arc with a {MPL:.0f} x {MPW:.0f} mm pad\nOn the ankle socket in place of the door (tongue + one M3). The door stays in the mouth."))
    # 5: duster
    th = 20.0; al = H.al_lift(15.0); M = H.tool_M(th, al)
    its = H.scene(H.work(th, al), door="parked") + tl(("duster", "fluff", "keeper"), M)
    lab = [("duster", cen("fluff", M) + [0, 0, 8], (-80, -170)), ("basket", H.P_BASKET, (-240, -50))]
    panels.append((Pt.shot(its, (H.XM + 85, 65, ZF + 10), (0.80, -0.30, 0.55), 0.9 * H.DIST, 24, ZF, spp, lab),
                   f"duster: paddle {DL:.0f} mm beyond the foot, leg raised 15 mm\nYellow = bought microfibre strip or sleeve, threaded through the paddle's slots."))
    # 6: every printed piece, scaled to fit under the light
    its, lab = H.scene_flat(T)
    B = [bb(sol if M is None else tf(sol, M)) for _, sol, M, _ in its]
    lo = np.min([b[0] for b in B], axis=0); hi = np.max([b[1] for b in B], axis=0); w, dp = hi[0] - lo[0], hi[1] - lo[1]
    fov, dist = 62.0, 480.0; vis = 2 * dist * math.tan(math.radians(fov) / 2)
    sc = min(1.0, 0.92 * vis / w, 0.66 * vis / dp)
    S = np.diag([sc, sc, sc, 1.0]) @ Tr(-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, 0)
    its = [(nm, sol, S @ (np.eye(4) if M is None else M), col) for nm, sol, M, col in its]
    lab = [(t_, (S @ np.array([p[0], p[1], p[2], 1.0]))[:3], off) for t_, p, off in lab]
    panels.append((Pt.shot(its, (0, 0, 0), (0.0, -0.30, 1.0), dist, fov, 0.0, spp, lab), H.FLAT_CAP + (f" Scale {100*sc:.0f} %." if sc < 0.99 else "")))
    panels[-1:-1] = getattr(H, "extra_panels", lambda *a: [])(Pt, spp)       # a host may add panels (before the laid-flat one)
    lc.sheet(out, title, sub, panels, list(getattr(H, "extra_legend", [])) +
             [("basket = drawer (scoop = its lip)", H.C_DRAWER), ("drawer door", "#f0609a"), ("grippers", COL["gripper_leg"]), ("finger", COL["gripper_finger"]), ("mops", COL["mop_leg"]), ("pad (bought)", COL["pad_leg"]),
              ("duster", COL["duster"]), ("cloth (bought)", COL["fluff"]), ("servos", "#2b2d31")], cols=3 if len(panels) <= 6 else 4)
    print("assembly.png written", flush=True)

def flat_tools(T, x0, y0, dx):
    """The six new files laid flat in a row, with labels. Returns (items, labels)."""
    its, lab = [], []; x = x0
    for q in ("gripper_chassis", "gripper_finger", "gripper_leg", "gripper_finger", "duster", "mop_chassis", "mop_leg"):
        lo, hi = bb(T[q]); R = np.eye(4)
        if hi[2] - lo[2] > max(hi[0] - lo[0], hi[1] - lo[1]) * 1.2: R = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
        s2 = tf(T[q], R); lo, hi = bb(s2)
        if hi[0] - lo[0] > hi[1] - lo[1]: R = Rz(90) @ R; s2 = tf(T[q], R); lo, hi = bb(s2)
        M = Tr(x - lo[0], y0 - (lo[1] + hi[1]) / 2, -lo[2]) @ R
        its.append((q, T[q], M, COL[q])); lab.append((q.replace("gripper_finger", "finger"), (x + (hi[0] - lo[0]) / 2, y0, hi[2] - lo[2]), (0, 58 + 36 * (len(lab) % 2))))
        x += hi[0] - lo[0] + dx
    return its, lab
