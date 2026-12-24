"""Split-toe foot gripper CONCEPT (variant of 2026-12-22). FOR REVIEW ONLY: nothing here is fitted or ordered.

Idea: the foot itself is the gripper, and the robot walks on it. The rubber foot tip is split into two toes that
pivot on M3 pins 30 mm apart, low on a keel under the shin. The outer toe is a two-prong fork, the inner toe is one
prong that lies between them, so closed they interleave into ONE rounded rocker foot (radius 24 mm).
One micro servo (MG90S size) is built into a replacement lower shin (a "pod" that takes the place of the baseline's
square column). A V-shaped yoke on its shaft pushes one short link to a crank on each toe.

Load path when walking (the hard part):
  1. Closed, every prong lies flat against the underside of the keel. The floor pushes the prong up into the keel:
     pure compression through 8 mm of toe, directly above the contact patch. Pins and links carry nothing.
  2. The pivots are outboard of the contact patch, so the floor force turns each toe in the CLOSING direction.
  3. Closed is also the dead centre of both toggles (yoke arm and link in one line). A force that tries to open a toe
     (side scuff, landing on an edge outside a pivot) goes down the link into the servo's shaft bearing as a radial
     load, not into its gears. The yoke parks 3 deg past centre against a stop post, so the servo can be unpowered.

Why the servo is in the lower shin and not on the tool rail: the yoke has to sit on the centre line between the two
toe pivots, and the brief wants the rail left free. Price: with a toe pivot on each side of the shin, nothing can
slide up the baseline rail on the OUTER face any more, so the rail (same dovetail, same M3 lock) moves to the pod's
side face (-y), where the way up from below is clear. The linkage is on the opposite face (+y).

Printed parts: shin (replaces the baseline foot piece, rail included), outer toe, inner toe, yoke, two links.
Rubber: sole and grip pads on both toes (drawn as bonded pads, placeholder for a TPU print or a dip).

Frames. Parts are built in the FOOT frame: u = x outward, y along the body, w = up, origin on the floor under the
ankle with the foot standing. Leg frame = foot frame + (XA, 0, FLOOR) of chassis_concept.py.
Angles in the u-w plane are counter-clockwise seen from -y (u to the right, w up).
All servo sizes are as assumed/measured in chassis_concept.py and leg_gripper_concept.py; nothing new is measured.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python gripper_split_toe.py [spp] [check]
  -> gripper_split_toe.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, yc, zc, xc, lc
TMP = lc.TMP
G = (cc.XA, 0.0, cc.FLOOR)           # foot frame -> leg frame

# ---- micro servo, MG92B as measured (MG90S is the same size class); same numbers as leg_gripper_concept.py ----
mL, mW, mH = 22.5, 12.0, 25.0        # length, width, bottom to the flat case top
mEO, mET, mED = 4.25, 2.0, 2.5       # ear overhang past each end, ear thickness, ear below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear hole spacing
MICRO_G = 13.4
TORQUE = 2.0 * 9.81 * 10.0           # 2 kg.cm in N.mm
# ---- toes ----
E, HP = 15.0, 12.0                   # toe pivots at u = +-E, this high above the floor
RS, TR = 24.0, 1.3                   # rocker radius of the closed foot (centre at u = 0, w = RS); rubber thickness
KU, KT = 8.0, 11.5                   # keel plate: underside (the stop the toes close against) and top
TW, MP, SP = 8.0, 3.6, 3.9           # toe half width; half width of the middle prong; inner edge of the side prongs
TIP, BR, KE = 7.0, 7.5, 11.2         # prongs reach this far past the centre; bridges start here; keel plate half length
EAR_R = 3.4
# ---- servo and pod ----
ZS = 21.5                            # servo shaft height (shaft along +y, on the centre line u = 0)
YT = 9.6                             # case top (the face the shaft comes out of)
PW = mW / 2 + 0.3 + 3.0              # pod half width
PYB, PYF = YT - mH - 0.3 - 3.5, 7.7  # pod back face (carries the rail) and front face
PT = 44.0                            # pod top; the taper to the sleeve starts here
SLV0, SLV1 = cc.SZ0 - cc.FLOOR, cc.SZ1 - cc.FLOOR    # the baseline sleeve round the foot servo
RW0, RW1 = cc.RZ0 - cc.FLOOR, cc.RZ1 - cc.FLOOR      # rail, same heights as the baseline
# ---- linkage (found by a search over crank angle, crank and arm length; see the check print) ----
CR_Y, LK_Y, YK_Y = (YT + 0.6, YT + 4.0), (YT + 4.3, YT + 6.8), (YT + 7.1, YT + 9.6)   # planes: cranks, links, yoke
RC, RH = 7.0, 7.0                    # crank radius on each toe, arm radius on the yoke
BETA_O, BETA_I = 55.0, 175.0         # direction of each crank pin from its pivot, toes closed
SENSE = -1.0                         # the yoke turns clockwise to open
PARK = 3.0                           # parked this far past dead centre, against the stop post
PHI_OPEN = 88.0                      # toe angle used as "fully open"
LOAD = 0.55 * 9.81                   # walking load on one foot in a trot, N
# ---- sample objects ----
BRICK = (16.0, 32.0, 9.6)            # 2 x 4 Lego brick lying flat: across the pinch, along the pivots, height
CAPS = (22.0, 31.0, 24.0)            # earbud-sized capsule
QUARTER = (24.26, 1.75)              # US quarter lying flat
SOCK = 45.0                          # sock ball, as a sphere

def rot_ccw(s, cu, cw, ang):
    return s.rotate((cu, 0, cw), (cu, 1, cw), -ang)

def prism(pts, y0, y1):              # polygon in (u, w), extruded from y0 to y1
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def rocker(y0, y1, r=RS):
    return yc(0, RS, r, y0, y1)

# ---------------------------------------------------------------- linkage, in the u-w plane
S = np.array([0.0, ZS])
P_O, P_I = np.array([E, HP]), np.array([-E, HP])

def _rot(v, deg):
    a = math.radians(deg)
    return np.array([math.cos(a) * v[0] - math.sin(a) * v[1], math.sin(a) * v[0] + math.cos(a) * v[1]])

class Toe:
    """One toe's four-bar: pivot P, crank pin C, link to the yoke arm tip H, yoke shaft S. Dead centre at theta = 0."""
    def __init__(self, P, so, beta):
        self.P, self.so = P, so
        self.C0 = P + RC * np.array([math.cos(math.radians(beta)), math.sin(math.radians(beta))])
        d = self.C0 - S
        self.arm0 = math.degrees(math.atan2(d[1], d[0]))
        self.L = math.hypot(*d) - RH
        th, ph = [0.0], [0.0]
        for sgn in (1.0, -1.0):      # walk away from dead centre: opening side to 135 deg, parked side to -8 deg
            psi0 = psi = math.atan2(self.C0[1] - P[1], self.C0[0] - P[0])
            k = 0
            while (k < 540 and sgn > 0) or (k < 32 and sgn < 0):
                k += 1
                H = self.H(sgn * k * 0.25)
                D = H - P
                dist = math.hypot(*D)
                cv = (RC * RC + dist * dist - self.L ** 2) / (2 * RC * dist)
                if abs(cv) > 1:
                    break
                near = lambda c: psi + ((c - psi + math.pi) % (2 * math.pi) - math.pi)
                c1, c2 = near(math.atan2(D[1], D[0]) + math.acos(cv)), near(math.atan2(D[1], D[0]) - math.acos(cv))
                if k == 1:           # leaving dead centre the toe can only open
                    new = min([c for c in (c1, c2) if so * (c - psi) > 0], key=lambda c: abs(c - psi))
                else:
                    new = c1 if abs(c1 - psi) < abs(c2 - psi) else c2
                if abs(new - psi) > math.radians(2.0):
                    break
                psi = new
                th.append(sgn * k * 0.25)
                ph.append(so * math.degrees(psi - psi0))
        o = np.argsort(th)
        self.th, self.ph = np.array(th)[o], np.array(ph)[o]

    def H(self, theta):              # yoke arm tip
        a = math.radians(self.arm0 + SENSE * theta)
        return S + RH * np.array([math.cos(a), math.sin(a)])

    def phi(self, theta):            # toe opening angle
        return float(np.interp(theta, self.th, self.ph))

    def C(self, theta):
        return self.P + _rot(self.C0 - self.P, self.so * self.phi(theta))

    def tip(self, theta):            # the gripping corner of the prong tip
        rel = np.array([-self.so * (TIP + E), KU - HP])
        return self.P + _rot(rel, self.so * self.phi(theta))

    def trans(self, theta):          # angle between link and crank at the crank pin
        C, H = self.C(theta), self.H(theta)
        v1, v2 = (H - C) / self.L, (self.P - C) / RC
        return math.degrees(math.acos(max(-1.0, min(1.0, float(v1 @ v2)))))

    def shaft_gap(self, theta):      # link centre line to the yoke shaft axis
        A, B = self.H(theta), self.C(theta)
        t = max(0.0, min(1.0, float((S - A) @ (B - A)) / float((B - A) @ (B - A))))
        return math.hypot(*(S - (A + t * (B - A))))

TO, TI = Toe(P_O, 1.0, BETA_O), Toe(P_I, -1.0, BETA_I)

def gap(theta):
    return TO.tip(theta)[0] - TI.tip(theta)[0]

def theta_for(f, target, lo, hi):    # bisection, f rising with theta
    for _ in range(50):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if f(mid) < target else (lo, mid)
    return (lo + hi) / 2

TH_OPEN = theta_for(lambda t: min(TO.phi(t), TI.phi(t)), PHI_OPEN, 10.0, min(TO.th[-1], TI.th[-1]))

def pinch(theta):
    """Force on the object from each toe for the servo's rated torque, by virtual work: T dtheta = F d(gap)."""
    dg = (gap(theta + 0.5) - gap(theta - 0.5)) / math.radians(1.0)       # mm per radian of yoke
    return TORQUE / dg, dg

# ---------------------------------------------------------------- parts (foot frame, toes closed unless told)
def micro():
    s = box(-mW / 2, mW / 2, YT - mH, YT, ZS - mOFF, ZS - mOFF + mL)
    s = s.union(box(-mW / 2, mW / 2, YT - mED - mET, YT - mED, ZS - mOFF - mEO, ZS - mOFF + mL + mEO))
    return s.union(yc(0, ZS, 5.9, YT, YT + 4.0)).union(yc(0, ZS, 2.4, YT, YT + 9.0))

def dovetail_y(y0, u, w0, w1):       # the baseline tool rail, standing on a face at y = y0 and growing towards -y
    pts = [(u - cc.RAIL_R / 2, y0), (u - cc.RAIL_F / 2, y0 - cc.RAIL_D), (u + cc.RAIL_F / 2, y0 - cc.RAIL_D), (u + cc.RAIL_R / 2, y0)]
    return cq.Workplane("XY").polyline(pts).close().extrude(w1 - w0).translate((0, 0, w0))

def rail():
    return dovetail_y(PYB, 0, RW0, RW1).cut(yc(0, (RW0 + RW1) / 2, 1.7, PYB - cc.RAIL_D - 1, PYB + 1))

def stop_w():                        # underside of the stop post: the outer yoke arm's tip boss touches it when parked
    return TO.H(-PARK)[1] + 2.6

def shin():
    wx, wy = cc.W / 2 + cc.c + 3.0, cc.HY + cc.c + 3.0
    s = rbox(-wx, wx, -wy, wy, SLV0, SLV1, 3.0)                              # sleeve round the foot servo, as the baseline
    pod = rbox(-PW, PW, PYB, PYF, KT, PT, 2.0)
    taper = (cq.Workplane("XY").workplane(offset=PT).center(0, (PYB + PYF) / 2).rect(2 * PW, PYF - PYB)
             .workplane(offset=SLV0 - PT).center(0, -(PYB + PYF) / 2).rect(2 * wx, 2 * wy).loft())
    s = s.union(taper).union(pod).union(box(-KE, KE, -TW, PYF, KU, KT))     # keel plate: the toes close against its underside
    for sg in (1.0, -1.0):                                                 # a lug for each toe pivot, between the toe's two ears
        u0, u1 = sorted((sg * (PW - 0.5), sg * E))
        s = s.union(box(u0, u1, -MP, MP, KU, HP + EAR_R)).union(yc(sg * E, HP, EAR_R, -MP, MP))
    sw = stop_w()
    s = s.union(box(PW - 2.9, PW, PYF - 1, YK_Y[1], sw, sw + 3.5))           # stop post for the parked yoke
    s = s.cut(box(-cc.W / 2 - cc.c, cc.W / 2 + cc.c, -cc.HY - cc.c, cc.HY + cc.c, SLV0 + 3.0, SLV1 + 1))
    for z in (cc.ZA - 18.0 - cc.FLOOR, cc.ZA - 30.0 - cc.FLOOR):           # ASSUMED: screws into the foot servo's case
        s = s.cut(xc(0, z, 1.15, -wx - 1, wx + 1))
    b0, b1 = ZS - mOFF, ZS - mOFF + mL
    s = s.cut(box(-mW / 2 - 0.3, mW / 2 + 0.3, YT - mH - 0.3, PYF + 1, b0 - 0.3, b1 + 0.3))               # micro servo body, slides in from +y
    s = s.cut(box(-mW / 2 - 0.3, mW / 2 + 0.3, YT - mED - mET - 0.2, PYF + 1, b0 - mEO - 0.3, b1 + mEO + 0.3))   # its ears seat on two tabs
    zm = (b0 + b1) / 2
    for z, z0, z1 in ((zm - mHOLE / 2, KT + 0.1, b0 - 0.4), (zm + mHOLE / 2, b1 + 0.4, PT - 0.1)):           # ear screws: M2 + captive nut
        s = s.cut(yc(0, z, 1.15, 0.0, PYF)).cut(box(-2.4, PW + 1, 1.0, 2.8, z - 2.4, z + 2.4))
    zl = (RW0 + RW1) / 2                                                   # rail lock: M3 from the tool, nut dropped in from the servo bay
    s = s.cut(yc(0, zl, 1.7, PYB - 1, YT - mH)).cut(box(-2.9, 2.9, YT - mH - 0.3 - 2.6, YT - mH, zl - 2.9, zl + 2.9))
    s = s.cut(box(-PW - 1, -1.0, YT - mH + 0.5, YT - mH + 4.5, b0 - 3.4, b0))  # PLACEHOLDER: channel for the micro servo's lead
    for sg in (1.0, -1.0):
        s = s.cut(yc(sg * E, HP, 1.6, -MP - 1, MP + 1))
    return s

def _side(sg, y0, y1, u_in):
    """Side plate of a toe on the pivot at u = sg * E: sole to the keel underside, from u_in out to the pivot, with the ear."""
    a, b = sorted((u_in, sg * E))
    p = box(a, b, y0, y1, -1.0, KU).intersect(rocker(y0, y1))
    heel = box(sg * E - EAR_R, sg * E + EAR_R, y0, y1, 4.0, HP).intersect(rocker(y0, y1))
    return p.union(heel).union(yc(sg * E, HP, EAR_R, y0, y1))

def _nail(sg, y0, y1):               # wedge cut under a prong tip (tip at u = -sg * TIP): the gripping corner becomes the lowest point
    t = -sg * TIP
    pts = [(t - sg * 0.01, KU - 0.6), (t + sg * 3.4, -0.05), (t + sg * 3.4, -1.5), (t - sg * 1.0, -1.5), (t - sg * 1.0, KU - 0.6)]
    return prism(pts, y0, y1)

def _crank(sg, beta):                # crank on the +y end of a toe: spacer on the pin, then a plate out to the crank pin
    P = (sg * E, HP)
    plate = box(0, RC, CR_Y[0], CR_Y[1], -2.5, 2.5).union(yc(0, 0, EAR_R, CR_Y[0], CR_Y[1])).union(yc(RC, 0, 2.6, CR_Y[0], CR_Y[1]))
    plate = plate.cut(yc(RC, 0, 1.1, CR_Y[0] - 1, CR_Y[1] + 1))
    return yc(P[0], P[1], EAR_R, TW, CR_Y[0]).union(rot_ccw(plate, 0, 0, beta).translate((P[0], 0, P[1])))

def toe(which):
    """(nylon core with its crank, rubber) of the 'o'uter or 'i'nner toe, closed."""
    sg = 1.0 if which == "o" else -1.0
    if which == "o":                 # a fork: two side prongs that reach past the centre, joined by a bridge near the pivot
        full = _side(sg, SP, TW, -TIP).union(_side(sg, -TW, -SP, -TIP)).union(box(BR, KE, -SP, SP, -1.0, KU).intersect(rocker(-SP, SP)))
        full = full.cut(_nail(sg, SP - 1, TW + 1)).cut(_nail(sg, -TW - 1, -SP + 1))
        pads = box(-TIP, 5.0, SP, TW, KU - 1.0, KU).union(box(-TIP, 5.0, -TW, -SP, KU - 1.0, KU)).union(box(-TIP, -TIP + 2.0, -TW, TW, -1.0, KU))
    else:                            # two short side plates, a bridge, and one middle prong that reaches past the centre
        full = _side(sg, SP, TW, -BR).union(_side(sg, -TW, -SP, -BR)).union(box(-KE, -BR, -SP, SP, -1.0, KU).intersect(rocker(-SP, SP)))
        full = full.union(box(-KE, TIP, -MP, MP, -1.0, KU).intersect(rocker(-MP, MP))).cut(_nail(sg, -MP - 1, MP + 1))
        pads = box(-5.0, TIP, -MP, MP, KU - 1.0, KU).union(box(TIP - 2.0, TIP, -MP, MP, -1.0, KU))
    rubber = full.cut(rocker(-TW - 1, TW + 1, RS - TR)).union(pads.intersect(full))          # sole band, heel pads, grip pad and fingertip
    core = full.cut(rubber).union(_crank(sg, BETA_O if which == "o" else BETA_I))
    core = core.cut(yc(sg * E, HP, 1.6, -TW - 1, CR_Y[1] + 1))
    return core, rubber

def turn_toe(s, which, phi):         # open a toe by phi degrees about its pivot
    return rot_ccw(s, E, HP, phi) if which == "o" else rot_ccw(s, -E, HP, -phi)

def yoke(theta=0.0):
    y0, y1 = YK_Y
    k = yc(0, ZS, 4.6, y0, y1)
    for t in (TO, TI):
        arm = box(0, RH, y0, y1, -2.5, 2.5).union(yc(RH, 0, 2.6, y0, y1)).cut(yc(RH, 0, 1.1, y0 - 1, y1 + 1))
        k = k.union(rot_ccw(arm, 0, 0, t.arm0).translate((0, 0, ZS)))
    k = k.cut(yc(0, ZS, 2.5, y0 - 1, YT + 9.1)).cut(yc(0, ZS, 1.0, y0, y1 + 1))    # PLACEHOLDER: bore for the spline; really it clamps the stock horn
    return rot_ccw(k, 0, ZS, SENSE * theta)

def link(H, C):
    y0, y1 = LK_Y
    n = math.hypot(C[0] - H[0], C[1] - H[1])
    k = box(0, n, y0, y1, -2.5, 2.5).union(yc(0, 0, 2.5, y0, y1)).union(yc(n, 0, 2.5, y0, y1))
    k = k.cut(yc(0, 0, 1.1, y0 - 1, y1 + 1)).cut(yc(n, 0, 1.1, y0 - 1, y1 + 1))
    return rot_ccw(k, 0, 0, math.degrees(math.atan2(C[1] - H[1], C[0] - H[0]))).translate((H[0], 0, H[1]))

def pins(theta):
    """Steel, for the picture and the clash check: two M3 pivot screws (nut sunk in the crank), four M2 link screws."""
    p = None
    for sg in (1.0, -1.0):
        q = yc(sg * E, HP, 1.5, -TW, CR_Y[1]).union(yc(sg * E, HP, 2.8, -TW - 2.0, -TW))
        p = q if p is None else p.union(q)
    for t in (TO, TI):
        C, H = t.C(theta), t.H(theta)
        p = p.union(yc(C[0], C[1], 1.0, CR_Y[0], LK_Y[1])).union(yc(C[0], C[1], 1.9, CR_Y[0] - 1.2, CR_Y[0]))      # head on the crank's inner face
        p = p.union(yc(H[0], H[1], 1.0, LK_Y[0], YK_Y[1])).union(yc(H[0], H[1], 1.9, YK_Y[1], YK_Y[1] + 1.2))      # head outside the yoke
    return p

def brick(uc, wb):
    return box(uc - BRICK[0] / 2, uc + BRICK[0] / 2, -BRICK[1] / 2, BRICK[1] / 2, wb, wb + BRICK[2])

def capsule(uc, wb):
    return box(uc - CAPS[0] / 2, uc + CAPS[0] / 2, -CAPS[1] / 2, CAPS[1] / 2, wb, wb + CAPS[2]).edges().fillet(8.0)

def quarter(uc, wb):
    return zc(uc, 0, QUARTER[0] / 2, wb, wb + QUARTER[1])

def sock(uc, wb):
    return cq.Workplane("XY").sphere(SOCK / 2).translate((uc, 0, wb + SOCK / 2))

# ---------------------------------------------------------------- poses and checks
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def gvol(s):
    return s.val().Volume() / 1000.0

class Pose:
    def __init__(self, theta, base):
        self.theta = theta
        self.s = dict(yoke=yoke(theta), link_o=link(TO.H(theta), TO.C(theta)), link_i=link(TI.H(theta), TI.C(theta)), pins=pins(theta))
        for w, t in (("o", TO), ("i", TI)):
            self.s[f"toe_{w}"] = turn_toe(base[f"toe_{w}"], w, t.phi(theta))
            self.s[f"rub_{w}"] = turn_toe(base[f"rub_{w}"], w, t.phi(theta))

    def low(self):                   # lowest point of the toes, foot frame
        return min(self.s[n].val().BoundingBox().zmin for n in ("toe_o", "toe_i", "rub_o", "rub_i"))

    def clashes(self, fixed, extra=None):
        s, bad = self.s, []
        to, ti = s["toe_o"].union(s["rub_o"]), s["toe_i"].union(s["rub_i"])
        mv = dict(toe_o=to, toe_i=ti, yoke=s["yoke"], link_o=s["link_o"], link_i=s["link_i"], pins=s["pins"])
        skip = ({"pins", "toe_o"}, {"pins", "toe_i"}, {"pins", "yoke"}, {"pins", "link_o"}, {"pins", "link_i"})
        names = list(mv)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                if {a, b} not in skip and vol(mv[a], mv[b]) > 0.3:
                    bad.append((a, b, round(vol(mv[a], mv[b]), 1)))
            for b, f in fixed.items():
                if (a, b) == ("pins", "shin"):
                    continue         # the pivot screws run through the shin's lugs
                if vol(mv[a], f) > 0.3:
                    bad.append((a, b, round(vol(mv[a], f), 1)))
            if extra is not None and a != "pins" and vol(mv[a], extra) > 0.3:
                bad.append((a, "object", round(vol(mv[a], extra), 1)))
        return bad

def hold(width):
    """Yoke angle at which the two gripping corners are `width` apart, where the object then sits, and the corners' height."""
    th = theta_for(gap, width, 2.0, TH_OPEN)
    a, b = TO.tip(th), TI.tip(th)
    return th, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, abs(a[1] - b[1])

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    assert rot_ccw(box(1, 2, -1, 1, -0.1, 0.1), 0, 0, 90).val().BoundingBox().zmax > 1.9      # counter-clockwise really is u towards w
    co, ro = toe("o")
    ci, ri = toe("i")
    base = dict(toe_o=co, rub_o=ro, toe_i=ci, rub_i=ri)
    fixed = dict(shin=shin().union(rail()), micro=micro(), foot_servo=cc.servo_side(cc.XA, cc.ZA).translate((-G[0], 0, -G[2])))
    # --- linkage
    print(f"linkage: yoke shaft ({S[0]:.1f}, {S[1]:.1f}), toe pivots (+-{E:.0f}, {HP:.0f}); crank {RC:.0f} and yoke arm {RH:.0f} mm on both toes; "
          f"links {TO.L:.1f} (outer) and {TI.L:.1f} (inner) mm; yoke arms {abs(TO.arm0 - TI.arm0) % 360:.0f} deg apart")
    print("  yoke deg -> toe opening deg (outer / inner), link-to-crank angle, link centre line to the shaft axis:")
    mism, tr, sg_ = 0.0, [], []
    for th in np.arange(0, TH_OPEN + 0.01, 1.0):
        mism = max(mism, abs(TO.phi(th) - TI.phi(th)))
        if th >= 3:
            tr += [TO.trans(th), TI.trans(th)]
        sg_ += [TO.shaft_gap(th), TI.shaft_gap(th)]
    for th in (-PARK, 0, 5, 15, 30, 50, 70, 90, TH_OPEN):
        print(f"    {th:6.1f} -> {TO.phi(th):5.1f} / {TI.phi(th):5.1f}   {TO.trans(th):4.0f} / {TI.trans(th):4.0f}   {TO.shaft_gap(th):4.1f} / {TI.shaft_gap(th):4.1f}")
    print(f"  fully open at yoke {TH_OPEN:.0f} deg (servo travel used {TH_OPEN + PARK:.0f} of about 180); the two toes differ by at most {mism:.1f} deg on the way; "
          f"link-to-crank angle {min(tr):.0f} to {max(tr):.0f} deg; links stay {min(sg_):.1f} mm or more from the shaft axis")
    # --- poses
    closed, opened = Pose(-PARK, base), Pose(TH_OPEN, base)
    gmax = gap(TH_OPEN)
    print(f"toe opening: gripping corners {gmax:.1f} mm apart fully open, {gap(-PARK):.1f} mm when parked (prongs interleaved); "
          f"prong tip {math.hypot(TIP + E, KU - HP):.1f} mm from its pivot")
    print(f"  the open toes hang {-opened.low():.1f} mm below the sole line, so the leg lifts the foot at least that much before it opens them")
    # --- objects
    objs = {}
    for name, width, height, up, make in (("brick", BRICK[0], BRICK[2], 3.0, brick), ("capsule", CAPS[0], CAPS[2], None, capsule), ("quarter", QUARTER[0], QUARTER[1], 0.9, quarter)):
        th, uc, wt, dw = hold(width)
        wb = wt - up if up is not None else KU - 0.2 - height             # object base, foot frame: the capsule goes up against the keel
        pose = Pose(th, base)
        ob = make(uc, wb)
        F, dg = pinch(th)
        bad = pose.clashes(fixed, ob)
        objs[name] = dict(th=th, uc=uc, wb=wb, pose=pose, ob=ob, F=F)
        print(f"{name}: held at yoke {th:.1f} deg (toes {TO.phi(th):.0f} / {TI.phi(th):.0f} deg), corners {wt - wb:.1f} mm above its base, object {uc:+.1f} mm off the foot centre, "
              f"its top {KU - wb - height:.1f} mm under the keel, lowest point of the toes {pose.low() - wb:.1f} mm above its base")
        print(f"   pinch: {TORQUE:.0f} N.mm / ({dg:.1f} mm of closing per radian of yoke) = {F:.1f} N = {F / 9.81 * 1000:.0f} g per side, before friction in six pin joints")
        print(f"   clashes holding it: {bad if bad else 'none (the corners just touch its sides)'}")
    sock_ok = gmax >= SOCK
    lean = math.degrees(math.asin(min(1.0, (SOCK / 2 - E) / math.hypot(TIP + E, KU - HP))))
    print(f"sock ball {SOCK:.0f} mm: {'fits' if sock_ok else 'does NOT fit'}: the corners open to {gmax:.1f} mm. The pivots are only {2 * E:.0f} mm apart, so toes long enough "
          f"would still lean out about {lean:.0f} deg at its widest line and squeeze it downwards. Pinching a fold of sock is plausible but not checked.")
    # --- load path
    print(f"standing on the closed toes ({LOAD:.1f} N per foot in a trot):")
    print(f"  floor load goes prong -> keel underside in compression; closing moment on each toe about {LOAD / 2 * E:.0f} N.mm (half the load x {E:.0f} mm), held by the keel, not by the links")
    print(f"  a side scuff at the centre of the sole cannot open a toe below a friction coefficient of {E / HP:.2f} (pivot {E:.0f} mm out, {HP:.0f} mm up)")
    m_open = 1.0 * LOAD * HP
    for dth in (0.5, 3.0):
        r = max((TO.phi(dth) - TO.phi(dth - 0.25)) / 0.25, (TI.phi(dth) - TI.phi(dth - 0.25)) / 0.25)
        print(f"  worst case, whole load on one heel with friction 1.0 pulling it open: {m_open:.0f} N.mm on the toe. Yoke {dth:.1f} deg short of dead centre: "
              f"toe turns {r:.3f} deg per yoke deg, servo feels {m_open * r:.1f} N.mm = {100 * m_open * r / TORQUE:.1f} % of its {TORQUE:.0f} N.mm")
    print(f"  parked {PARK:.0f} deg PAST dead centre the same moment pushes the yoke onto its stop post: servo torque 0, it can be unpowered; "
          f"toes are then {max(TO.phi(-PARK), TI.phi(-PARK)):.2f} deg (= {math.radians(max(TO.phi(-PARK), TI.phi(-PARK))) * (TIP + E):.2f} mm at the tip) off the keel")
    print(f"foot as a foot: rubber sole {2 * (E + EAR_R):.0f} x {2 * TW:.0f} mm, a rocker of radius {RS:.0f} mm across the toes (baseline ball: radius 8.5), line contact {2 * TW:.0f} mm wide;")
    print(f"  it rolls on rubber up to {math.degrees(math.asin((E + EAR_R) / RS)):.0f} deg of shin tilt; the contact point moves {RS * math.sin(math.radians(20)):.0f} mm at 20 deg (baseline {8.5 * math.sin(math.radians(20)):.0f} mm);")
    cb = TI.C0 - np.array([0.0, RS])                                       # the inner crank's end sticks out of the rocker circle
    tilt = math.degrees(math.atan2(abs(cb[0]), -cb[1]) - math.acos(min(1.0, (RS - 2.6) / math.hypot(*cb))))
    print(f"  the inner toe's crank end (beside the sole, {TI.C0[1] - 2.6:.0f} mm up) touches the floor if the shin leans in more than {tilt:.0f} deg;")
    print(f"  an edge under the sole between the pivots pushes that toe shut against the keel; right under a heel it loads the M3 pin with no moment; "
          f"on the last {EAR_R:.1f} mm outside a pivot it opens the toe with at most {LOAD * EAR_R:.0f} N.mm, which the toggle takes")
    # --- clashes through the travel
    bad = []
    for a, b in (("shin", "micro"), ("shin", "foot_servo"), ("micro", "foot_servo")):
        if vol(fixed[a], fixed[b]) > 0.3:
            bad.append((a, b, round(vol(fixed[a], fixed[b]), 1)))
    steps = [-PARK] + list(np.arange(0.0, TH_OPEN, 7.0)) + [TH_OPEN]
    for th in steps:
        bad += [(f"yoke {th:.0f} deg",) + x for x in Pose(th, base).clashes(fixed)]
    print(f"clashes, yoke from parked to fully open in {len(steps)} steps (toes, yoke, links, screws, shin, both servos):", bad if bad else "none")
    over = Pose(-PARK - 2.0, base).s["yoke"]
    print(f"  stop post: yoke 2 deg beyond park overlaps it by {vol(over, fixed['shin']):.1f} mm3 (so it does stop there)")
    lane = box(-10, 10, PYB - 8.2, PYB - 0.2, -30, RW1)                     # the path of a 20 mm wide tool sliding up the rail from below
    lane_hit = sum(vol(lane, p.s[n]) for p in (closed, opened) for n in ("toe_o", "toe_i", "rub_o", "rub_i", "yoke", "link_o", "link_i")) + vol(lane, fixed["micro"])
    print(f"tool rail: baseline dovetail and M3 lock, moved from the outer face to the pod's -y face; a 20 mm wide tool's way up from below is "
          f"{'clear' if lane_hit < 0.1 else 'BLOCKED'} with the toes closed or open; the baseline position on the outer face is blocked by the outer toe's pivot")
    # --- size and weight
    grams = {n: gvol(s) * 1.01 for n, s in (("shin + rail", fixed["shin"]), ("outer toe", co), ("inner toe", ci), ("yoke", closed.s["yoke"]),
                                            ("outer link", closed.s["link_o"]), ("inner link", closed.s["link_i"]))}
    rub = (gvol(ro) + gvol(ri)) * 1.2
    for n, g in grams.items():
        print(f"  {n:11s} {g:5.1f} g nylon")
    SCREWS = 6.0                                                           # ESTIMATE: 2 x M3x22 + nut, 4 x M2x8 + nut, 2 x M2x8 + nut for the ears, rail nut
    base_g = (gvol(cc.shin()) + gvol(cc.rail_shin())) * 1.01 + gvol(cc.boot()) * 1.2
    total = sum(grams.values()) + rub + MICRO_G + SCREWS
    print(f"  printed parts {sum(grams.values()):.1f} g (6 parts: 5 new, the shin replaces the baseline one); rubber pads {rub:.1f} g; micro servo {MICRO_G} g; screws about {SCREWS:.0f} g")
    print(f"  this foot {total:.0f} g against {base_g:.0f} g for the baseline foot piece, rail and rubber tip: {total - base_g:.0f} g added to the leg. 1 servo.")
    allb = None
    for s in list(closed.s.values()) + [fixed["micro"]]:
        bb = s.val().BoundingBox()
        lo, hi = np.array([bb.xmin, bb.ymin, bb.zmin]), np.array([bb.xmax, bb.ymax, bb.zmax])
        allb = (lo, hi) if allb is None else (np.minimum(allb[0], lo), np.maximum(allb[1], hi))
    lo, hi = allb
    print(f"  size: closed foot with its linkage {hi[0] - lo[0]:.0f} (across the toes) x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm high; servo pod {2 * PW:.0f} x {PYF - PYB:.0f} mm "
          f"(+{cc.RAIL_D:.0f} rail) under a {2 * (cc.W / 2 + cc.c + 3):.0f} x {2 * (cc.HY + cc.c + 3):.0f} mm sleeve; linkage reaches y = {hi[1]:.1f}, sleeve face {cc.HY + cc.c + 3:.1f}; leg length unchanged")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- STEP and picture
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, sol in (("shin", fixed["shin"]), ("toe_outer", co), ("toe_inner", ci), ("toe_outer_rubber", ro), ("toe_inner_rubber", ri), ("yoke", yoke(0.0)),
                   ("link_outer", link((0, 0), (TO.L, 0))), ("link_inner", link((0, 0), (TI.L, 0)))):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"gripper_split_toe_{n}.step"))
    files = {}

    def mesh(name, sol):
        vs, ts = sol.val().tessellate(0.03, 0.15)
        files[name] = os.path.join(TMP, f"st_{name}.ply")
        lc.write_flat(files[name], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    held = objs["brick"]
    mesh("shin2", shin())
    mesh("rail2", rail())
    mesh("micro", fixed["micro"])
    MOVING = ("toe_o", "rub_o", "toe_i", "rub_i", "yoke", "link_o", "link_i", "pins")
    for tag, pose in (("closed", closed), ("open", opened), ("hold", held["pose"])):
        for n in MOVING:
            mesh(f"{n}_{tag}", pose.s[n])
    mesh("brick", brick(0, 0))
    mesh("capsule", capsule(0, 0))
    mesh("quarter", quarter(0, 0))
    mesh("sock", sock(0, 0))
    legsol = dict(hip=cc.servo_hip(), knee=cc.servo_side(cc.COXA, cc.KZ), foot=cc.servo_side(cc.XA, cc.ZA), coxa=cc.coxa(), link=cc.link())
    legsol["horn_hip"], legsol["horn_knee"], legsol["horn_foot"] = cc.horns()
    for n, sol in legsol.items():
        mesh(n, sol)
    TOE_C, LINK_C, RED = "#e9e4d8", "#d6577f", "#c8372d"
    COL_ = dict(cc.COLOURS, shin2=cc.COLOURS["shin"], rail2=cc.COLOURS["rail_shin"], micro="#2f5fc0", brick=RED, capsule=RED, quarter=RED, sock=RED)
    for tag in ("closed", "open", "hold"):
        COL_.update({f"toe_o_{tag}": TOE_C, f"toe_i_{tag}": TOE_C, f"rub_o_{tag}": "#141416", f"rub_i_{tag}": "#141416", f"yoke_{tag}": LINK_C,
                     f"link_o_{tag}": LINK_C, f"link_i_{tag}": LINK_C, f"pins_{tag}": "#c4c7cb"})
        lc.ROUGH.update({f"rub_o_{tag}": 0.5, f"rub_i_{tag}": 0.5, f"pins_{tag}": 0.15})
    lc.ROUGH.update(brick=0.18, capsule=0.18, quarter=0.18, sock=0.6)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

    def foot(tag, lift=0.0, with_leg=True):
        g = (G[0], G[1], G[2] + lift)
        it = [(n, g) for n in ("shin2", "rail2", "micro")] + [(f"{n}_{tag}", g) for n in MOVING]
        return it + ([("foot", (0, 0, lift)), ("horn_foot", (0, 0, lift))] if with_leg else [])

    def on_floor(name, u, y, dz=0.0):
        return (name, (G[0] + u, y, G[2] + dz))
    WHOLE = [(n, None) for n in ("hip", "horn_hip", "coxa", "knee", "horn_knee", "link")]
    t = (60, 0, -8)
    p1 = lc.shot("st_1.png", files, WHOLE + foot("closed"), cam=at(t, (0.50, -0.78, 0.30), 520), target=t, fov=24, colours=COL_, floor=cc.FLOOR, spp=spp)
    view = (0.30, 0.90, 0.30)
    lift2 = -opened.low() + 0.5                                             # open toes lowered round the brick, tips just off the floor
    t = (G[0] + 4, 0, G[2] + 20)
    p2 = lc.shot("st_2.png", files, foot("open", lift2) + [on_floor("brick", 0, 0), on_floor("capsule", 40, -6), on_floor("quarter", 30, 30), on_floor("sock", -52, -14)],
                 cam=at(t, view, 330), target=t, fov=24, colours=COL_, floor=cc.FLOOR, spp=spp)
    lift3 = 22.0 - held["wb"]                                               # brick 22 mm clear of the floor
    t = (G[0] + 2, 0, G[2] + 34)
    p3 = lc.shot("st_3.png", files, foot("hold", lift3) + [("brick", (G[0] + held["uc"], 0, G[2] + held["wb"] + lift3))],
                 cam=at(t, view, 330), target=t, fov=24, colours=COL_, floor=cc.FLOOR, spp=spp)
    g = lambda du, dy, dw: (G[0] + du, G[1] + dy, G[2] + dw)
    apart = [("foot", (0, 0, 22)), ("horn_foot", (0, 0, 22)), ("shin2", g(0, 0, 0)), ("rail2", g(0, 0, 0)), ("micro", g(-42, 30, 4)),
             ("toe_o_closed", g(12, 0, -26)), ("rub_o_closed", g(12, 0, -42)), ("toe_i_closed", g(-12, 0, -26)), ("rub_i_closed", g(-12, 0, -42)),
             ("yoke_closed", g(60, 20, 10)), ("link_o_closed", g(52, 20, -8)), ("link_i_closed", g(80, 20, -18)), ("pins_closed", g(60, 20, -38))]
    t = (G[0] + 8, 10, G[2] + 14)
    p4 = lc.shot("st_4.png", files, apart, cam=at(t, (0.45, 0.82, 0.34), 480), target=t, fov=24, colours=COL_, floor=cc.FLOOR - 60, spp=spp)
    Fb, Fc = objs["brick"]["F"], objs["capsule"]["F"]
    lc.sheet(os.path.join(HERE, "gripper_split_toe.png"), "Variant: split-toe foot gripper. The robot walks on its gripper",
             [f"The rubber foot is two interleaved toes on M3 pins. Closed, they lie flat under a keel and form one rocker foot (radius {RS:.0f} mm): the floor load goes straight through the toes into the shin,",
              f"and both toggle links are in line, so the micro servo (MG90S size, inside the lower shin) feels nothing. Opens {gmax:.0f} mm, pinches about {Fb / 9.81 * 1000:.0f} g on a Lego brick, adds {total - base_g:.0f} g to the leg."
              " Servo sizes assumed as in the baseline."],
             [(p1, f"On the leg, toes closed for walking\nSole {2 * (E + EAR_R):.0f} x {2 * TW:.0f} mm, one rocker. The tool rail (yellow) is free; the linkage is on the far face."),
              (p2, f"Toes open, stepped over an object\nThe leg lifts {-opened.low():.0f} mm, opens, and comes down round it. Capsule, quarter and 45 mm sock ball for scale."),
              (p3, f"Closed on the brick, leg lifted\nTips pinch {held['F']:.1f} N per side. The capsule and the quarter fit too; the sock ball does not ({gmax:.0f} mm opening)."),
              (p4, "Pulled apart\nShin with servo bay and keel, micro servo, yoke, two links, two toes with rubber pads, pins.")],
             [("foot piece with keel", COL_["shin2"]), ("tool rail (now on the side face)", COL_["rail2"]), ("micro servo", COL_["micro"]), ("toes", TOE_C), ("yoke and links", LINK_C),
              ("rubber", "#141416"), ("leg servos", cc.COLOURS["foot"]), ("sample objects", RED)], cols=2)
    print("sheet written")
