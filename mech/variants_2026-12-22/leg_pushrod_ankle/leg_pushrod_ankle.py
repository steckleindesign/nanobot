"""Leg variant "pushrod ankle" for the bus-servo Nanobot (2026-12-22). FOR REVIEW ONLY: nothing here is fitted or ordered.

Idea: no servo at the foot. The leg keeps three servos, but the knee servo AND the ankle servo both ride on the hip
bracket, close to the body. The ankle is driven by a pushrod that runs alongside the thigh link, so thigh, rod, crank
and shin form a parallelogram. The lower leg is a slim printed bar with a long tool rail and a rubber tip.

Servo layout chosen: SIDE BY SIDE ON ONE AXIS, OUTPUT DISCS FACING EACH OTHER. Both servos stand on end on one shelf,
shafts along the body, 22.5 mm apart; the thigh bolts to the knee servo's disc and the crank to the ankle servo's disc,
both in the gap between the two cases. Why this one:
  + the crank turns on the knee axis, so the linkage is a TRUE parallelogram: the ankle turns exactly as much as its
    servo (ratio 1:1 everywhere) and moving the knee alone leaves the shin at the same angle to the ground
  + thigh, rod and crank are three flat bars in one 13.5 mm stack, so the leg below the bracket is centred and slim
  + nothing is added in height or in reach: knee axis, link lengths, stance and belly height are the baseline's
  - the bracket is two servos wide. Stacking the servos adds 45 mm of height; putting one behind the other keeps the
    width but moves the knee 26 mm outward and breaks the parallelogram; back to back puts thigh and rod on opposite
    outer faces and makes the ankle as wide as the bracket.
The crank hangs DOWN from the knee axis, hidden between the two servos, and the rod meets the shin 20 mm below the
ankle pin, on the shin's own centre line: no horn sticks out anywhere and nothing rises above the servos.

Five printed parts per leg (the chassis tub and deck are the baseline's, imported):
  bracket  hip bracket. The baseline's C on the hip servo's two discs, with a wider shelf and back wall for two servos.
  thigh    knee-to-ankle link: one 4.5 mm plate on the knee servo's disc, with a stiffening flange along its top edge.
  crank    20 mm arm on the ankle servo's disc.
  rod      pushrod, 55 mm between pins, the same as the thigh.
  shin     foot piece: a channel that the thigh and the rod fold into, two cross pins (ankle, rod), a 14 mm square leg
           with the tool rail along its whole outer face, and the baseline's push-on rubber tip.
Pins: M3 screws with nuts in hex pockets (never threaded into plastic). Screws into the discs and the heads of the pins
must be countersunk (the three bars pass 0.5 mm from each other); countersinks and the crank-pin nut are NOT drawn.

ASSUMED, as in the baseline: servo case height 32 mm, shaft 11 mm from the end, 20 mm discs, all screw-hole positions.
ASSUMED here: the unused idler discs on the two outer faces can be left off; the rod pins are plain M3 screws in nylon.

Axes of one leg: x = outward from the body, y = along the body, z = up; hip axis = z axis (chassis_concept.py).
Angles: th = thigh above level (drawn at 15), ph = shin tilt from vertical, positive = foot outward, mu = angle between
thigh and crank = 90 + th - ph. mu = 90 is the rod square to the crank (best), mu = 0 or 180 is the dead point.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python leg_pushrod_ankle.py [spp] [check]
  -> leg_pushrod_ankle.png, step/*.step"""
import sys, os, math, functools
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc
from chassis_concept import (box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HT, HR, c, COXA, FEM, TIB, KZ, XA, ZA, FLOOR, COL,
                             ZT0, ZT1, ZB0, ZB1, XW0, XW1, XH, YH, SPLAY, SERVO_G)
TMP = lc.TMP

# ---- layout (everything else comes from chassis_concept.py) ----
TH0 = cc.A                           # thigh drawn this far above level, as the baseline
R = 20.0                             # crank length = distance from the ankle pin to the rod pin on the shin
MU_MIN = 30.0                        # design limit: the rod's lever arm about the ankle has fallen to half at mu = 30 and 150
YT0, YT1 = 0.0, 4.5                  # thigh plate
YR0, YR1 = -4.5, -0.5                # pushrod
YC0, YC1 = -9.0, -5.0                # crank
FL = 4.0                             # thigh flange, beyond the plate (it lies in the plane of the knee servo's disc)
YKF = YT1 + HT + HG                  # knee servo's output face (looks towards -y)
YNF = YC0 - HT - HG                  # ankle servo's output face (looks towards +y)
YK, YN = YKF + HC / 2, YNF - HC / 2  # centres of the two servo cases
YA, YB = YNF - HC - c - 3.0, YKF + HC + c + 3.0      # ends of the shelf
XS = COXA + W / 2 + c                # front of the servo pockets
WZ0, WZ1 = ZB1 + 2.0, 27.0           # window in the back wall for the crank
HY0, HY1 = -9.5, 8.5                 # shin head (the channel); its inside is -5 .. 5
ZS = ZA - 43.0                       # floor of the channel
ZR0, ZR1 = cc.RZ0, ZA - 9.0          # shin rail: starts where the baseline's does, runs up to the ankle
PIN = 1.6                            # M3 pins

def ang(a):
    return math.radians(a)

def pt_a(th):                        # ankle pin
    return COXA + FEM * math.cos(ang(th)), KZ + FEM * math.sin(ang(th))

def crank_dir(ph):
    return math.sin(ang(ph)), -math.cos(ang(ph))

def pt_b(ph):                        # crank pin
    d = crank_dir(ph)
    return COXA + R * d[0], KZ + R * d[1]

def hexy(x, z, y0, y1, af=5.7):      # hex nut pocket, axis along y
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0)).translate((x, y0, z))

def prism_y(pts, y0, y1):            # (x, z) outline pulled along y
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))

# ---------------------------------------------------------------- servos and discs
def servo_knee():
    return cc.servo_side(COXA, KZ).translate((0, YK, 0))

def servo_ankle():
    return cc.servo_side(COXA, KZ).translate((0, YN, 0))

def disc_knee():
    return yc(COXA, KZ, HR, YT1, YT1 + HT)

def disc_ankle():
    return yc(COXA, KZ, HR, YC0 - HT, YC0)

def hip_sweep():                     # everything the hip servo's short end can reach as the leg turns (check only)
    return zc(0, 0, 16.5, 0, HC)

# ---------------------------------------------------------------- printed parts
def bracket():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -12, 12, ZT0, ZT1))
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW0, -12, 12, ZB0, ZB1))
    shelf = rbox(XW0 - 4, XS + 3.0, YA, YB, ZB0, ZB1, 3.0)
    wall = box(XW0, XW1, YA, YB, ZB0, ZT1)
    p = top.union(bot).union(shelf).union(wall)
    for y0, y1, yo0, yo1 in ((YNF - HC, YNF, YA, YNF - HC - c), (YKF, YKF + HC, YKF + HC + c, YB)):
        p = p.union(box(XW0, XS + 3.0, yo0, yo1, ZB1, ZB1 + 9))                      # lip at the outer end of each servo
        p = p.union(box(XS, XS + 3.0, min(y0, yo0), max(y1, yo1), ZB1, ZB1 + 9))    # lip in front of each servo
    p = p.cut(box(XW0 - 1, XW1 + 1, YNF + 0.5, YKF - 0.5, WZ0, WZ1))                # window: the crank swings back through the wall
    p = p.cut(box(32.0, XS + 4.0, YNF + 0.5, YKF - 0.3, ZB0 - 1, ZB1 + 10))         # notch in the shelf: the shin tucks in between the servos
    for yc_ in (YK, YN):
        p = p.cut(box(XW0 - 1, XW1 + 1, yc_ - 4.5, yc_ + 4.5, 0.0, 31.0))           # lightening slot behind each servo
        p = p.cut(box(COXA - 8, COXA + 8, yc_ - 11, yc_ + 11, ZB0 - 1, ZB1 + 1))    # and under it
        for dy in (-8.0, 8.0):                                                     # ASSUMED: screws into the servo cases
            for z in (KZ - 10.0, KZ - 26.0):
                p = p.cut(xc(yc_ + dy, z, 1.15, XW0 - 1, XW1 + 1))
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                         # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = ang(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    return p

def disc_holes(p, x, z, y0, y1):
    p = p.cut(yc(x, z, 4.0, y0 - 1, y1 + 1))
    for j in range(4):
        a = ang(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(a), z + 7 * math.sin(a), 1.15, y0 - 1, y1 + 1))
    return p

NECK = 24.0                          # the last part of the thigh is a straight 11 mm neck, so it folds into the shin
@functools.lru_cache(None)
def thigh0():                        # along +x from the knee axis at the origin
    e = FEM - NECK
    t = prism_y([(0, 11), (e, 5.5), (FEM, 5.5), (FEM, -5.5), (e, -5.5), (0, -11)], YT0, YT1)
    t = t.union(yc(0, 0, 11.0, YT0, YT1)).union(yc(FEM, 0, 5.5, YT0, YT1))
    top = lambda u: 11 - 5.5 * u / e
    t = t.union(prism_y([(12.5, top(12.5)), (e, 5.5), (FEM - 13, 5.5), (FEM - 13, 2.0), (e, 2.0), (12.5, top(12.5) - 3.5)], YT1, YT1 + FL))
    t = t.union(yc(FEM, 0, 3.0, YR0 - 0.2, YT0))                                    # spacer through the rod's plane at the ankle pin
    t = disc_holes(t, 0, 0, YT0, YT1)
    return t.cut(yc(FEM, 0, PIN, YR0 - 1, YT1 + 1))

def thigh(th=TH0):
    return thigh0().rotate((0, 0, 0), (0, 1, 0), -th).translate((COXA, 0, KZ))

@functools.lru_cache(None)
def crank0():                        # hanging straight down from the knee axis
    k = yc(COXA, KZ, HR, YC0, YC1).union(box(COXA - 4.0, COXA + 4.0, YC0, YC1, KZ - R, KZ)).union(yc(COXA, KZ - R, 4.0, YC0, YC1))
    return disc_holes(k, COXA, KZ, YC0, YC1).cut(yc(COXA, KZ - R, PIN, YC0 - 1, YC1 + 1))

def crank(ph=0.0):
    return crank0().rotate((COXA, 0, KZ), (COXA, 1, KZ), -ph)

@functools.lru_cache(None)
def rod0():                          # along +x from the crank pin at the origin
    r = box(0, FEM, YR0, YR1, -4, 4).union(yc(0, 0, 4.0, YR0, YR1)).union(yc(FEM, 0, 4.0, YR0, YR1))
    r = r.union(yc(FEM, 0, 3.0, YR1, YT1 + 0.3))                                    # spacer through the thigh's plane at the shin pin
    return r.cut(yc(0, 0, PIN, YR0 - 1, YR1 + 1)).cut(yc(FEM, 0, PIN, YR0 - 1, YT1 + 1))

def rod(th=TH0, ph=0.0):
    bx, bz = pt_b(ph)
    return rod0().rotate((0, 0, 0), (0, 1, 0), -th).translate((bx, 0, bz))

def shin0():                         # standing upright under the ankle pin at (XA, ZA), as in the baseline
    s = zc(XA, 0, 5.5, FLOOR + 6.0, cc.CZ0).union(box(XA - COL, XA + COL, -COL, COL, cc.CZ0, ZS - 12.0))
    ym = (HY0 + HY1) / 2
    s = s.union(cq.Workplane("XY").workplane(offset=ZS - 12.0).rect(2 * COL, 2 * COL).workplane(offset=8.0).center(0, ym).rect(2 * COL, HY1 - HY0).loft()
                .translate((XA, 0, 0)))
    s = s.union(box(XA - COL, XA + COL, HY0, HY1, ZS - 4.0, ZA)).union(yc(XA, ZA, COL, HY0, HY1))
    s = s.cut(box(XA - COL - 1, XA + 4.5, -5.0, 5.0, ZS, ZA + COL + 1)).cut(yc(XA, ZA, 6.2, -5.0, 5.0))   # channel, and room for the thigh's end
    for z in (ZA, ZA - R):                                                         # ankle pin and rod pin: M3, nut in a hex pocket
        s = s.cut(yc(XA, z, PIN, HY0 - 1, HY1 + 1)).cut(hexy(XA, z, HY0 - 1, HY0 + 2.4))
    zl = (cc.RZ0 + cc.RZ1) / 2                                                     # tool lock at the baseline's height: M3 through the rail, nut slides in from the side
    return s.cut(xc(0, zl, 1.7, XA - 2, XA + COL + 1)).cut(box(XA + 1.5, XA + 4.2, -2.9, COL + 1, zl - 2.9, zl + 2.9))

def rail0():
    zl = (cc.RZ0 + cc.RZ1) / 2
    return cc.dovetail_x(XA + COL, 0, ZR0, ZR1).cut(xc(0, zl, 1.7, XA + COL - 1, XA + COL + cc.RAIL_D + 1))

def on_shin(sol, th=TH0, ph=0.0):
    """A solid drawn on the upright shin, carried to the pose (th, ph)."""
    ax, az = pt_a(th)
    return sol.rotate((XA, 0, ZA), (XA, 1, ZA), -ph).translate((ax - XA, 0, az - ZA))

def pose(th, ph, base=None):
    b = base or dict(shin=shin0(), rail=rail0(), boot=cc.boot())
    return dict(thigh=thigh(th), crank=crank(ph), rod=rod(th, ph), shin=on_shin(b["shin"], th, ph), rail=on_shin(b["rail"], th, ph), boot=on_shin(b["boot"], th, ph))

def foot_down(ph):
    """Thigh angle that puts the rubber tip on the floor at the standing body height, for a shin tilted ph."""
    return math.degrees(math.asin((FLOOR + 8.5 + (TIB - 8.5) * math.cos(ang(ph)) - KZ) / FEM))

# ---------------------------------------------------------------- checks
def vol(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if ba.xmin > bb.xmax or bb.xmin > ba.xmax or ba.ymin > bb.ymax or bb.ymin > ba.ymax or ba.zmin > bb.zmax or bb.zmin > ba.zmax:
        return 0.0
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

FIXED = ("bracket", "knee", "ankle", "hip_sweep")
P_TH = (("thigh", FIXED),)                                                 # pairs that depend on the thigh angle only
P_PH = (("crank", FIXED),)                                                 # on the shin angle only
P_MU = (("rod", ("thigh", "shin")), ("shin", ("thigh",)), ("rail", ("thigh",)))          # on the angle between them only
P_BOTH = (("rod", FIXED), ("shin", FIXED + ("crank",)), ("rail", FIXED[:3]), ("boot", FIXED[:3]))
_seen = dict(th={}, ph={}, mu={}, both={})

def hits(fixed, th, ph, base):
    """Every pair of parts that overlaps at the pose (th, ph). Results are remembered, so each pair is cut once."""
    m = None
    out = []
    for kind, key, pairs in (("th", th, P_TH), ("ph", ph, P_PH), ("mu", th - ph, P_MU), ("both", (th, ph), P_BOTH)):
        if key not in _seen[kind]:
            m = m or pose(th, ph, base)
            _seen[kind][key] = [f"{a}/{b}" for a, others in pairs for b in others if vol(m[a], m[b] if b in m else fixed[b]) > 0.2]
        out += _seen[kind][key]
    return out

def clear_span(values, ok, ref):
    """Widest unbroken run of `values` around `ref` for which ok(value) is empty; returns (lo, hi, what stops it below, above)."""
    i0 = min(range(len(values)), key=lambda i: abs(values[i] - ref))
    if ok(values[i0]):
        return None
    lo = hi = i0
    why_lo = why_hi = "end of the sweep"
    while lo > 0:
        h = ok(values[lo - 1])
        if h:
            why_lo = ", ".join(h)
            break
        lo -= 1
    while hi < len(values) - 1:
        h = ok(values[hi + 1])
        if h:
            why_hi = ", ".join(h)
            break
        hi += 1
    return values[lo], values[hi], why_lo, why_hi

def range_check(fixed):
    base = dict(shin=shin0(), rail=rail0(), boot=cc.boot())
    print("linkage: true parallelogram, crank on the knee axis. Ankle angle = ankle servo angle, ratio 1.00 at every pose;")
    print(f"  torque at the ankle = servo torque (17 kg.cm at 6 V), the same as the baseline's direct drive. What changes is the rod's lever arm")
    print(f"  R sin(mu): {R:.0f} mm at mu = 90 (best), {R * math.sin(ang(90 + TH0)):.1f} mm standing (mu = {90 + TH0:.0f}), {R * math.sin(ang(MU_MIN)):.0f} mm at the design limits mu = {MU_MIN:.0f} and {180 - MU_MIN:.0f} (worst).")
    f_best = 17 * 9.81 / 100 / (R / 1000)
    print(f"  rod force at servo stall: {f_best:.0f} N best, {f_best / math.sin(ang(90 + TH0)):.0f} N standing, {f_best / math.sin(ang(MU_MIN)):.0f} N worst; slop in the pins shows at the foot x{1 / math.sin(ang(MU_MIN)):.1f} at the limits")
    print(f"  design range of the ankle (thigh to shin): mu {MU_MIN:.0f} .. {180 - MU_MIN:.0f} = {180 - 2 * MU_MIN:.0f} deg; the baseline's servo has 240 deg, less its own clashes (not computed there)")
    phs = list(range(-100, 121, 5))
    s = clear_span(phs, lambda ph: hits(fixed, TH0, ph, base), 0)
    print(f"  hard stops standing (thigh {TH0:.0f}): shin clear from {s[0]} to {s[1]} deg (mu {90 + TH0 - s[0]:.0f} .. {90 + TH0 - s[1]:.0f}); next step in touches {s[2]}; next step out touches {s[3]}")
    print("  shin tilt that is clear AND inside the design limits, for each thigh angle (5 deg steps; + = foot outward):")
    total = {}
    for th in (-45, -30, -15, 0, 15, 30, 45, 60):
        lo_d, hi_d = th - (90 - MU_MIN), th + (90 - MU_MIN)
        vals = [p for p in range(-120, 181, 5) if lo_d <= p <= hi_d]
        ref = min(vals, key=lambda p: abs(p - max(0, lo_d + 30)))
        s = clear_span(vals, lambda ph: hits(fixed, th, ph, base), ref)
        if s is None:
            print(f"    thigh {th:4d}: reference pose clashes: {hits(fixed, th, ref, base)}")
            continue
        total[th] = s
        print(f"    thigh {th:4d}: shin {s[0]:4d} .. {s[1]:4d}  ({s[1] - s[0]:3d} deg)   stopped inward by {s[2] if s[0] > lo_d else 'the design limit'}; outward by {s[3] if s[1] < hi_d else 'the design limit'}")
    ths = list(range(-120, 151, 5))
    tfix = dict(bracket=fixed["bracket"], knee=fixed["knee"], ankle=fixed["ankle"], hip_sweep=fixed["hip_sweep"])
    only = lambda th: [b for b in tfix if vol(thigh(th), tfix[b]) > 0.2]
    s = clear_span(ths, only, TH0)
    print(f"  knee: the thigh alone clears the bracket and both servos from {s[0]} to {s[1]} deg ({s[1] - s[0]} deg of the servo's 240); stops: {s[2]} / {s[3]}")
    vert = clear_span([t for t in range(-90, 91, 5) if MU_MIN <= 90 + t <= 180 - MU_MIN], lambda th: hits(fixed, th, 0, base), TH0)
    print(f"  knee with the shin held upright: {vert[0]} .. {vert[1]} deg ({vert[2]} / {vert[3]})")
    return total

def swing_check(s, V):
    """Front left leg, standing pose, turned about its hip in 5 deg steps (angle forward of straight out)."""
    body = ("tub", "deck", "board", "rail_nose")
    leg = ("bracket", "knee", "ankle", "thigh", "crank", "rod", "shin", "rail", "boot")
    def body_hits(sw):
        out = []
        for a in leg:
            m = cc.front_left(s[a], sw)
            out += [f"{a}/{b}" for b in body if vol(m, s[b]) > 0.5]
        return out
    sws = list(range(-90, 91, 5))
    r = clear_span(sws, body_hits, SPLAY)
    print(f"hip swing, standing pose, against tub, deck, board and nose rail: clear from {r[0]} to {r[1]} deg forward of straight out (drawn at {SPLAY:.0f});")
    print(f"  stops: rearward {r[2]}; forward {r[3]}.  Baseline: clear -60 .. 90 in 15 deg steps.")
    tool = [sw for sw in sws if any(vol(cc.front_left(s[a], sw), s[b]) > 0.5 for a in leg for b in ("gripper", "gripper_servo"))]
    print(f"  the baseline's placeholder nose gripper is touched at: {tool if tool else 'no angle'}")
    allv = np.vstack([V[a] for a in leg])
    def mins(sw):
        a = ang(-sw)
        x, y = allv[:, 0] * math.cos(a) - allv[:, 1] * math.sin(a), allv[:, 0] * math.sin(a) + allv[:, 1] * math.cos(a)
        return (XH - y).min(), (YH + x).min()                              # robot X and Y of the front left leg
    fwd = max(sw for sw in sws if all(mins(q)[1] > 1.0 for q in sws if SPLAY <= q <= sw) and sw >= SPLAY)
    back = min(sw for sw in sws if all(mins(q)[0] > 1.0 for q in sws if sw <= q <= SPLAY) and sw <= SPLAY)
    print(f"  neighbours (mirror-image legs turned towards each other by the same angle): the two front legs meet beyond {fwd} deg, front and rear legs of one side beyond {back} deg")
    return r

def weights(s):
    g = lambda sol: sol.val().Volume() / 1000 * 1.01
    cen = lambda sol: sol.val().Center()
    mine = dict(bracket=g(s["bracket"]), thigh=g(s["thigh"]), crank=g(s["crank"]), rod=g(s["rod"]), shin=g(s["shin"]) + g(s["rail"]))
    base_sol = dict(coxa=cc.coxa(), link=cc.link(), shin=cc.shin().union(cc.rail_shin()))
    base = {k: g(v) for k, v in base_sol.items()}
    for k, v in mine.items():
        bb = (s[k].union(s["rail"]) if k == "shin" else s[k]).val().BoundingBox()
        print(f"  {k:8s} {v:5.1f} g nylon (x4)   {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm")
    tm, tb = sum(mine.values()), sum(base.values())
    print(f"printed weight per leg: {tm:.1f} g solid nylon in 5 parts (shin includes its rail), against the baseline's {tb:.1f} g in 3 (coxa {base['coxa']:.1f}, link {base['link']:.1f}, shin with rail {base['shin']:.1f}; "
          f"{tb - g(cc.rail_shin()):.0f} g without the rail)")
    below_m = mine["shin"] + mine["thigh"] / 2 + mine["rod"] / 2
    below_b = SERVO_G + base["shin"] + base["link"] / 2
    print(f"weight below the knee (rubber tip left out of both): {below_m:.1f} g = shin {mine['shin']:.1f} + half the thigh + half the rod, against the baseline's {below_b:.1f} g "
          f"= foot servo {SERVO_G:.0f} + shin {base['shin']:.1f} + half the link")
    # point-mass estimates of how hard the leg is to swing: each part's weight at its centre of gravity
    def inertia(parts, axis):
        tot = 0.0
        for m, sol in parts:
            p = cen(sol)
            d2 = (p.x ** 2 + p.y ** 2) if axis == "hip" else ((p.x - COXA) ** 2 + (p.z - KZ) ** 2) if axis == "knee" else ((p.x - XA) ** 2 + (p.z - ZA) ** 2)
            tot += m * d2
        return tot / 1000                                                  # g.cm2
    sv = SERVO_G
    hip_m = [(sv, s["knee"]), (sv, s["ankle"])] + [(mine[k], s[k]) for k in ("bracket", "thigh", "crank", "rod")] + [(mine["shin"], s["shin"].union(s["rail"]))]
    hip_b = [(sv, cc.servo_side(COXA, KZ)), (sv, cc.servo_side(XA, ZA))] + [(base[k], base_sol[k]) for k in base]
    kn_m = [(mine["thigh"], s["thigh"]), (mine["rod"], s["rod"]), (mine["shin"], s["shin"].union(s["rail"]))]
    kn_b = [(sv, cc.servo_side(XA, ZA)), (base["link"], base_sol["link"]), (base["shin"], base_sol["shin"])]
    an_m = [(mine["shin"], s["shin"].union(s["rail"]))]
    an_b = [(base["shin"], base_sol["shin"])]
    print("inertia of the moving leg, point-mass estimate in g.cm2 (this leg / baseline): "
          f"about the hip axis {inertia(hip_m, 'hip'):.0f} / {inertia(hip_b, 'hip'):.0f}; about the knee axis {inertia(kn_m, 'knee'):.0f} / {inertia(kn_b, 'knee'):.0f}; "
          f"about the ankle axis {inertia(an_m, 'ankle'):.0f} / {inertia(an_b, 'ankle'):.0f}")
    return mine, tm, tb, below_m, below_b

def gripper_check(s):
    import leg_gripper_concept as lg
    g = dict(g_base=lg.base(), g_servo=lg.servo(), g_palm=lg.palm())
    mine = ("shin", "rail", "thigh", "rod", "crank", "bracket", "knee", "ankle")
    bad = [(a, b, round(vol(g[a], s[b]), 1)) for a in g for b in mine if not (a == "g_palm" and b == "shin") and vol(g[a], s[b]) > 0.3]
    for a in range(0, int(lg.STOW) + 1, 5):
        f = lg.finger(a)
        bad += [(f"finger at {a}", b, round(vol(f, s[b]), 1)) for b in mine if vol(f, s[b]) > 0.3]
    top = g["g_servo"].val().BoundingBox().zmax - FLOOR
    print(f"baseline leg gripper on this shin (same rail position, same lock height, same rubber-tip stub): {bad if bad else 'fits unchanged, no clash, finger checked every 5 deg from straight down to stowed'}")
    print(f"  the gripper uses the lowest {cc.RZ1 - cc.RZ0:.0f} mm of the {ZR1 - ZR0:.0f} mm rail and its servo ends {top:.0f} mm above the floor; {ZR1 - FLOOR - top:.0f} mm of rail stay free above it")
    print("  its lead (not drawn): up the shin's outer face beside the rail, over the ankle pin, along the thigh under its flange, to the bracket and into the body with the")
    print("  bus lead: two moving joints to cross instead of the baseline's three, but no servo socket nearby to hide it in")
    return g, lg

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
LEG_MOVING = ("bracket", "knee", "ankle", "disc_knee", "disc_ankle", "thigh", "crank", "rod", "shin", "rail", "boot")
PRINTED = ("bracket", "thigh", "crank", "rod", "shin")
RED = "#d6453d"
COLOURS = dict(cc.COLOURS, bracket=cc.COLOURS["coxa"], thigh=cc.COLOURS["link"], crank=RED, rod=RED, shin=cc.COLOURS["shin"], rail=cc.COLOURS["rail_shin"],
               ankle=cc.COLOURS["knee"], disc_knee=cc.COLOURS["horn_knee"], disc_ankle=cc.COLOURS["horn_knee"],
               g_base="#f2c230", g_servo="#2f5fc0", g_finger="#e9e4d8", g_pad="#141416", g_palm="#141416")
lc.ROUGH.update(disc_knee=0.15, disc_ankle=0.15, g_palm=0.5, g_pad=0.5)

def mesh(files, V, name, sol):
    vs, ts = sol.val().tessellate(0.03, 0.15)
    V[name] = np.array([[v.x, v.y, v.z] for v in vs])
    files[name] = os.path.join(TMP, f"pa_{name}.ply")
    lc.write_flat(files[name], V[name], np.array(ts))

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], bracket=bracket(), knee=servo_knee(), ankle=servo_ankle(), disc_knee=disc_knee(), disc_ankle=disc_ankle(),
             tub=cc.tub(), rail_nose=cc.rail_nose(), deck=cc.deck(), board=cc.board(), gripper=cc.gripper(), gripper_servo=cc.gripper_servo(), hip_sweep=hip_sweep())
    s.update(pose(TH0, 0.0))
    files, V = {}, {}
    for name, sol in s.items():
        mesh(files, V, name, sol)
    return s, files, V

def leg_items(extra=None):
    items = []
    for name, M, MR in cc.leg_matrices():
        moving = [n for n in LEG_MOVING if not (extra and name == extra[0] and n in extra[2])]
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in moving]
        if extra and name == extra[0]:
            items += [(n, MR) for n in extra[1]]
    return items

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, V = build()
    a = ang(SPLAY)
    fx, fy = XH + XA * math.sin(a), YH + XA * math.cos(a)
    top = cc.BZ + 1.6 - FLOOR
    print(f"hip axis to knee axis {COXA:.0f} mm, knee to ankle {FEM:.0f} mm, ankle to floor {TIB:.0f} mm (all three as the baseline); crank and shin pin {R:.0f} mm; rod {FEM:.0f} mm")
    print(f"with the baseline chassis: feet at X +-{fx:.0f}, Y +-{fy:.0f}: stance {2 * fx:.0f} x {2 * fy:.0f} mm at {SPLAY:.0f} deg; belly {-3 - FLOOR:.0f} mm and top of the board {top:.0f} mm above the floor (unchanged)")
    lo, hi = np.full(3, 1e9), np.full(3, -1e9)
    for n, M in [(n, np.eye(4)) for n in ("tub", "deck", "board", "rail_nose")] + [(n, np.array(M) @ np.diag([1, 1, 1, 1.0])) for n, M in leg_items()]:
        P = V[n] @ np.asarray(M)[:3, :3].T + np.asarray(M)[:3, 3]
        if n in ("tub", "deck", "board", "rail_nose"):
            P = P + [0, 0, -FLOOR]
        lo, hi = np.minimum(lo, P.min(0)), np.maximum(hi, P.max(0))
    blo, bhi = np.full(3, 1e9), np.full(3, -1e9)                           # the baseline leg, measured the same way
    hh, hk, hf = cc.horns()
    for sol in (cc.coxa(), cc.servo_side(COXA, KZ), cc.link(), cc.servo_side(XA, ZA), cc.shin(), cc.rail_shin(), cc.boot(), hk, hf):
        Vb = np.array([[v.x, v.y, v.z] for v in sol.val().tessellate(0.1, 0.3)[0]])
        for _, _, MR in cc.leg_matrices():
            P = Vb @ MR[:3, :3].T + MR[:3, 3]
            blo, bhi = np.minimum(blo, P.min(0)), np.maximum(bhi, P.max(0))
    print(f"whole robot standing, no tools: {hi[0] - lo[0]:.0f} long x {hi[1] - lo[1]:.0f} wide x {hi[2]:.0f} mm high "
          f"(baseline legs, measured the same way: {bhi[0] - blo[0]:.0f} x {bhi[1] - blo[1]:.0f} x {max(bhi[2], top):.0f})")
    legv = np.vstack([V[n] for n in LEG_MOVING])
    bb = s["bracket"].val().BoundingBox()
    print(f"one leg from the hip axis: reaches {legv[:, 0].max():.0f} mm out, {legv[:, 1].max() - legv[:, 1].min():.0f} mm wide over the two servos (bracket {bb.ylen:.0f}; baseline 49 over its link), "
          f"top {legv[:, 2].max() - FLOOR:.0f} mm above the floor")
    print(f"servo pair: cases {YNF - HC:.1f} .. {YNF:.1f} and {YKF:.1f} .. {YKF + HC:.1f} mm along the body, {YKF - YNF:.1f} mm gap holding crank {YC1 - YC0:.1f}, rod {YR1 - YR0:.1f} and thigh {YT1 - YT0:.1f} mm")
    print(f"shin cross-section: leg {2 * COL:.0f} x {2 * COL:.0f} mm, head {2 * COL:.0f} x {HY1 - HY0:.0f} mm, plus the {cc.RAIL_D:.0f} mm rail on the outer face; baseline sleeve "
          f"{2 * (W / 2 + c + 3):.0f} x {2 * (cc.HY + c + 3):.0f} mm. Tool rail {ZR1 - ZR0:.0f} mm long (baseline {cc.RZ1 - cc.RZ0:.0f})")
    mine, tm, tb, below_m, below_b = weights(s)
    chassis = sum(cc.__dict__[n]().val().Volume() / 1000 * 1.01 for n in ("tub", "deck"))
    print(f"printed parts, whole robot: {4 * tm + chassis:.0f} g solid nylon in {4 * len(PRINTED) + 2} parts (baseline 342 g in 14, without its shin rails); 12 servos {12 * SERVO_G:.0f} g; servos per leg 3")
    bad = []
    names = ("hip", "horn_hip", "bracket", "knee", "ankle", "disc_knee", "disc_ankle", "thigh", "crank", "rod", "shin", "rail", "boot")
    for i, p in enumerate(names):
        for q in names[i + 1:]:
            if {p, q} in ({"shin", "rail"}, {"shin", "boot"}):
                continue
            v = vol(s[p], s[q])
            if v > 0.2:
                bad.append((p, q, round(v, 1)))
    for p in LEG_MOVING:
        for q in ("tub", "deck", "board", "rail_nose"):
            v = vol(cc.front_left(s[p], SPLAY), s[q])
            if v > 0.2:
                bad.append((p, q, round(v, 1)))
    print("clashes in the drawn pose (leg parts with each other, front left leg with the chassis):", bad if bad else "none")
    g, lg = gripper_check(s)
    if "check" in sys.argv or "quick" not in sys.argv:
        range_check(s)
        swing_check(s, V)
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in PRINTED:
        sol = s[n].union(s["rail"]) if n == "shin" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"pushrod_{n}.step"))

    # ---- extra meshes: two more poses with the foot on the floor, and the baseline leg gripper for the robot view
    PH_IN, PH_OUT = -30.0, 45.0
    poses = dict(tuck=(foot_down(PH_IN), PH_IN), reach=(foot_down(PH_OUT), PH_OUT))
    for tag, (th, ph) in poses.items():
        for n, sol in pose(th, ph).items():
            mesh(files, V, f"{n}_{tag}", sol)
            COLOURS[f"{n}_{tag}"] = COLOURS[n]
        lc.ROUGH[f"boot_{tag}"] = 0.5
    for n, sol in dict(g, g_finger=lg.finger(lg.STOW), g_pad=lg.pad(lg.STOW)).items():
        mesh(files, V, n, sol)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # --- 1: one leg
    LEG = [(n, None) for n in LEG_FIXED + LEG_MOVING]
    t = (50, 0, -2)
    p1 = lc.shot("pa_1.png", files, LEG, cam=at(t, (0.62, -0.70, 0.36), 520), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # --- 2: two ankle positions, seen from the side, ankle servo left out so the crank shows
    DX = 150.0
    def posed(tag, dx):
        fixed = [(n, (dx, 0.0, 0.0)) for n in ("hip", "horn_hip", "bracket", "knee", "disc_knee", "disc_ankle")]
        return fixed + [(f"{n}_{tag}", (dx, 0.0, 0.0)) for n in ("thigh", "crank", "rod", "shin", "rail", "boot")]
    t = (DX / 2 + 64, 0, -8)
    p2 = lc.shot("pa_2.png", files, posed("tuck", 0.0) + posed("reach", DX), cam=at(t, (0.12, -1.0, 0.30), 900), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # --- 3: pulled apart
    up = dict(hip=(0, 0, 0), horn_hip=(0, 0, 0), bracket=(24, 0, 0), knee=(24, 30, 62), disc_knee=(24, 16, 62), ankle=(24, -34, 62), disc_ankle=(24, -20, 62),
              crank=(24, -6, 62), thigh=(82, 26, 30), rod=(92, 26, 12), shin=(130, 14, -2), rail=(130, 14, -2), boot=(130, 14, -17))
    t = (78, 0, 14)
    p3 = lc.shot("pa_3.png", files, [(n, v) for n, v in up.items()], cam=at(t, (0.80, -0.46, 0.38), 840), target=t, fov=24, colours=COLOURS, floor=FLOOR - 34, spp=spp)
    # --- 4: the whole robot on the baseline chassis, baseline leg gripper on the front left shin
    Z = (0.0, 0.0, -FLOOR)
    BODY = [(n, Z) for n in ("tub", "deck", "board", "rail_nose")]
    t = (10, 0, 42)
    p4 = lc.shot("pa_4.png", files, BODY + leg_items(("front left", ("g_base", "g_servo", "g_finger", "g_pad", "g_palm"), ("boot",))),
                 cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    th_in, th_out = poses["tuck"][0], poses["reach"][0]
    lc.sheet(os.path.join(HERE, "leg_pushrod_ankle.png"), "Variant: pushrod ankle. No servo at the foot; knee and ankle servos sit side by side on the hip bracket",
             [f"Same chassis, link lengths ({COXA:.0f} / {FEM:.0f} / {TIB:.0f} mm), stance and belly height as the baseline. Below the knee: {below_m:.0f} g instead of {below_b:.0f} g. Shin {2 * COL:.0f} x {2 * COL:.0f} mm instead of a "
              f"{2 * (W / 2 + c + 3):.0f} x {2 * (cc.HY + c + 3):.0f} mm sleeve, tool rail {ZR1 - ZR0:.0f} mm long.",
              f"Price: the hip bracket is {bb.ylen:.0f} mm wide, five printed parts per leg instead of three, three pin joints, ankle range {180 - 2 * MU_MIN:.0f} deg. Servo hole positions are assumed, as in the baseline."],
             [(p1, "One leg, review colours\nBoth servos stand on one shelf, discs facing each other; thigh, rod and crank work in the gap."),
              (p2, f"The pushrod working (ankle servo left out to show the crank)\nFoot tucked in {-PH_IN:.0f} deg and reaching out {PH_OUT:.0f} deg, tip on the floor both times. The rod stays parallel to the thigh."),
              (p3, "Pulled apart\nFive printed parts: bracket, thigh, crank, rod, shin. The crank goes between the two servo discs."),
              (p4, "Whole robot on the baseline chassis\nThe baseline leg gripper is on the front left shin, unchanged, at the bottom of the long rail.")],
             [("hip bracket", COLOURS["bracket"]), ("thigh link", COLOURS["thigh"]), ("crank and pushrod", RED), ("shin", COLOURS["shin"]), ("tool rails", COLOURS["rail"]),
              ("servos", COLOURS["hip"]), ("servo discs", COLOURS["disc_knee"]), ("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("board", COLOURS["board"])], cols=2)
    print("sheet written")
