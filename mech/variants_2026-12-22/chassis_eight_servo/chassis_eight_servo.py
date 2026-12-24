"""Variant 2026-12-22: EIGHT-SERVO chassis and leg CONCEPT (two servos per leg). FOR REVIEW ONLY: nothing is fitted or ordered.

Idea: drop the foot servo. The hip servo stays in the chassis with a vertical shaft (it swings the leg fore and aft).
One LIFT servo on the hip bracket drives the upper bar of a parallelogram; a pair of plain lower links below it keeps
the shin vertical at every height, so nothing is needed at the ankle.

Servo orientations chosen for compactness:
  hip   lies ACROSS the body as in the baseline (a two-servo leg cannot change its reach, so it walks straightest
        when its stroke is centred near straight-out; only this orientation gives a swing range centred there),
        but the four hips are pulled in from +-42 x +-42 to +-33 x +-37.3 mm.
  lift  lies ALONG the leg inside the parallelogram, shaft at the inner end (the baseline knee servo stands on end).
        The bars straddle it, so it adds no length; the hip bracket shrinks to a C, a shelf and a pivot block.

Printed parts (6 different, 22 pieces):
  tub     chassis lower half: four hip pockets, a middle bay, the nose with its tool rail.
  deck    lid: clamps the hip servos (4 x M3, nuts trapped under the tub floor) and carries the 100 x 60 board on
          four posts. The board screws come up from under the deck lugs; nuts or the second board's pillars go on top.
  coxa    hip bracket: C on the hip servo's two discs, shelf for the lift servo, pivot block for the lower links.
  upper   driven bar: two side plates on the lift servo's two discs, joined by a hood.
  lower   lower link, two flat plates per leg, on M3 through-bolts.
  shin    foot piece: a post with two cross tubes (the two pivots), a rubber tip and the standard tool rail at the
          SAME height above the floor as the baseline, so baseline shin tools slide on unchanged.

ASSUMED, as in the baseline: servo case height, shaft offset, disc size, every screw position in a servo case.
ASSUMED here: horn screws in the bracket's top arm are countersunk (the board is 1.5 mm above it); the three
pivots per leg are M3 x 55 through-bolts with lock nuts running in the print (placeholder for proper bushings).
Axes of one leg: x = outward from the body, y = along the body, z = up; hip axis = z axis, z = 0 = underside of the
hip servo. Bar angle th: 0 = level, positive = foot raised. Whole robot: X forward, Y left, Z up from the floor.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python chassis_eight_servo.py [spp] [check]
  -> chassis_eight_servo.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc         # baseline: servo constants, helpers, picture helpers (cc.lc)
import leg_gripper_concept as lg     # baseline leg gripper, only to check that it still fits this shin
from chassis_concept import box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HR, SERVO_G, c, ARM0, ZT0, ZT1, ZB0, ZB1, COL, RAIL_D, RAIL_F, BOARD
TMP = lc.TMP

# ---- leg ----
COXA = 34.0                          # hip axis -> lift axis: wall (18..22.7) + the servo's short end (11) + clearance
KZ = 28.0                            # lift axis height: the lift servo's top is level with the bracket's top arm
FEM = 58.0                           # bar length, pivot to pivot
D = 28.0                             # lower pivots this far below the upper ones (bracket and shin alike)
S = 50.0                             # shin: upper pivot above the floor
TH_LO, TH_HI = -45.0, 40.0           # design limits of the bar angle (checked by the sweep below)
BELLY = -3.0 - cc.FLOOR              # drawn pose: tub underside above the floor, the same as the baseline drawing (42.8)
HY = HC / 2
XW0, XW1 = 18.0, COXA - OFF - c      # bracket wall (the hip servo's corner sweeps a 16.5 mm circle)
ZP2 = KZ - D                         # lower pivot on the bracket
SH1 = KZ - W / 2 - c                 # shelf under the lift servo: top face
SH0 = SH1 - 3.5
XS1, SHY = COXA + 20.0, 19.5         # shelf: outer end, half width
YBK = 20.3                           # pivot block and upper cross tube: half length
PY0, PY1 = HY + ARM0, HY + ARM0 + 4.0        # upper bar side plates (on the discs)
PL0, PL1 = PY0 + 0.6, PY1            # lower links: a washer's width clear of the discs
HU0, HU1, HV0, HV1 = 38.0, FEM - 9.0, 3.0, 7.0   # hood: beyond the lift servo's far corner (36.4 from the axis)
RA0, RA1 = cc.RZ0 - cc.FLOOR, cc.RZ1 - cc.FLOOR  # shin rail above the floor: identical to the baseline (17.5..39.5)
FLOOR = -3.0 - BELLY
TH0 = math.degrees(math.asin((FLOOR + S - KZ) / FEM))   # bar angle in the drawn pose
# ---- chassis ----
XH, YH, SPLAY = 33.0, 37.3, 30.0     # hip axes; legs drawn turned this far forward (front) or back (rear) of straight out
YIN = YH - (L - OFF)                 # inner end of a hip servo, from the centre line
YG = YH - 13.0                       # tub half width: the bracket arms (12 mm discs) turn outside it
XE = XH + W / 2 + c + 4.0            # front and back faces of the tub
XI, XO = XH - W / 2 - c - 4.0, XH - W / 2 - c           # pocket wall on the bay side
NX = XE + 7.0                        # front face of the nose
YB = YG - 4.0 - 3.0                  # deck bolt pillars in the bay
BZ = ZT1 + 1.5                       # underside of the board
ROBOT_KG, STALL = 0.85, 17.0         # given: total mass for the trot check; servo torque at 6 V, kg.cm

def q1(th):                          # upper shin pivot
    return COXA + FEM * math.cos(math.radians(th)), KZ + FEM * math.sin(math.radians(th))

XQ0, ZQ0 = q1(TH0)

def bar(wp, th, z0):                 # bar frame (u along the bar, y, v up from it; bracket pivot at 0) -> leg frame
    return wp.rotate((0, 0, 0), (0, 1, 0), -th).translate((COXA, 0, z0))

def plate(u1, r0, r1, y0, y1):
    p = cq.Workplane("XZ").polyline([(0, -r0), (u1, -r1), (u1, r1), (0, r0)]).close().extrude(-(y1 - y0)).translate((0, y0, 0))
    return p.union(yc(0, 0, r0, y0, y1)).union(yc(u1, 0, r1, y0, y1))

def hexnut(x, y, z0, z1):            # pocket for an M3 nut, 5.7 across the flats
    return cq.Workplane("XY").polygon(6, 5.7 / math.cos(math.radians(30))).extrude(z1 - z0).translate((x, y, z0))

# ---------------------------------------------------------------- servos and discs
def servo_lift():                    # lies along the leg, shaft along y at the inner end
    return (box(COXA - OFF, COXA + L - OFF, -HY, HY, KZ - W / 2, KZ + W / 2)
            .union(yc(COXA, KZ, 6.0, HY, HY + HG)).union(yc(COXA, KZ, 6.0, -HY - HG, -HY)))

def horn_lift():
    return yc(COXA, KZ, HR, HY + HG, HY + ARM0).union(yc(COXA, KZ, HR, -HY - ARM0, -HY - HG))

def horn_hip():
    return zc(0, 0, HR, HC + HG, HC + ARM0).union(zc(0, 0, HR, -ARM0, -HG))

# ---------------------------------------------------------------- printed leg parts
def coxa():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -12, 12, ZT0, ZT1))
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW1, -12, 12, ZB0, ZB1))
    wall = box(XW0, XW1, -14, 14, ZB0, ZT1)
    shelf = rbox(XW0, XS1, -SHY, SHY, SH0, SH1, 2.0)
    lips = box(COXA + 11.5, XS1, HY + c, SHY, SH1, SH1 + 8.0).union(box(COXA + 11.5, XS1, -SHY, -HY - c, SH1, SH1 + 8.0))
    p = top.union(bot).union(wall).union(shelf).union(lips)
    for sy in (1.0, -1.0):                                                 # two lugs for the lower pivot, each tied back to the wall
        y0, y1 = sorted((sy * 11.0, sy * YBK))
        p = p.union(box(COXA - 5, COXA + 5, y0, y1, ZP2, SH0)).union(yc(COXA, ZP2, 5.5, y0, y1))
        y0, y1 = sorted((sy * 11.0, sy * 14.0))
        p = p.union(box(XW1 - 0.5, COXA - 4, y0, y1, ZB1, SH0))
    p = p.cut(rbox(COXA - 4, XS1 - 8, -10, 10, SH0 - 1, SH1 + 1, 3.0))     # lightening window in the shelf
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four horn screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for x in (XW1 + 2.8, XS1 - 4.0):                                       # ASSUMED: screws up into the lift servo's case
        for y in (-8.0, 8.0):
            p = p.cut(zc(x, y, 1.15, SH0 - 1, SH1 + 1))
    return p.cut(yc(COXA, ZP2, 1.7, -YBK - 1, YBK + 1))                    # lower pivot bolt

def upper_flat():
    k = plate(FEM, 11.0, 6.5, PY0, PY1).union(plate(FEM, 11.0, 6.5, -PY1, -PY0))
    k = k.union(rbox(HU0, HU1, -PY1, PY1, HV0, HV1, 1.0, "|Y"))
    for y0, y1 in ((PY0 - 1, PY1 + 1), (-PY1 - 1, -PY0 + 1)):
        k = k.cut(yc(0, 0, 4.0, y0, y1)).cut(yc(FEM, 0, 1.7, y0, y1))
        for j in range(4):
            a = math.radians(45 + 90 * j)
            k = k.cut(yc(7 * math.cos(a), 7 * math.sin(a), 1.15, y0, y1))
    return k

def link_flat(y0, y1):               # one lower link
    return plate(FEM, 4.5, 4.5, y0, y1).cut(yc(0, 0, 1.7, y0 - 1, y1 + 1)).cut(yc(FEM, 0, 1.7, y0 - 1, y1 + 1))

def lower_flat():
    return link_flat(PL0, PL1).union(link_flat(-PL1, -PL0))

def shin(th=None):
    xq, zq = q1(TH0 if th is None else th)
    fl = zq - S
    s = box(xq - COL, xq + COL, -COL, COL, fl + 17.0, zq + 6.0)
    s = s.union(yc(xq, zq, 6.0, -YBK, YBK)).union(yc(xq, zq - D, 5.0, -(PL0 - 0.2), PL0 - 0.2)).union(zc(xq, 0, 5.5, fl + 6.0, fl + 17.0))
    s = s.cut(yc(xq, zq, 1.7, -YBK - 1, YBK + 1)).cut(yc(xq, zq - D, 1.7, -PL0 - 1, PL0 + 1))
    zl = fl + (RA0 + RA1) / 2                                              # tool lock: M3 through the rail, nut slides in from the side
    return s.cut(xc(0, zl, 1.7, xq - 2, xq + COL + 1)).cut(box(xq + 1.5, xq + 4.2, -COL - 1, 2.9, zl - 2.9, zl + 2.9))

def rail_shin():
    fl = ZQ0 - S
    zl = fl + (RA0 + RA1) / 2
    return cc.dovetail_x(XQ0 + COL, 0, fl + RA0, fl + RA1).cut(xc(0, zl, 1.7, XQ0 + COL - 1, XQ0 + COL + RAIL_D + 1))

def boot():
    fl = ZQ0 - S
    return (zc(XQ0, 0, 8.5, fl + 8.5, fl + 17.0).union(cq.Workplane("XY").sphere(8.5).translate((XQ0, 0, fl + 8.5)))
            .cut(zc(XQ0, 0, 5.7, fl + 6.0, fl + 18.0)))

def pin_c():                         # lower pivot bolt on the bracket
    return yc(COXA, ZP2, 1.5, -PY1 - 2.4, PY1 + 2.4)

def pin_s():                         # the two pivot bolts in the shin
    return yc(XQ0, ZQ0, 1.5, -PY1 - 2.4, PY1 + 2.4).union(yc(XQ0, ZQ0 - D, 1.5, -PY1 - 2.4, PY1 + 2.4))

def from_baseline(sol):              # a baseline shin tool, moved from the baseline foot to this foot (drawn pose)
    return sol.translate((XQ0 - cc.XA, 0, (ZQ0 - S) - cc.FLOOR))

# ---------------------------------------------------------------- chassis (whole-robot axes, z as in the leg frame)
def tub():
    t = rbox(-XE, XE, -YG, YG, -3.0, 0.0, 4.0)
    for sx in (1.0, -1.0):
        for a, b in ((XI, XO), (XE - 4.0, XE)):                            # the two walls of a pair of hip pockets
            x0, x1 = sorted((sx * a, sx * b))
            t = t.union(box(x0, x1, -YG, YG, 0, HC))
        t = t.union(box(sx * XH - 6, sx * XH + 6, -(YIN - c), YIN - c, 0, HC))   # end stop between the two servos; a deck bolt runs down it
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YG - 4.0), sy * YG))
        t = t.union(box(-XI, XI, y0, y1, 0, HC)).union(zc(0, sy * YB, 3.5, 0, HC))   # bay side wall and its bolt pillar
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0, "|Z"))        # nose
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))    # stop under the nose rail
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * 5.0, sy * 15.0))
            t = t.cut(box(x0, x1, y0, y1, 5.0, HC - 7.0))                  # lead window from each pocket into the bay
            for z in (8.0, 24.0):                                          # ASSUMED: two screws per wall into the hip servo's case
                for a, b in ((XI, XO), (XE - 4.0, XE)):
                    u0, u1 = sorted((sx * a - sx, sx * b + sx))
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, u0, u1))
    for x, y in ((XH, 0.0), (-XH, 0.0), (0.0, YB), (0.0, -YB)):            # deck bolts: M3 from the top, nut trapped under the floor
        t = t.cut(zc(x, y, 1.7, -4.0, HC + 1)).cut(hexnut(x, y, -3.01, -0.4))
    zl = HC / 2 + 1                                                        # nose rail lock: M3 from the front, nut slot from above
    return t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))

def rail_nose():
    zl = HC / 2 + 1
    return cc.dovetail_x(NX, 0, 0.5, HC + 3.0).cut(xc(0, zl, 1.7, NX - 1, NX + RAIL_D + 1))

def deck():
    d = rbox(-XE, XE - 1, -YG, YG, HC, HC + 3.0, 4.0)
    bl, bw, hx, hy = BOARD
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):                                             # board posts stand on lugs just outside the tub's corners
            y0, y1 = sorted((sy * (YG - 3.0), sy * (hy / 2 + 4.5)))
            d = d.union(rbox(sx * hx / 2 - 4.5, sx * hx / 2 + 4.5, y0, y1, HC, HC + 3.0, 2.0)).union(zc(sx * hx / 2, sy * hy / 2, 3.5, HC + 3.0, BZ))
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            d = d.cut(zc(sx * hx / 2, sy * hy / 2, 1.7, HC - 1, BZ + 1)).cut(zc(sx * hx / 2, sy * hy / 2, 3.1, HC - 0.01, HC + 1.7))   # screw from below, head recessed
    d = d.cut(rbox(-10, 10, -12, 12, HC - 1, HC + 4, 3.0))                 # leads up to the board
    for x, y in ((XH, 0.0), (-XH, 0.0), (0.0, YB), (0.0, -YB)):
        d = d.cut(zc(x, y, 1.7, HC - 1, HC + 4))
    return d

def board():
    bl, bw, hx, hy = BOARD
    b = box(-bl / 2, bl / 2, -bw / 2, bw / 2, BZ, BZ + 1.6)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            b = b.cut(zc(sx * hx / 2, sy * hy / 2, 1.5, BZ - 1, BZ + 3))
    return b

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
LEG_BRACKET = ("coxa", "lift", "horn_lift", "pin_c")
LEG_SHIN = ("shin", "rail_shin", "boot", "pin_s")
LEG_MOVING = LEG_BRACKET + ("upper", "lower") + LEG_SHIN
PRINTED = (("tub", 1), ("deck", 1), ("coxa", 4), ("upper", 4), ("lower", 4), ("shin", 4))   # "lower" is the pair of links of one leg
COLOURS = dict(cc.COLOURS, lift=cc.COLOURS["knee"], horn_lift=cc.COLOURS["horn_knee"], upper=cc.COLOURS["link"], lower="#7fd0c4", pin_c="#8d9095", pin_s="#8d9095")
lc.ROUGH.update(horn_lift=0.15, pin_c=0.12, pin_s=0.12)

def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def ry_about(px, pz, deg):           # raises +x by deg about the y axis through (px, *, pz)
    a = math.radians(deg)
    cs, sn = math.cos(a), math.sin(a)
    return np.array([[cs, 0, -sn, px - cs * px + sn * pz], [0, 1, 0, 0], [sn, 0, cs, pz - sn * px - cs * pz], [0, 0, 0, 1.0]])

def shift(v):
    M = np.eye(4)
    M[:3, 3] = v
    return M

def pose(th):
    """Matrices that move the drawn-pose meshes of one leg (leg frame) to bar angle th."""
    xq, zq = q1(th)
    m = {n: np.eye(4) for n in LEG_BRACKET}
    m["upper"], m["lower"] = ry_about(COXA, KZ, th - TH0), ry_about(COXA, ZP2, th - TH0)
    m.update({n: shift((xq - XQ0, 0, zq - ZQ0)) for n in LEG_SHIN + ("hook",)})
    return m

def leg_matrices():
    """(name of the leg, leg -> robot matrix for the fixed parts, same for the parts that turn with the hip)"""
    out = []
    for xh, d, fr in ((XH, -1.0, "front"), (-XH, 1.0, "rear")):
        for sd, side in ((1.0, "left"), (-1.0, "right")):
            M = np.array([[0, d, 0, xh], [sd, 0, 0, sd * YH], [0, 0, 1, -FLOOR], [0, 0, 0, 1.0]])
            out.append((f"{fr} {side}", M, M @ rz(-SPLAY)))
    return out

def leg_items(extra_on=None):
    items = []
    for name, M, MR in leg_matrices():
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in LEG_MOVING]
        if extra_on and name == extra_on[0]:
            items.append((extra_on[1], MR))
    return items

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=horn_hip(), coxa=coxa(), lift=servo_lift(), horn_lift=horn_lift(), pin_c=pin_c(),
             upper=bar(upper_flat(), TH0, KZ), lower=bar(lower_flat(), TH0, ZP2), shin=shin(), rail_shin=rail_shin(), boot=boot(), pin_s=pin_s(),
             hook=from_baseline(cc.hook()), tub=tub(), rail_nose=rail_nose(), deck=deck(), board=board())
    files, info = {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"e8_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V)
    return s, files, info

def vol(a, b):
    A, B = a.val().BoundingBox(), b.val().BoundingBox()
    if A.xmax < B.xmin or B.xmax < A.xmin or A.ymax < B.ymin or B.ymax < A.ymin or A.zmax < B.zmin or B.zmax < A.zmin:
        return 0.0
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def leg_at(s, th, tools=False):
    """Solids of one leg (leg frame) at bar angle th."""
    xq, zq = q1(th)
    dq = (xq - XQ0, 0, zq - ZQ0)
    d = {n: s[n] for n in LEG_BRACKET}
    d["upper"], d["lower"] = bar(UPPER, th, KZ), bar(LOWER, th, ZP2)
    for n in LEG_SHIN + (("hook",) + tuple(TOOLS) if tools else ()):
        d[n] = (s[n] if n in s else TOOLS[n]).translate(dq)
    return d

def lift_sweep(s):
    """Bar angle swept in 5 degree steps past the design limits: what touches what."""
    out = {}
    carried = LEG_SHIN + ("hook",) + tuple(TOOLS)
    for th in range(-60, 61, 5):
        d = leg_at(s, th, tools=True)
        hits = []
        pairs = [(a, b) for a in ("upper", "lower") for b in ("coxa", "lift", "horn_lift")] + [("upper", "lower")]
        pairs += [(a, b) for a in carried for b in ("coxa", "lift", "horn_lift", "upper", "lower")]
        for a, b in pairs:
            if vol(d[a], d[b]) > 0.3:
                hits.append(f"{a}/{b}")
        out[th] = hits
    return out

def front_left(sol, swing=0.0):
    """A leg-frame solid placed as the front left leg, turned `swing` degrees forward of straight out."""
    return sol.rotate((0, 0, 0), (0, 0, 1), -swing).rotate((0, 0, 0), (0, 0, 1), 90).translate((XH, YH, 0))

def body_solids(s):
    b = {n: s[n] for n in ("tub", "deck", "board", "rail_nose")}
    hip = front_left(s["hip"])
    b["hip servo"] = hip
    b["other hip servos"] = hip.mirror("XZ").union(hip.mirror("YZ")).union(hip.mirror("XZ").mirror("YZ"))
    return b

def swing_check(s):
    """Front left leg turned about its hip at three bar angles: which swing angles touch the body or the rear left leg."""
    b = body_solids(s)
    out = {}
    for sw in range(-20, 91, 5):
        hits = set()
        for th in (TH0, TH_LO, TH_HI):
            d = leg_at(s, th)
            for a, sol in d.items():
                if a.startswith("pin"):
                    continue
                m = front_left(sol, sw)
                if m.val().BoundingBox().xmin < 0.25:                      # the rear left leg is this leg's mirror image in the plane X = 0
                    hits.add(f"{a}/rear leg at the same angle")
                for bn, bs in b.items():
                    if vol(m, bs) > 0.5:
                        hits.add(f"{a}/{bn}")
        out[sw] = sorted(hits)
    return out

def clashes(s):
    bad = []
    leg = dict({n: s[n] for n in LEG_MOVING + ("horn_hip", "hook")}, hip=s["hip"].rotate((0, 0, 0), (0, 0, 1), SPLAY))
    names = list(leg)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = vol(leg[a], leg[b])
            if v > 0.3:
                bad.append((a, b, round(v, 1)))
    body = body_solids(s)
    names = list(body)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            v = vol(body[a], body[b])
            if v > 0.3:
                bad.append((a, b, round(v, 1)))
    return bad

def clear_range(res, at=0):
    """Largest run of clear angles around `at` in a sweep result."""
    ks = sorted(res)
    lo = hi = min(ks, key=lambda k: abs(k - at))
    if res[lo]:
        return None
    while lo - 5 in res and not res[lo - 5]:
        lo -= 5
    while hi + 5 in res and not res[hi + 5]:
        hi += 5
    return lo, hi

def baseline_size():
    """Bounding box of the whole baseline robot in its drawn pose, no tools, for comparison."""
    hh, hk, hf = cc.horns()
    sb = dict(hip=cc.servo_hip(), knee=cc.servo_side(cc.COXA, cc.KZ), foot=cc.servo_side(cc.XA, cc.ZA), horn_hip=hh, horn_knee=hk, horn_foot=hf, coxa=cc.coxa(),
              link=cc.link(), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(), tub=cc.tub(), rail_nose=cc.rail_nose(), deck=cc.deck(), board=cc.board())
    V = {n: np.array([[v.x, v.y, v.z] for v in sol.val().tessellate(0.1, 0.3)[0]]) for n, sol in sb.items()}
    pts = [V[n] + [0, 0, -cc.FLOOR] for n in ("tub", "deck", "board", "rail_nose")]
    for name, M, MR in cc.leg_matrices():
        pts += [V[n] @ Mx[:3, :3].T + Mx[:3, 3] for n, Mx in [(n, M) for n in cc.LEG_FIXED] + [(n, MR) for n in cc.LEG_MOVING]]
    P = np.vstack(pts)
    return P.max(0) - P.min(0)

UPPER, LOWER = upper_flat(), lower_flat()
TOOLS = {}

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info = build()
    TOOLS.update(g_base=from_baseline(lg.base()), g_servo=from_baseline(lg.servo()), g_palm=from_baseline(lg.palm()),
                 g_finger_stow=from_baseline(lg.finger(lg.STOW)), g_finger_open=from_baseline(lg.finger(lg.OPEN)), g_finger_down=from_baseline(lg.finger(0.0)))
    sn = lambda th: math.sin(math.radians(th))
    cs = lambda th: math.cos(math.radians(th))
    foot_lo, foot_hi = KZ + FEM * sn(TH_LO) - S, KZ + FEM * sn(TH_HI) - S       # foot z in the leg frame at the two limits
    travel = foot_hi - foot_lo
    reach = lambda th: COXA + FEM * cs(th)                                      # hip axis to the foot, seen from above
    a = math.radians(SPLAY)
    fx, fy = XH + reach(TH0) * math.sin(a), YH + reach(TH0) * math.cos(a)
    top = BZ + 1.6 - FLOOR
    print(f"lift axis ({COXA:.0f}, {KZ:.0f}); lower pivot {D:.0f} below it; bars {FEM:.0f}; drawn bar angle {TH0:.1f} deg; floor {-FLOOR:.1f} below the hip servo's underside")
    print(f"chassis {2 * XE:.0f} long (+{NX + RAIL_D - XE:.0f} nose) x {2 * (YH + OFF):.0f} wide over the hip servos (tub {2 * YG:.0f} wide); hip axes {2 * XH:.0f} x {2 * YH:.0f} apart")
    print(f"  baseline: {2 * cc.XE:.0f} long (+{cc.NX + cc.RAIL_D - cc.XE:.0f} nose) x {2 * (cc.YH + OFF):.0f} wide; hip axes {2 * cc.XH:.0f} x {2 * cc.YH:.0f} apart")
    print(f"  middle bay {2 * XI:.0f} x {2 * (YG - 4):.0f} x {HC:.0f} mm inside (two 7 mm bolt pillars on its side walls)")
    print(f"feet at X +-{fx:.0f}, Y +-{fy:.0f}: stance {2 * fx:.0f} x {2 * fy:.0f} mm at {SPLAY:.0f} deg (baseline {2 * (cc.XH + cc.XA * math.sin(math.radians(cc.SPLAY))):.0f} x {2 * (cc.YH + cc.XA * math.cos(math.radians(cc.SPLAY))):.0f} at {cc.SPLAY:.0f} deg)")
    pts = []
    for n in ("tub", "deck", "board", "rail_nose"):
        pts.append(info[n][1] + [0, 0, -FLOOR])
    for name, M, MR in leg_matrices():
        for n, Mx in [(n, M) for n in LEG_FIXED] + [(n, MR) for n in LEG_MOVING]:
            V = info[n][1]
            pts.append(V @ Mx[:3, :3].T + Mx[:3, 3])
    P = np.vstack(pts)
    size = P.max(0) - P.min(0)
    bs = baseline_size()
    print(f"overall, drawn pose, no tools: {size[0]:.0f} long x {size[1]:.0f} wide x {size[2]:.0f} high (baseline, same measure: {bs[0]:.0f} x {bs[1]:.0f} x {bs[2]:.0f})")
    print(f"belly (tub underside) {BELLY:.0f} above the floor in the drawn pose; top of the board {top:.0f} (baseline {cc.BZ + 1.6 - cc.FLOOR:.0f})")
    print(f"foot travel: {travel:.1f} mm, from {-foot_lo:.1f} below to {foot_hi:.1f} above the hip servo's underside (bar {TH_LO:.0f} .. {TH_HI:.0f} deg)")
    print(f"  belly can be set from {-3 - ZB0:.1f} (resting on the four hip brackets' lower arms) to {-3 - foot_lo:.1f} mm; in the drawn pose a foot can lift {foot_hi - FLOOR:.0f} mm")
    th_rest = math.degrees(math.asin((ZB0 + S - KZ) / FEM))
    print(f"  resting on the floor: top of the board {BZ + 1.6 - ZB0:.1f}, tops of the shins {S + 6:.0f} above the floor; a foot can still lift {foot_hi - ZB0:.0f} mm (bar at {th_rest:.1f} deg)")
    print(f"  reach (hip axis to foot) changes with height: {reach(TH_LO):.1f} at the lowest foot, {reach(TH0):.1f} drawn, {reach(0):.1f} with level bars, {reach(TH_HI):.1f} at the highest")
    grams = base = 0.0
    for n, k in PRINTED:
        v, V = info[n]
        if n == "tub":
            v += info["rail_nose"][0]
        if n == "shin":
            v += info["rail_shin"][0]
        grams += k * v / 1000 * 1.01
        dim = V.max(0) - V.min(0)
        print(f"  {n:5s} {v / 1000:6.2f} cm3 = {v / 1000 * 1.01:5.1f} g nylon (x{k})   {dim[0]:.0f} x {dim[1]:.0f} x {dim[2]:.0f} mm")
    for n, k in (("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 4)):
        base += k * getattr(cc, n)().val().Volume() / 1000 * 1.01
    base += (cc.rail_nose().val().Volume() + 4 * cc.rail_shin().val().Volume()) / 1000 * 1.01
    print(f"  printed parts {grams:.0f} g solid nylon in 22 pieces of 6 kinds (baseline, same sum: {base:.0f} g in 14 pieces of 5 kinds)")
    print(f"  servos 8 x {SERVO_G:.0f} = {8 * SERVO_G:.0f} g (baseline 12 x {SERVO_G:.0f} = {12 * SERVO_G:.0f} g): {4 * SERVO_G:.0f} g and four servos saved; servos + printed {8 * SERVO_G + grams:.0f} g (baseline {12 * SERVO_G + base:.0f} g)")
    print("  extra hardware: 12 pivot bolts M3 x 55 with lock nuts (3 per leg)")
    kg = ROBOT_KG / 2
    tq = lambda th: kg * FEM / 10 * cs(th)
    print(f"lift servo, standing in a trot (2 feet down, {ROBOT_KG} kg, vertical load only): torque = {kg:.3f} kg x bar length x cos(bar angle), whatever the foot offset")
    print(f"  {tq(0):.2f} kg.cm with level bars (worst), {tq(TH0):.2f} in the drawn pose, {tq(TH_LO):.2f} at full height: {100 * tq(0) / STALL:.0f} % of {STALL:.0f} kg.cm at worst")
    print(f"  baseline knee, same load: {kg * (cc.XA - cc.COXA) / 10:.2f} kg.cm, so nothing is gained or lost in torque")
    r0 = reach(TH0)
    f1, s1 = r0 * (sn(SPLAY + 20) - sn(SPLAY - 20)), r0 * (cs(SPLAY - 20) - cs(SPLAY + 20))
    print(f"walking: the foot can only move on an arc about the hip. A 40 deg hip stroke centred on the drawn pose moves the body {f1:.0f} mm forward and {s1:.0f} mm sideways;")
    print(f"  centred on straight out it is {2 * r0 * sn(20):.0f} mm forward with a {r0 * (1 - cs(20)):.1f} mm bow. A three-servo leg draws a straight line.")
    print(f"  body freedoms with all four feet planted and not slipping: {6 - 4 * (3 - 2)} of 6 (three-servo legs: 6 of 6)")
    bad = clashes(s)
    print("clashes in the drawn pose:", bad if bad else "none")
    if "check" in sys.argv:
        res = lift_sweep(s)
        print(f"lift sweep with the hook and the baseline leg gripper (stowed, open, finger down) on the shin rail: clear over {clear_range(res, -25)} deg")
        for k, v in res.items():
            if v:
                print(f"  bar {k}: {', '.join(v)}")
        res = swing_check(s)
        print(f"hip swing, front left leg at bar angles {TH0:.0f}, {TH_LO:.0f}, {TH_HI:.0f}: clear over {clear_range(res, 30)} deg forward of straight out")
        for k, v in res.items():
            if v:
                print(f"  swing {k}: {', '.join(v)}")
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, sol in (("tub", s["tub"].union(s["rail_nose"])), ("deck", s["deck"]), ("hip_bracket", s["coxa"]), ("upper_bar", UPPER),
                   ("lower_link", link_flat(0.0, PL1 - PL0)), ("shin", s["shin"].union(s["rail_shin"]))):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"eight_servo_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    Z = (0.0, 0.0, -FLOOR)
    BODY = [(n, Z) for n in ("tub", "deck", "board", "rail_nose")]
    # --- 1: the whole robot
    t = (5, 0, 40)
    p1 = lc.shot("e8_1.png", files, BODY + leg_items(("front left", "hook")), cam=at(t, (0.74, 0.50, 0.44), 940), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # --- 2: one leg, drawn pose (leg frame; the hip servo at its real angle to the leg)
    HIPS = [("hip", rz(SPLAY)), ("horn_hip", None)]
    t = (48, 0, -6)
    view = (0.42, -0.82, 0.36)
    p2 = lc.shot("e8_2.png", files, HIPS + [(n, None) for n in LEG_MOVING], cam=at(t, view, 520), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # --- 3: the same leg at its two limits, side by side on one floor
    both = []
    for th, dx in ((TH_LO, -82.0), (TH_HI, 82.0)):
        m = dict(pose(th), hip=rz(SPLAY), horn_hip=np.eye(4))
        both += [(n, shift((dx, 0, 0)) @ m[n]) for n in LEG_FIXED + LEG_MOVING]
    t = (30, 0, (foot_lo + foot_hi + S) / 2 - 12)
    p3 = lc.shot("e8_3.png", files, both, cam=at(t, (0.10, -1.0, 0.24), 770), target=t, fov=24, colours=COLOURS, floor=foot_lo, spp=spp)
    # --- 4: pulled apart (the rear left leg, which lies across the picture)
    name, M, MR = leg_matrices()[2]
    lift_ = lambda n, dz: (n, (0.0, 0.0, -FLOOR + dz))
    hips = [(n, Mx) for _, Mx, _ in leg_matrices() for n in LEG_FIXED]
    off = dict(coxa=(26, 0, 0), pin_c=(26, 46, 0), lift=(58, 0, 0), horn_lift=(58, 0, 0), upper=(92, 0, 40), lower=(92, 0, -4), shin=(128, 0, 0),
               rail_shin=(128, 0, 0), pin_s=(128, 46, 0), boot=(128, 0, -22))
    apart = [lift_("tub", 0), lift_("rail_nose", 0), lift_("deck", 30), lift_("board", 52)] + hips + [(n, MR @ shift(v)) for n, v in off.items()]
    t = (-52, 92, 36)
    p4 = lc.shot("e8_4.png", files, apart, cam=at(t, (0.70, 0.50, 0.50), 1120), target=t, fov=24, colours=COLOURS, floor=-30.0, spp=spp)
    lc.sheet(os.path.join(HERE, "chassis_eight_servo.png"), "Variant: eight servos. Two per leg; a parallelogram keeps the shin upright",
             [f"Chassis {2 * XE:.0f} x {2 * (YH + OFF):.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} mm apart, belly {BELLY:.0f} mm and board {top:.0f} mm above the floor as drawn. Foot travel {travel:.0f} mm. "
              f"Servos 8 x {SERVO_G:.0f} = {8 * SERVO_G:.0f} g (baseline {12 * SERVO_G:.0f} g).",
              f"Lift servo standing in a trot at {ROBOT_KG} kg: {tq(0):.1f} of {STALL:.0f} kg.cm. The foot cannot move in or out on its own: reach is tied to height. Servo sizes and hole positions are assumed, as in the baseline."],
             [(p1, f"Whole robot, review colours\nLegs drawn {SPLAY:.0f} deg from straight out. A baseline hook tool on the front left foot rail."),
              (p2, "One leg\nThe lift servo lies along the leg between the bars. No servo and no lead beyond the hip bracket."),
              (p3, f"The same leg at its lowest (left) and highest (right) foot position\n{travel:.0f} mm apart on one floor. The shin stays vertical; the foot moves {reach(0) - reach(TH_LO):.0f} mm in and out on the way."),
              (p4, "Chassis and one leg pulled apart\nHip bracket, lift servo, driven upper bar, two lower links, foot piece, three pivot bolts.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket", COLOURS["coxa"]), ("upper bar (driven)", COLOURS["upper"]), ("lower links", COLOURS["lower"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tool", COLOURS["hook"]), ("servos", COLOURS["hip"]),
              ("pivot bolts", COLOURS["pin_c"]), ("board", COLOURS["board"])], cols=2)
    print("sheet written")
