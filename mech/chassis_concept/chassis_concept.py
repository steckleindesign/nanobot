"""Chassis and leg CONCEPT for a bus-servo Nanobot (2026-12-21). FOR REVIEW ONLY: nothing here is fitted or ordered.

Paul's brief (2026-12-21): a chassis that holds the main PCB and the hip servos, with the hips mounted by screws;
a hip-to-knee bracket, a knee-to-foot bracket and a foot piece; something at the front that carries tools (front
gripper, scoop); a foot piece that tools can be connected to.

Drawn for the Hiwonder LX-16A / HX-20L class of bus servo: a 45.2 x 24.7 mm box with the output on one face and a
free-turning idler on the opposite face, so every joint can be held on BOTH sides. Only the three catalogue sizes
are known. ASSUMED until a servo is on the desk: case height without the bosses (HC), shaft distance from the end
(OFF), horn disc size, and every screw-hole position in the servo case. All are parameters below.

Six printed parts:
  tub     chassis lower half. Each hip servo lies across the body in a pocket that grips its inner 21 mm on five
          faces; screws go through the pocket walls into the servo case. A cable channel runs down the middle.
          The nose at the front carries a tool rail.
  deck    chassis lid. Clamps the four hip servos from above (M3 + captive nuts) and carries the 100 x 60 mm board
          on four posts at the rev E hole pattern (92 x 52 mm), above the sweep of the hip brackets.
  coxa    hip-to-knee bracket. A C that takes the hip servo's horn on top and its idler underneath, with a shelf
          and a back wall that hold the knee servo standing on end.
  link    knee-to-foot bracket. Two side plates, one on the horns and one on the idlers of the knee and foot
          servos, joined by a hood over the top.
  shin    foot piece. A sleeve round the lower half of the foot servo, a leg, a push-on rubber tip, and a tool rail.
  (rail)  the tool rail is the same dovetail in five places: the nose and the four shins. One M3 screw locks a tool.

Axes of one leg: x = outward from the body, y = along the body, z = up. Hip axis = z axis, z = 0 = underside of the
hip servo's case. Whole robot: X forward, Y left, Z up from the floor.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python chassis_concept.py [spp] [check]
  -> chassis_concept_robot.png, chassis_concept_leg.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "leg_concept"))
import leg_concept as lc             # picture helpers only (shot, sheet, write_flat); it sets up Mitsuba
TMP = lc.TMP

# ---- servo: Hiwonder LX-16A / HX-20L (catalogue: 45.22 x 24.72 x 36.3 mm, 52-54 g) ----
L, W = 45.2, 24.7                    # case length and width (catalogue)
HC = 32.0                            # ASSUMED: case height between the two faces the shafts come out of
OFF = 11.0                           # ASSUMED: shaft centre from the nearer short end
HG, HT, HR = 1.5, 3.0, 10.0          # ASSUMED: gap case -> horn disc, disc thickness, disc radius (same for the idler)
SERVO_G = 54.0
# ---- layout ----
c = 0.3                              # clearance between a printed part and a servo case
T = 4.0                              # bracket arm and plate thickness
ARM0 = HG + HT                       # outer face of a horn disc above the case face
COXA, FEM, TIB, A = 35.0, 55.0, 90.0, 15.0   # hip->knee axis, knee->ankle axis, ankle->floor; link drawn this far above level
ZT0, ZT1 = HC + ARM0, HC + ARM0 + T  # coxa top arm
ZB0, ZB1 = -ARM0 - T, -ARM0          # coxa bottom arm and shelf
XW0, XW1 = 18.0, COXA - W / 2 - c    # coxa back wall (the hip servo's corner sweeps a 16.5 mm circle)
KZ = ZB1 + c + (L - OFF)             # knee axis height: the knee servo stands on the shelf
HY = HC / 2                          # knee and foot servos are centred on y = 0
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # link side plates
HV0, HV1 = 17.5, 20.5                # link hood, above the line joining the axes
XA, ZA = COXA + FEM * math.cos(math.radians(A)), KZ + FEM * math.sin(math.radians(A))
FLOOR = ZA - TIB
SZ0, SZ1 = ZA - (L - OFF) - c - 3.0, ZA - 13.0       # shin sleeve
COL = 7.0                            # half width of the shin's square leg
CZ0, CZ1 = FLOOR + 16.0, SZ0 - 12.0  # straight part of the leg
RAIL_R, RAIL_F, RAIL_D = 9.0, 14.0, 4.0              # tool rail: width at the root, at the face, depth
RZ0, RZ1 = CZ0 + 1.5, CZ1 - 1.0      # shin rail
XH, YH, SPLAY = 42.0, 42.0, 45.0     # hip axes: +-XH along the body, +-YH from the centre line; legs drawn turned out
YIN = YH - (L - OFF)                 # inner end of a hip servo, from the centre line
YG = YH - 13.0                       # the chassis ends here: the coxa arms (12 mm discs) turn outside it
XE = XH + W / 2 + c + 4.0            # front and back faces of the tub
NX = XE + 7.0                        # front face of the nose
BZ = ZT1 + 1.5                       # underside of the board
BOARD = (100.0, 60.0, 92.0, 52.0)    # rev E outline and hole pattern

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def rbox(x0, x1, y0, y1, z0, z1, r, axis="|Z"):
    return box(x0, x1, y0, y1, z0, z1).edges(axis).fillet(r)

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def yc(x, z, r, y0, y1):
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))

def xc(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def to_leg(wp):                      # link frame (u along the link, y, v up from it; knee axis at 0) -> leg frame
    return wp.rotate((0, 0, 0), (0, 1, 0), -A).translate((COXA, 0, KZ))

def dovetail_x(x0, y, z0, z1, sgn=1.0):
    """Tool rail standing on a face at x = x0, growing towards sgn * x, running along z."""
    pts = [(x0, y - RAIL_R / 2), (x0 + sgn * RAIL_D, y - RAIL_F / 2), (x0 + sgn * RAIL_D, y + RAIL_F / 2), (x0, y + RAIL_R / 2)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))

def slot_x(x0, y, z0, z1, sgn=1.0, g=0.25):
    """The matching slot in a tool, with clearance g."""
    pts = [(x0 - sgn * 0.1, y - RAIL_R / 2 - g), (x0 + sgn * (RAIL_D + g), y - RAIL_F / 2 - g),
           (x0 + sgn * (RAIL_D + g), y + RAIL_F / 2 + g), (x0 - sgn * 0.1, y + RAIL_R / 2 + g)]
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))

# ---------------------------------------------------------------- servos and horns
def servo_hip():
    return box(-(L - OFF), OFF, -W / 2, W / 2, 0, HC).union(zc(0, 0, 6.0, HC, HC + HG)).union(zc(0, 0, 6.0, -HG, 0))

def servo_side(x, z):                # shaft along y at the upper end, long end down; output on the +y face
    return (box(x - W / 2, x + W / 2, -HY, HY, z - (L - OFF), z + OFF)
            .union(yc(x, z, 6.0, HY, HY + HG)).union(yc(x, z, 6.0, -HY - HG, -HY)))

def horns():
    hip = zc(0, 0, HR, HC + HG, HC + ARM0).union(zc(0, 0, HR, -ARM0, -HG))
    side = lambda x, z: yc(x, z, HR, HY + HG, HY + ARM0).union(yc(x, z, HR, -HY - ARM0, -HY - HG))
    return hip, side(COXA, KZ), side(XA, ZA)

# ---------------------------------------------------------------- printed leg parts
def coxa():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -12, 12, ZT0, ZT1))
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW0, -12, 12, ZB0, ZB1))
    xs = COXA + W / 2 + c
    shelf = rbox(XW0 - 4, xs + 3.0, -19.5, 19.5, ZB0, ZB1, 3.0)
    wall = box(XW0, XW1, -14, 14, ZB0, ZT1)
    lips = (box(XW0, xs + 3.0, HY + c, 19.5, ZB1, ZB1 + 9).union(box(XW0, xs + 3.0, -19.5, -HY - c, ZB1, ZB1 + 9))
            .union(box(xs, xs + 3.0, -19.5, 19.5, ZB1, ZB1 + 9)))
    p = top.union(bot).union(shelf).union(wall).union(lips)
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four horn screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for y in (-8.0, 8.0):                                                  # ASSUMED: screws into the knee servo's case
        for z in (KZ - 10.0, KZ - 26.0):
            p = p.cut(xc(y, z, 1.15, XW0 - 1, XW1 + 1))
    return p

def side_plate(y0, y1):
    s = yc(0, 0, 11.0, y0, y1).union(yc(FEM, 0, 11.0, y0, y1)).union(box(0, FEM, y0, y1, -11, 11))
    return s.union(box(13, FEM - 13, y0, y1, 0, HV1))

def link():
    k = side_plate(PY0, PY1).union(side_plate(-PY1, -PY0))
    k = k.union(rbox(13, FEM - 13, -PY1, PY1, HV0, HV1, 1.2, "|X"))
    for u in (0.0, FEM):
        for y0, y1 in ((PY0 - 1, PY1 + 1), (-PY1 - 1, -PY0 + 1)):
            k = k.cut(yc(u, 0, 4.0, y0, y1))
            for j in range(4):
                a = math.radians(45 + 90 * j)
                k = k.cut(yc(u + 7 * math.cos(a), 7 * math.sin(a), 1.15, y0, y1))
    return to_leg(k)

def shin():
    wx, wy = W / 2 + c + 3.0, HY + c + 3.0
    s = rbox(XA - wx, XA + wx, -wy, wy, SZ0, SZ1, 3.0)
    taper = (cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=SZ0 - CZ1).rect(2 * wx, 2 * wy).loft()
             .translate((XA, 0, 0)))
    s = s.union(taper).union(box(XA - COL, XA + COL, -COL, COL, CZ0, CZ1)).union(zc(XA, 0, 5.5, FLOOR + 6.0, CZ0))
    s = s.cut(box(XA - W / 2 - c, XA + W / 2 + c, -HY - c, HY + c, SZ0 + 3.0, SZ1 + 1))
    for z in (ZA - 18.0, ZA - 30.0):                                       # ASSUMED: screws into the foot servo's case
        s = s.cut(xc(0, z, 1.15, XA - wx - 1, XA + wx + 1))
    zl = (RZ0 + RZ1) / 2                                                   # tool lock: M3 through the rail, nut in the leg
    s = s.cut(xc(0, zl, 1.7, XA - 2, XA + COL + 1)).cut(box(XA + 1.5, XA + 4.2, -2.9, 2.9, zl - 2.9, zl + COL + 1))
    return s

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return dovetail_x(XA + COL, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, XA + COL - 1, XA + COL + RAIL_D + 1))

def boot():
    return (zc(XA, 0, 8.5, FLOOR + 8.5, FLOOR + 17.0).union(cq.Workplane("XY").sphere(8.5).translate((XA, 0, FLOOR + 8.5)))
            .cut(zc(XA, 0, 5.7, FLOOR + 6.0, FLOOR + 18.0)))

def hook():                          # EXAMPLE of a leg tool: slides up the shin rail, one M3 screw
    x0 = XA + COL
    h = rbox(x0 + 0.2, x0 + 8.0, -10, 10, RZ0, RZ1, 1.5).cut(slot_x(x0, 0, RZ0 - 1, RZ1 + 1))
    h = h.union(box(x0 + 8.0, x0 + 30.0, -2.5, 2.5, RZ0, RZ0 + 6.0)).union(box(x0 + 25.0, x0 + 30.0, -2.5, 2.5, FLOOR + 5.0, RZ0 + 6.0))
    return h.union(box(x0 + 14.0, x0 + 30.0, -2.5, 2.5, FLOOR + 5.0, FLOOR + 10.0))

# ---------------------------------------------------------------- chassis (whole-robot axes, z as in the leg frame)
def tub():
    xi, xo = XH - W / 2 - c - 4.0, XH - W / 2 - c                          # the wall on the bay side of a front hip pocket
    t = rbox(-XE, XE, -YG, YG, -3.0, 0.0, 4.0)
    for sx in (1.0, -1.0):
        for a, b in ((xi, xo), (XE - 4.0, XE)):
            x0, x1 = sorted((sx * a, sx * b))
            t = t.union(box(x0, x1, -YG, YG, 0, HC))
        x0, x1 = sorted((sx * xo, sx * (XE - 4.0)))
        for sy in (1.0, -1.0):                                             # end stops for the two servos; the cable channel is between them
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, 0, HC))
    for sy in (1.0, -1.0):                                                 # side walls of the middle bay
        y0, y1 = sorted((sy * (YG - 4.0), sy * YG))
        t = t.union(box(-xi, xi, y0, y1, 0, HC))
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0, "|Z"))        # nose
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))    # stop under the nose rail
    for sx in (1.0, -1.0):                                                 # cable channel through the pocket walls into the bay
        x0, x1 = sorted((sx * (xi - 1), sx * (xo + 1)))
        t = t.cut(box(x0, x1, -(YIN - c - 3.0), YIN - c - 3.0, 4.0, HC - 6.0))
        for sy in (1.0, -1.0):                                             # ASSUMED: two screws per wall into the hip servo's case
            for z in (8.0, 24.0):
                for a, b in ((xi, xo), (XE - 4.0, XE)):
                    x0, x1 = sorted((sx * a - sx, sx * b + sx))
                    t = t.cut(xc(sy * (YIN + 12.0), z, 1.15, x0, x1))
    zl = HC / 2 + 1                                                        # nose rail lock: M3 from the front, nut slot from above
    t = t.cut(xc(0, zl, 1.7, XE + 1, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 4))
    return t

def rail_nose():
    zl = HC / 2 + 1
    return dovetail_x(NX, 0, 0.5, HC + 3.0).cut(xc(0, zl, 1.7, NX - 1, NX + RAIL_D + 1))

def deck():
    d = rbox(-XE, XE - 1, -YG, YG, HC, HC + 3.0, 4.0)
    bl, bw, hx, hy = BOARD
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            d = d.union(zc(sx * hx / 2, sy * hy / 2, 3.5, HC + 3.0, BZ))
            d = d.cut(zc(sx * hx / 2, sy * hy / 2, 1.7, HC - 1, BZ + 1))
        d = d.cut(rbox(sx * 14 - 9, sx * 14 + 9, -12, 12, HC - 1, HC + 4, 3.0))   # leads up to the board
    return d

def board():
    bl, bw, hx, hy = BOARD
    b = box(-bl / 2, bl / 2, -bw / 2, bw / 2, BZ, BZ + 1.6)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            b = b.cut(zc(sx * hx / 2, sy * hy / 2, 1.5, BZ - 1, BZ + 3))
    return b

def gripper():                       # EXAMPLE of a nose tool, placeholder shape: slides down the nose rail, one M3 screw
    zf = FLOOR + 6.0                                                       # jaws this far above the floor when standing
    g = rbox(NX + 0.2, NX + 9.0, -12, 12, 0.5, HC + 3.0, 1.5).cut(slot_x(NX, 0, -1, HC + 4))
    g = g.union(box(NX + 5.0, NX + 15.0, -10, 10, zf + 10, 2.0))                               # drop arm
    g = g.union(rbox(NX + 5.0, NX + 34.0, -24, 24, zf, zf + 14.0, 3.0))                         # palm
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 15.0, sy * 21.0))
        g = g.union(rbox(NX + 30.0, NX + 82.0, y0, y1, zf, zf + 14.0, 2.5))                    # jaws
    return g

def gripper_servo():
    zf = FLOOR + 6.0
    return box(NX + 16.0, NX + 36.0, -17, 17, zf + 14.0, zf + 40.0)       # an XL330-size servo (20 x 34 x 26)

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
LEG_MOVING = ("coxa", "knee", "horn_knee", "link", "foot", "horn_foot", "shin", "rail_shin", "boot")
PRINTED = ("tub", "deck", "coxa", "link", "shin")
COLOURS = dict(tub="#cfcbc2", deck="#b3aea3", board="#1d4a31", hip="#24272c", knee="#24272c", foot="#24272c", horn_hip="#c4c7cb", horn_knee="#c4c7cb",
               horn_foot="#c4c7cb", coxa="#e8891f", link="#1f9488", shin="#8a63cf", boot="#141416", rail_shin="#f2c230", rail_nose="#f2c230",
               gripper="#7fb2e5", gripper_servo="#24272c", hook="#7fb2e5")
LOOK = dict(COLOURS, tub="#8e4726", deck="#8e4726", coxa="#8e4726", link="#8e4726", shin="#8e4726", rail_shin="#8e4726", rail_nose="#8e4726",
            gripper="#e9e4d8", hook="#e9e4d8", horn_hip="#3a3d42", horn_knee="#3a3d42", horn_foot="#3a3d42")
lc.ROUGH.update(horn_hip=0.15, horn_knee=0.15, horn_foot=0.15, board=0.3, boot=0.5)

def leg_matrices():
    """(name of the leg, leg -> robot matrix for the fixed parts, same for the parts that turn with the hip)"""
    a = math.radians(-SPLAY)
    R = np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    out = []
    for xh, d, fr in ((XH, -1.0, "front"), (-XH, 1.0, "rear")):
        for sd, side in ((1.0, "left"), (-1.0, "right")):
            M = np.array([[0, d, 0, xh], [sd, 0, 0, sd * YH], [0, 0, 1, -FLOOR], [0, 0, 0, 1.0]])
            out.append((f"{fr} {side}", M, M @ R))
    return out

def leg_items(extra_on=None):
    items = []
    for name, M, MR in leg_matrices():
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in LEG_MOVING]
        if extra_on and name == extra_on[0]:
            items.append((extra_on[1], MR))
    return items

def build():
    hh, hk, hf = horns()
    s = dict(hip=servo_hip(), knee=servo_side(COXA, KZ), foot=servo_side(XA, ZA), horn_hip=hh, horn_knee=hk, horn_foot=hf, coxa=coxa(), link=link(),
             shin=shin(), rail_shin=rail_shin(), boot=boot(), hook=hook(), tub=tub(), rail_nose=rail_nose(), deck=deck(), board=board(),
             gripper=gripper(), gripper_servo=gripper_servo())
    files, info = {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"cc_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
    return s, files, info

def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def front_left(sol, swing=0.0):
    """A leg-frame solid placed as the front left leg, turned `swing` degrees forward of straight out."""
    return sol.rotate((0, 0, 0), (0, 0, 1), -swing).rotate((0, 0, 0), (0, 0, 1), 90).translate((XH, YH, 0))

def clashes(s):
    bad = []
    leg = ("hip", "horn_hip", "coxa", "knee", "horn_knee", "link", "foot", "horn_foot", "shin", "rail_shin", "boot", "hook")
    for i, a in enumerate(leg):
        for b in leg[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}):
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    body = ("tub", "deck", "board", "rail_nose", "gripper", "gripper_servo")
    for i, a in enumerate(body):
        for b in body[i + 1:]:
            if {a, b} in ({"tub", "rail_nose"},):
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    return bad

def swing_check(s):
    """Front left leg turned about its hip: which angles (forward of straight out) touch the body or the nose tool."""
    out = {}
    for sw in (-90, -75, -60, -45, -30, 0, 30, 45, 60, 75, 90):
        hits = []
        for a in ("coxa", "knee", "link", "foot", "shin"):
            m = front_left(s[a], sw)
            for b in ("tub", "deck", "board", "gripper", "gripper_servo"):
                if vol(m, s[b]) > 0.5:
                    hits.append(f"{a}/{b}")
        out[sw] = hits
    hip = front_left(s["hip"])
    out["hip servo in its pocket"] = [b for b in ("tub", "deck") if vol(hip, s[b]) > 0.5]
    return out

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 128
    s, files, info = build()
    a = math.radians(SPLAY)
    reach = XA                                                            # hip axis to the foot, seen from above
    fx, fy = XH + reach * math.sin(a), YH + reach * math.cos(a)
    top = BZ + 1.6 - FLOOR
    print(f"knee axis z {KZ:.1f}; ankle ({XA:.1f}, {ZA:.1f}); floor {-FLOOR:.1f} below the hip servo's underside")
    print(f"chassis {2 * XE:.0f} long (+{NX + RAIL_D - XE:.0f} nose) x {2 * (YH + OFF):.0f} wide over the hip servos; belly {-3 - FLOOR:.0f} above the floor; "
          f"top of the board {top:.0f} above the floor")
    print(f"feet at X +-{fx:.0f}, Y +-{fy:.0f}: stance {2 * fx:.0f} x {2 * fy:.0f} mm at {SPLAY:.0f} deg")
    grams = 0.0
    for n in PRINTED:
        v, lo, hi = info[n]
        k = 4 if n in ("coxa", "link", "shin") else 1
        grams += k * v / 1000 * 1.01
        print(f"  {n:5s} {v / 1000:6.2f} cm3 = {v / 1000 * 1.01:5.1f} g nylon (x{k})   {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm")
    print(f"  printed parts {grams:.0f} g solid nylon; 12 servos {12 * SERVO_G:.0f} g")
    bad = clashes(s)
    print("clashes in the drawn pose:", bad if bad else "none")
    if "check" in sys.argv:
        for k, v in swing_check(s).items():
            print(f"  swing {k}: {', '.join(v) if v else 'clear'}")
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"concept_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    Z = (0.0, 0.0, -FLOOR)
    BODY = [(n, Z) for n in ("tub", "deck", "board", "rail_nose")]
    TOOLS = [(n, Z) for n in ("gripper", "gripper_servo")]
    # --- sheet 1: the whole robot
    t = (10, 0, 48)
    r1 = lc.shot("cc_r1.png", files, BODY + TOOLS + leg_items(("front left", "hook")), cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    r2 = lc.shot("cc_r2.png", files, BODY + leg_items(), cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24, colours=LOOK, floor=0.0, spp=spp)
    t = (10, 0, 40)
    r3 = lc.shot("cc_r3.png", files, BODY + TOOLS + leg_items(("front left", "hook")), cam=at(t, (0.03, 1.0, 0.26), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    t = (0, 0, 62)
    lift = lambda n, dz: (n, (0.0, 0.0, -FLOOR + dz))
    hips = [(n, M) for _, M, _ in leg_matrices() for n in LEG_FIXED]
    r4 = lc.shot("cc_r4.png", files, [lift("tub", 0), lift("rail_nose", 0), lift("deck", 26), lift("board", 44)] + hips,
                 cam=at(t, (0.62, 0.58, 0.54), 800), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, "chassis_concept_robot.png"), "Concept: chassis with screwed-in hips, a tool rail on the nose and one on every foot",
             [f"Drawn for the Hiwonder LX-16A / HX-20L servo size. Chassis {2 * XE:.0f} x {2 * (YH + OFF):.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} mm apart, belly {-3 - FLOOR:.0f} mm and board {top:.0f} mm above the floor.",
              "Tool rails are yellow, example tools light blue (placeholder shapes, not designed). Servo hole positions are assumed until a servo is measured."],
             [(r1, "Whole robot, review colours\nGripper on the nose rail, hook on the front left foot rail."),
              (r2, "In one colour, no tools\nPrinted parts in the body colour, servos black."),
              (r3, "From the side\nThe nose tool hangs down to floor level; the body lowers to pick up."),
              (r4, "Chassis pulled apart\nHip servos lie across the tub; the deck clamps them and carries the board.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tools", COLOURS["gripper"]), ("servos", COLOURS["hip"]),
              ("board", COLOURS["board"])], cols=2)
    # --- sheet 2: one leg
    LEG = [(n, None) for n in LEG_FIXED + LEG_MOVING]
    t = (45, 0, 2)
    l1 = lc.shot("cc_l1.png", files, LEG, cam=at(t, (0.45, -0.80, 0.34), 560), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    up = dict(hip=(0, 0, 0), horn_hip=(0, 0, 0), coxa=(26, 0, 0), knee=(26, 0, 46), horn_knee=(26, 0, 46), link=(40, -62, 30), foot=(70, 0, 46),
              horn_foot=(70, 0, 46), shin=(70, 0, -4), rail_shin=(70, 0, -4), boot=(70, 0, -22))
    t = (70, -10, 12)
    l2 = lc.shot("cc_l2.png", files, [(n, v) for n, v in up.items()], cam=at(t, (0.45, -0.80, 0.34), 760), target=t, fov=24, colours=COLOURS, floor=FLOOR - 22, spp=spp)
    t = (XA + 8, 0, FLOOR + 30)
    l3 = lc.shot("cc_l3.png", files, [(n, None) for n in ("foot", "horn_foot", "shin", "rail_shin", "boot")] + [("hook", (26, 0, -14))],
                 cam=at(t, (0.72, -0.60, 0.28), 330), target=t, fov=24, colours=COLOURS, floor=FLOOR - 16, spp=spp)
    t = (22, 0, 14)
    l4 = lc.shot("cc_l4.png", files, [(n, None) for n in ("hip", "horn_hip", "coxa", "knee", "horn_knee")], cam=at(t, (0.50, -0.66, -0.52), 380), target=t, fov=24,
                 colours=COLOURS, floor=FLOOR - 600, spp=spp)
    lc.sheet(os.path.join(HERE, "chassis_concept_leg.png"), "Concept: one leg, every joint held on both sides",
             [f"Hip axis to knee axis {COXA:.0f} mm, knee to ankle {FEM:.0f} mm, ankle to floor {TIB:.0f} mm. The servo has an output disc on one face and a free-turning disc on the",
              "opposite face; each bracket bolts to both, so no joint hangs on a single shaft. Screws into the servo cases are drawn at assumed positions."],
             [(l1, "One leg\nThe hip servo stays in the chassis; the knee and foot servos stand on end."),
              (l2, "Pulled apart\nThree printed parts per leg, plus a push-on rubber tip."),
              (l3, "Foot piece and its tool rail\nA tool slides up the rail and one M3 screw locks it. The foot servo's spare socket can power it."),
              (l4, "Hip-to-knee bracket from below\nIt holds the hip servo's two discs and carries the knee servo on a shelf.")],
             [("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]), ("foot piece", COLOURS["shin"]), ("tool rail", COLOURS["rail_shin"]),
              ("example tool", COLOURS["hook"]), ("servos", COLOURS["hip"]), ("servo discs", COLOURS["horn_hip"])], cols=2)
    print("sheets written")
