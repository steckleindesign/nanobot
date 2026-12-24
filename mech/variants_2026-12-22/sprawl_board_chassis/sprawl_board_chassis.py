"""Round 2 variant "the circuit board is the chassis" (2026-12-22). FOR REVIEW ONLY: nothing is fitted or ordered.

The one idea: there is no printed tub and no deck. A new 1.6 mm main board is the top plate of the robot. The four
hip servos hang under its corners, lying across the body with the shaft vertical. Each ROW of two hip servos (front
row, rear row) is held by one short printed saddle: a 3 mm pad between the servo tops and the board, with two cheeks
down the servos' long sides. A thin printed belly pan is screwed to the same servos lower down and carries the nose
with its tool rail. The second 100 x 60 mm board rides 22 mm above the main board on four M3 hex pillars; the
pillars' studs go through the main board into captive nuts in the saddles, so the same four screws hold both.

What I chose where the task left it open, and why:
  board height   The board sits directly on the servo tops (3 mm pad), NOT above the hip brackets' top arms. Lifting
                 it over the arms would cost 7 mm of height. So the board cannot cover the hip axes: its edge runs
                 1.5 mm inside the sweep of the bracket arms, and the hip axes are set 43.5 mm out (baseline 42) so
                 that a straight 60 mm wide board just fits between them.
  board outline  116 x 60 mm with a 24 x 6 mm tab over the nose. Not longer than the saddles need: anything in front
                 of X = 58 beside the nose would be hit by a hip bracket turned straight ahead.
  saddles        Two bridging saddles (one per row) instead of four: fewer pieces, and each row of two servos becomes
                 one stiff cross-beam.
  legs           Hip bracket and knee-to-foot link are the BASELINE parts unchanged (knee servo standing on end on
                 the bracket's shelf). The foot piece is round 1's "servo as link" cup: the foot servo hangs from the
                 link's fork by its two discs and its case is the upper shin.

Servo orientations: hip lying flat across the body, shaft vertical, shaft at the outer end. Knee standing on end,
shaft along the body at the top, long end down. Foot hanging on end from the ankle, shaft along the body at the top,
long end down, case swinging with the shin.

Printed parts (5 different, 15 pieces): saddle x2, pan x1 (with the nose rail), hip bracket x4, link x4, foot piece x4.

ASSUMED, as in the baseline: servo case height, shaft offset, disc size, EVERY screw position in a servo case, and
here also where the servo's two sockets are (taken as the inner short end). The bus sockets on the board, the second
board and the screw heads are placeholders. Leads are not drawn. FR4 and nylon stiffness are typical book values.
Frames: leg frame as chassis_concept (x outward, y along the body, z up, hip axis = z axis, z = 0 = underside of the
hip servo). Chassis solids: X forward, Y left, same z. Thigh frame: knee axis at 0, u along the link. Shin frame:
ankle axis at 0, leg along -z. Pictures: Z up from the floor.
Angles: hip "swing" = degrees forward of straight out (front leg), drawn 45. Knee = link above level, drawn 15.
Ankle = shin leaning outward from vertical, drawn 0.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_board_chassis.py [spp] [check]
  -> sprawl_board_chassis.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "leg_servo_as_link"))
import chassis_concept as cc         # baseline constants, helpers and leg parts; importing builds nothing
import leg_servo_as_link as sl       # round 1: the cup foot piece, its rail and tip, and the range-walking helper
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, c, COXA, KZ, HY, RAIL_D, RAIL_F
lc = cc.lc
TMP = lc.TMP
SLUG = "sprawl_board_chassis"

# ---- layout ----
XH, YH, SPLAY = 42.0, 43.5, 45.0     # hip axes; YH is 1.5 more than the baseline so a 60 mm board clears the bracket arms
PAD = 3.0                            # saddle pad between the servo top and the board (room for a captive M3 nut)
BT = 1.6                             # board thickness
BZ = HC + c + PAD                    # underside of the main board
GAP2 = 22.0                          # second board this far above the main board
B2Z = BZ + BT + GAP2                 # underside of the second board
WALL = 3.0                           # saddle cheeks and pan lips
XS0, XS1 = XH - W / 2 - c - WALL, XH + W / 2 + c + WALL   # a servo row with its cheeks, along the body
BX, BY = 58.0, 30.0                  # main board half length and half width
NT, NW = 6.0, 12.0                   # nose block: thickness and half width
NX = XS1 + NT                        # front face of the nose = root of the nose rail
XN = (XS1 + NX) / 2                  # board screw into the nose
PANT, LIPH, RIMH = 2.0, 12.0, 6.0    # belly pan: plate, lips beside the servos, rims and end stops
CHZ0 = 18.0                          # saddle cheeks reach down to here
YIN = YH - (L - OFF)                 # inner end of a hip servo
SCREW_Y, SCREW_ZP, SCREW_ZS = YIN + 12.0, 8.0, 24.0       # ASSUMED case screws (as the baseline): pan lips low, saddle cheeks high
PILLARS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]    # second board's holes, 92 x 52 mm
XCI, XCO = XS0 + WALL + 3.4, XS1 - WALL - 3.4             # two more board screws per saddle, on the centre line
WIN = (XH - 4.5, XH + 4.5, -7.5, 7.5)                      # window in the saddle pad: the board's bus sockets hang through it
NUT_AF, NUT_T = 5.8, 2.2             # square M3 nut pocket
FEM, A = 55.0, 15.0                  # knee -> ankle, and the drawn knee angle (both as the baseline)
TIB = sl.TIB                         # ankle -> floor, 84 (the cup foot piece)
XA, ZA = COXA + FEM * math.cos(math.radians(A)), KZ + FEM * math.sin(math.radians(A))
FLOOR = ZA - TIB
MASS, RATING = 1.1, 17.0             # kg whole robot (from the brief), kg.cm servo at 6 V
NYLON = 1.01                         # g/cm3
E_FR4, G_FR4, S_FR4 = 22000.0, 4000.0, 340.0              # MPa, typical FR4: bending stiffness, in-plane shear, bending strength across the weave
E_NY, G_NY = 1700.0, 600.0           # MPa, typical printed nylon
STRAIN_OK = 500e-6                   # ASSUMED: usual limit for a populated board (ceramic capacitors, fine-pitch parts)
LAND = 3.0                           # ASSUMED: a landing loads the feet this many times the standing load

# ---------------------------------------------------------------- matrices
def Ry(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a), 0], [0, 1, 0, 0], [-math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

def ankle(al):
    return COXA + FEM * math.cos(math.radians(al)), KZ + FEM * math.sin(math.radians(al))

def KM(al):                          # thigh frame -> leg frame
    return Tr(COXA, 0, KZ) @ Ry(-al)

def SM(al, be):                      # shin frame -> leg frame
    xa, za = ankle(al)
    return Tr(xa, 0, za) @ Ry(-be)

def leg_M(sx, sy, th=SPLAY, dz=0.0, dx=0.0):
    """Leg frame -> robot, for the leg at corner (sx, sy) turned th degrees away from straight out (front legs: forward)."""
    return Tr(dx + sx * XH, sy * YH, dz) @ np.diag([sx, sy, 1.0, 1.0]) @ Rz(90.0 - th)

# ---------------------------------------------------------------- chassis parts (robot frame)
def saddle():
    """Front saddle; the rear one is its mirror image (the same part turned round)."""
    s = rbox(XS0, XS1, -BY, BY, CHZ0, BZ, 2.0)
    s = s.cut(box(XS0 + WALL, XS1 - WALL, -BY - 1, BY + 1, CHZ0 - 1, HC + c))                # leaves the pad and two cheeks
    for x0, x1 in ((XS0 + WALL, XS0 + WALL + 6.5), (XS1 - WALL - 6.5, XS1 - WALL)):         # bosses in the lead channel for two board screws
        s = s.union(box(x0, x1, -4.5, 4.5, 23.0, HC + c))
    s = s.cut(box(WIN[0], WIN[1], WIN[2], WIN[3], HC, BZ + 1))                               # window for the bus sockets
    for x, op in ((XCI, 1.0), (XCO, -1.0)):                                                  # M3 from above, nut slides in from the channel
        s = s.cut(zc(x, 0, 1.7, 22.0, BZ + 1))
        x0, x1 = sorted((x - op * NUT_AF / 2, x + op * 5.0))
        s = s.cut(box(x0, x1, -NUT_AF / 2, NUT_AF / 2, 26.0, 26.0 + NUT_T + 0.5))
    for x, y in PILLARS:
        if x > 0:                                                                            # pillar stud from above; the nut lies in a pocket closed by the servo top
            s = s.cut(zc(x, y, 1.7, HC, BZ + 1))
            s = s.cut(box(x - NUT_AF / 2, x + NUT_AF / 2, y - NUT_AF / 2, y + NUT_AF / 2, HC + c - 0.01, HC + c + NUT_T))
    for sy in (1.0, -1.0):                                                                   # ASSUMED: one screw per cheek into each servo case
        for x0, x1 in ((XS0, XS0 + WALL), (XS1 - WALL, XS1)):
            s = s.cut(xc(sy * SCREW_Y, SCREW_ZS, 1.15, x0 - 1, x1 + 1))
    return s

def pan():
    p = rbox(-XS1, XS1, -BY, BY, -PANT, LIPH, 2.0)
    p = p.cut(box(-XS0, XS0, -BY - 1, BY + 1, 0.0, LIPH + 1))                                # the bay between the two servo rows, open at the sides
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XS0 + WALL), sx * (XS1 - WALL)))
        p = p.cut(box(x0, x1, -BY - 1, BY + 1, 0.0, LIPH + 1))                               # the servo rows; what is left are four lips
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * (YIN - c - WALL), sy * (YIN - c)))
            p = p.union(box(x0, x1, y0, y1, 0.0, RIMH))                                      # end stop for each servo; the leads run between them
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (BY - 2.5), sy * BY))
        p = p.union(box(-XS0, XS0, y0, y1, 0.0, RIMH))                                       # rims along the bay
    p = p.union(rbox(XS1, NX, -NW, NW, -PANT, BZ, 1.5)).union(box(XS1 - 1, XS1 + 2, -NW, NW, -PANT, LIPH))   # nose, up to the board
    p = p.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -PANT, 0.5))                   # stop under the nose rail
    p = p.cut(zc(XN, 0, 1.7, BZ - 12.0, BZ + 1)).cut(box(XN - NUT_AF / 2, XN + NUT_AF / 2, -NUT_AF / 2, NW + 1, BZ - 7.0, BZ - 7.0 + NUT_T + 0.5))   # board screw into the nose
    zl = 14.0                                                                                # nose rail lock: M3 from the front, nut slides in from the side
    p = p.cut(xc(0, zl, 1.7, XS1 + 0.5, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -NW - 1, 2.9, zl - 2.9, zl + 2.9))
    for sx in (1.0, -1.0):                                                                   # ASSUMED: one screw per lip into each servo case
        for sy in (1.0, -1.0):
            for a, b in ((XS0, XS0 + WALL), (XS1 - WALL, XS1)):
                x0, x1 = sorted((sx * a, sx * b))
                p = p.cut(xc(sy * SCREW_Y, SCREW_ZP, 1.15, x0 - 1, x1 + 1))
    return p

def rail_nose():
    return cc.dovetail_x(NX, 0, 0.5, BZ - 0.3).cut(xc(0, 14.0, 1.7, NX - 1, NX + RAIL_D + 1))

def board_blank():
    return rbox(-BX, BX, -BY, BY, BZ, BZ + BT, 3.0).union(rbox(BX - 4, NX, -NW, NW, BZ, BZ + BT, 2.0))

def board():
    b = board_blank()
    for x, y in PILLARS + [(sx * xx, 0.0) for sx in (1, -1) for xx in (XCI, XCO)] + [(XN, 0.0)]:
        b = b.cut(zc(x, y, 1.6, BZ - 1, BZ + BT + 1))
    return b

def board2():                        # the existing 100 x 60 mm outline and hole pattern
    return cc.board().translate((0, 0, B2Z - cc.BZ))

def pillars():                       # four M3 hex pillars, 22 mm; their studs are the saddle screws
    p = None
    for x, y in PILLARS:
        k = cq.Workplane("XY").polygon(6, 6.35).extrude(GAP2).translate((x, y, BZ + BT))
        p = k if p is None else p.union(k)
    return p

def screws():                        # heads of the five other board screws (placeholders)
    p = None
    for x, y in [(sx * xx, 0.0) for sx in (1, -1) for xx in (XCI, XCO)] + [(XN, 0.0)]:
        k = zc(x, y, 2.75, BZ + BT, BZ + BT + 1.8)
        p = k if p is None else p.union(k)
    return p

def sockets():                       # PLACEHOLDER: one bus socket per leg on the board's underside, in the saddle windows
    p = None
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            x0, x1 = sorted((sx * (XH - 3.5), sx * (XH + 3.5)))
            y0, y1 = sorted((sy * 1.0, sy * 6.5))
            k = box(x0, x1, y0, y1, BZ - 7.0, BZ)
            p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- parts, each in its own frame
FRAME = dict(hip="fixed", horn_hip="leg", coxa="leg", knee="leg", horn_knee="leg", link="thigh", horn_foot="thigh",
             foot="shin", shin="shin", rail_shin="shin", boot="shin")
G_LEG = ("horn_hip", "coxa", "knee", "horn_knee")
G_THIGH = ("link", "horn_foot")
G_SHIN = ("foot", "shin", "rail_shin", "boot")
MOVING = G_LEG + G_THIGH + G_SHIN
BODY = ("pan", "rail_nose", "saddle_f", "saddle_r", "sockets", "board", "screws", "pillars", "board2")
PRINTED = (("saddle", "saddle_f", 2), ("pan", "pan", 1), ("coxa", "coxa", 4), ("link", "link", 4), ("shin", "shin", 4))
STEEL, IVORY = "#8d9095", "#e9e4d8"
COLOURS = dict(cc.COLOURS, pan=cc.COLOURS["tub"], saddle_f=cc.COLOURS["deck"], saddle_r=cc.COLOURS["deck"], board2="#3f7d58", pillars=STEEL, screws=STEEL,
               sockets=IVORY)
lc.ROUGH.update(pillars=0.15, screws=0.12, board2=0.3, sockets=0.3)

def parts():
    sf = saddle()
    link = cc.link().translate((-cc.COXA, 0, -cc.KZ)).rotate((0, 0, 0), (0, 1, 0), cc.A)    # the baseline link, back in its own frame
    return dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=cc.coxa(), knee=cc.servo_side(COXA, KZ), horn_knee=sl.discs(COXA, KZ),
                link=link, horn_foot=sl.discs(FEM, 0.0), foot=sl.servo_shin(), shin=sl.shin(), rail_shin=sl.rail_shin(), boot=sl.boot(),
                pan=pan(), rail_nose=rail_nose(), saddle_f=sf, saddle_r=sf.mirror("YZ"), sockets=sockets(), board=board(), screws=screws(),
                pillars=pillars(), board2=board2())

def leg_solids(P, al=A, be=0.0):
    """One leg's solids in the leg frame with the knee at al and the ankle at be."""
    xa, za = ankle(al)
    out = {}
    for n, f in FRAME.items():
        s = P[n]
        if f == "thigh":
            s = s.rotate((0, 0, 0), (0, 1, 0), -al).translate((COXA, 0, KZ))
        elif f == "shin":
            s = s.rotate((0, 0, 0), (0, 1, 0), -be).translate((xa, 0, za))
        out[n] = s
    return out

def place_fl(sol, th=SPLAY):         # a leg-frame solid placed as the front left leg
    return sol.rotate((0, 0, 0), (0, 0, 1), 90.0 - th).translate((XH, YH, 0))

def robot_items(al=A, be=0.0, th=SPLAY, dz=-FLOOR, dx=0.0, body=BODY):
    items = [(n, (dx, 0.0, dz)) for n in body]
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            MR = leg_M(sx, sy, th, dz, dx)
            items.append(("hip", leg_M(sx, sy, 0.0, dz, dx)))
            items += [(n, MR) for n in G_LEG] + [(n, MR @ KM(al)) for n in G_THIGH] + [(n, MR @ SM(al, be)) for n in G_SHIN]
    return items

def mesh(sol, tol=0.03, ang=0.15):
    vs, ts = sol.val().tessellate(tol, ang)
    return np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)

def extent(PTS, items):
    Q = np.vstack([mv(M if np.ndim(M) == 2 else Tr(*M), PTS[n]) for n, M in items])
    return Q.min(0), Q.max(0)

# ---------------------------------------------------------------- clash checks
vol = sl.vol                         # intersection volume, with a bounding-box test first
OK_PAIRS = ({"shin", "rail_shin"}, {"shin", "boot"})

def leg_hits(S, th, statics, lim=0.5):
    """S: one leg's solids in the leg frame. First clash of the leg with itself or, as the front left leg at swing th,
    with the chassis solids `statics` and its own hip servo. None if clear."""
    groups = (("hip",) + G_LEG, G_THIGH, G_SHIN)
    for i, ga in enumerate(groups):
        for gb in groups[i + 1:]:
            for a in ga:
                for b in gb:
                    if {a, b} not in OK_PAIRS and vol(S[a], S[b]) > lim:
                        return f"{a}/{b}"
    own = place_fl(S["hip"], 0.0)
    for a in MOVING:
        m = place_fl(S[a], th)
        if a not in ("horn_hip",) and vol(m, own) > lim:
            return f"{a}/own hip servo"
        for b, sb in statics.items():
            if vol(m, sb) > lim:
                return f"{a}/{b}"
    return None

def body_clashes(P):
    bad = []
    ok = ({"pan", "rail_nose"},)
    for i, a in enumerate(BODY):
        for b in BODY[i + 1:]:
            if {a, b} not in ok:
                v = vol(P[a], P[b])
                if v > 0.5:
                    bad.append((a, b, round(v, 1)))
    for sx in (1, -1):
        for sy in (1, -1):
            h = P["hip"].rotate((0, 0, 0), (0, 0, 1), 90.0).translate((XH, YH, 0))
            h = h.mirror("XZ") if sy < 0 else h
            h = h.mirror("YZ") if sx < 0 else h
            for b in BODY:
                v = vol(h, P[b])
                if v > 0.5:
                    bad.append((f"hip servo {sx:+d}{sy:+d}", b, round(v, 1)))
    return bad

def other_hips(P):
    out = None
    for sx, sy in ((1, -1), (-1, 1), (-1, -1)):
        h = P["hip"].union(P["horn_hip"]).rotate((0, 0, 0), (0, 0, 1), 90.0).translate((XH, YH, 0))
        h = h.mirror("XZ") if sy < 0 else h
        h = h.mirror("YZ") if sx < 0 else h
        out = h if out is None else out.union(h)
    return out

def crossing(PTS, axis, sgn):
    """First swing angle, walking from the drawn pose, at which the front left leg (drawn pose) reaches the robot's
    centre plane: axis 1 = Y = 0 (the other front leg's side), axis 0 = X = 0 (the rear leg's side)."""
    th = SPLAY
    while abs(th - SPLAY) < 170:
        MR = leg_M(1, 1, th)
        lo = min(mv(MR @ (KM(A) if FRAME[n] == "thigh" else SM(A, 0) if FRAME[n] == "shin" else np.eye(4)), PTS[n])[:, axis].min() for n in MOVING)
        if lo < 0:
            return th
        th += sgn
    return None

# ---------------------------------------------------------------- searches over the knee and ankle angles
def pose_numbers(PTS, al, be, z_still):
    """Heights for one pose, in the leg frame. z_still = (lowest, highest) point of everything that does not move with the knee."""
    K, S = KM(al), SM(al, be)
    zb = mv(S, PTS["boot"])[:, 2]
    zt = np.concatenate([mv(K, PTS[n])[:, 2] for n in G_THIGH])
    zs = np.concatenate([mv(S, PTS[n])[:, 2] for n in G_SHIN if n != "boot"])
    floor = zb.min()
    xa, za = ankle(al)
    xf = xa + (TIB - 8.5) * math.sin(math.radians(be))                    # centre of the tip's ball = where the load acts
    return dict(al=al, be=be, floor=floor, low=min(z_still[0], zt.min()) - floor, low_shin=zs.min() - floor, top=max(z_still[1], zt.max(), zs.max(), zb.max()) - floor,
                legtop=max(zt.max(), zs.max(), zb.max()) - floor, arm_knee=xf - COXA, arm_ankle=xf - xa, reach=xf)

def search(PTS, z_still, krange, arange, valid):
    """Grid search, 1 degree. Returns (lowest crouch, tallest stand); each is checked with the solids before it is accepted."""
    crouch, stand = [], []
    for al in range(int(math.ceil(krange[0])), int(krange[1]) + 1):
        for be in range(int(math.ceil(arange[0])), int(arange[1]) + 1):
            r = pose_numbers(PTS, al, be, z_still)
            tk4, ta4 = MASS / 4 * abs(r["arm_knee"]) / 10, MASS / 4 * abs(r["arm_ankle"]) / 10
            tk2, ta2 = 2 * tk4, 2 * ta4
            r.update(tk4=tk4, ta4=ta4, tk2=tk2, ta2=ta2, belly=-PANT - r["floor"])
            if r["reach"] < COXA:                                         # keep the feet outside the hip brackets
                continue
            if r["low"] >= 5.0 and r["low_shin"] >= 1.5 and tk4 <= RATING and ta4 <= RATING:
                crouch.append(((round(r["top"], 1), round(tk4, 2)), r))
            if r["low"] >= 5.0 and tk2 <= RATING / 2 and ta2 <= RATING / 2:
                stand.append(((-round(r["belly"], 1), round(tk2, 2)), r))
    out = []
    for cands in (crouch, stand):
        cands.sort(key=lambda kv: kv[0])
        pick, tried = None, 0
        for _, r in cands:
            tried += 1
            if valid(r["al"], r["be"]) is None:
                pick = r
                break
            if tried >= 60:
                break
        out.append((pick, tried, len(cands)))
    return out

# ---------------------------------------------------------------- the board as structure
def board_numbers(P):
    area = board_blank().val().Volume() / BT
    slab = box(-200, 200, -200, 200, BZ - 0.2, BZ)
    pad = sum(vol(P[n], slab) for n in ("saddle_f", "saddle_r")) / 0.2
    nose = vol(P["pan"], slab) / 0.2
    win = 2 * (WIN[1] - WIN[0]) * (WIN[3] - WIN[2])
    return dict(area=area, pad=pad, nose=nose, win=win, free_under=area - pad - nose, bay=2 * XS0 * 2 * BY)

def structure(fx, fy):
    """Two diagonal feet carry the robot (trot, or a landing on two feet). Each servo row with its saddle and pan lips is
    taken as a stiff cross-beam; the bay between the rows (span 2 * XS0) has to carry the twist and the bending."""
    F = MASS * 9.81 / 2
    span, b, t = 2 * XS0, 2 * BY, BT
    T = F * fy                                                            # twist between the rows: the two feet are on opposite sides
    M = F * (fx - XS0)                                                    # bending at the edge of the bay; the legs' own weight would reduce it, ignored
    J, I, Z = b * t ** 3 / 3, b * t ** 3 / 12, b * t ** 2 / 6
    alone = dict(twist=math.degrees(T * span / (G_FR4 * J)), tau=3 * T / (b * t ** 2), sig=M / Z, sag=M * span ** 2 / (8 * E_FR4 * I))
    alone["strain"] = max(alone["sig"] / E_FR4, alone["tau"] / G_FR4 / 2)  # largest stretch at the surface: bending, or half the shear angle
    h = (BZ + t / 2) + PANT / 2                                           # board mid-plane to pan mid-plane
    V, N = T / h, M / h                                                   # in-plane shear and in-plane pull in each skin
    ab, ap = b * t, b * PANT
    both = dict(V=V, N=N, tau_b=V / ab, sig_b=N / ab, tau_p=V / ap, sig_p=N / ap, twist=math.degrees((V * span / (G_FR4 * ab) + V * span / (G_NY * ap)) / h))
    both["strain"] = max(both["sig_b"] / E_FR4, both["tau_b"] / G_FR4 / 2)
    both["buckle"] = math.pi ** 2 * E_NY * (b * PANT ** 3 / 12) / span ** 2   # pan plate alone as a strut between the rows, rims ignored
    return dict(F=F, T=T, M=M, span=span, h=h, alone=alone, both=both)

def gripper_fit(S):
    """The baseline leg gripper, unchanged, on this shin (drawn pose). Done in the BASELINE's leg frame: this leg is moved there."""
    import leg_gripper_concept as lg
    D = (cc.XA - XA, 0.0, cc.FLOOR - FLOOR)
    mine = {n: S[n].translate(D) for n in ("knee", "link", "horn_foot", "foot", "shin", "rail_shin")}
    g = dict(g_servo=lg.servo(), g_base=lg.base(), g_palm=lg.palm())
    a_empty = lg.close_on(g["g_palm"], 30, (g["g_base"], mine["shin"]))
    bad = []
    for a, sa in g.items():
        for b, sb in mine.items():
            if {a, b} != {"g_palm", "shin"} and vol(sa, sb) > 0.3:
                bad.append((a, b, round(vol(sa, sb), 1)))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 3):
        f = lg.finger(ang)
        for b, sb in mine.items():
            if vol(f, sb) > 0.3:
                bad.append((f"finger at {ang}", b, round(vol(f, sb), 1)))
    return a_empty, bad

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    P = parts()
    files, PTS, VOL = {}, {}, {}
    for n, sol in P.items():
        V, F = mesh(sol)
        files[n] = os.path.join(TMP, f"sbc_{n}.ply")
        lc.write_flat(files[n], V, F)
        PTS[n] = V[ConvexHull(V).vertices]
        VOL[n] = sol.val().Volume()
    S0 = leg_solids(P)
    statics = {n: P[n] for n in ("pan", "rail_nose", "saddle_f", "saddle_r", "board", "screws", "pillars", "board2")}
    statics["another hip servo"] = other_hips(P)
    between = box(-BX, BX, -BY, BY, BZ + BT, B2Z)                         # where the main board's components live
    a45 = math.radians(SPLAY)
    fx, fy = XH + XA * math.sin(a45), YH + XA * math.cos(a45)
    # ---- sizes
    lo, hi = extent(PTS, robot_items())
    ch = [(n, (0.0, 0.0, -FLOOR)) for n in BODY] + [("hip", leg_M(sx, sy, 0.0, -FLOOR)) for sx in (1, -1) for sy in (1, -1)]
    clo, chi = extent(PTS, ch)
    llo, lhi = extent(PTS, [(n, np.eye(4)) for n in G_LEG] + [(n, KM(A)) for n in G_THIGH] + [(n, SM(A, 0)) for n in G_SHIN])
    belly = -PANT - FLOOR
    body_top = max(P[n].val().BoundingBox().zmax for n in BODY) - FLOOR
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools)")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.0f} mm (pan, saddles, four hip servos, both boards, nose rail; baseline 128 x 106 x 47 with one board)")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm between foot centres, legs turned out {SPLAY:.0f} deg; hip axes at X +-{XH:.1f}, Y +-{YH:.1f}")
    print(f"belly: {belly:.1f} mm (belly pan); the hip brackets' lower arms hang {cc.ZB0 - FLOOR:.1f} mm above the floor, as in the baseline")
    print(f"body top: {body_top:.1f} mm (top of the second board, bare); main board top {BZ + BT - FLOOR:.1f} mm (baseline main board 89, with a second board 113)")
    print(f"leg top: {lhi[2] - FLOOR:.1f} mm (hood of the knee-to-foot link)")
    print(f"leg height: {lhi[2] - llo[2]:.0f} mm tall (tip to link hood) in the drawn pose; the same leg is {lhi[0] - llo[0]:.0f} long from the hip axis side and {lhi[1] - llo[1]:.0f} wide")
    # ---- printed
    grams, pieces, gleg = 0.0, 0, 0.0
    for label, n, k in PRINTED:
        v = VOL[n] + (VOL["rail_nose"] if n == "pan" else VOL["rail_shin"] if n == "shin" else 0.0)
        bb = P[n].val().BoundingBox()
        grams, pieces = grams + k * v / 1000 * NYLON, pieces + k
        gleg += v / 1000 * NYLON if k == 4 else 0.0
        print(f"  {label:6s} {v / 1000 * NYLON:5.1f} g nylon (x{k})   {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm")
    gch = grams - 4 * gleg
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, whole robot (baseline 342 g in 14); per leg {gleg:.1f} g in 3 pieces (baseline 61.0); "
          f"chassis {gch:.1f} g in 3 pieces (baseline tub + deck 98.0 g in 2). 12 servos {12 * cc.SERVO_G:.0f} g")
    # ---- the board
    bn = board_numbers(P)
    print(f"board outline: {2 * BX:.0f} x {2 * BY:.0f} mm rectangle, 3 mm corner radius, plus a {2 * NW:.0f} x {NX - BX:.1f} mm tab over the nose; area {bn['area'] / 100:.1f} cm2 (old board 60.0)")
    print(f"  board area taken by the hip mounts: the two saddle pads cover {bn['pad'] / 100:.1f} cm2 of the UNDERSIDE and the nose {bn['nose'] / 100:.1f}; "
          f"free underside {bn['free_under'] / 100:.1f} cm2, nearly all of it the {2 * XS0:.0f} x {2 * BY:.0f} mm bay between the servo rows ({bn['bay'] / 100:.1f} cm2, {BZ:.0f} mm deep)")
    print(f"  the top side stays free ({bn['area'] / 100:.1f} cm2) except four pillars and five screw heads, with {GAP2:.0f} mm of height under the second board")
    print(f"  bracket sweeps take nothing off this outline, they SET it: the board edge is {YH - 12.0 - BY:.1f} mm inside the bracket arms' sweep, so it cannot be wider than "
          f"{2 * BY:.0f} mm at the hips or cover the hip axes; a board lifted over the arms could, but would sit {cc.ZT1 + 1.5 - BZ:.1f} mm higher")
    print(f"  both sides together: {(bn['area'] + bn['free_under']) / 100:.0f} cm2 for components against 120 on the old two-sided 100 x 60 board")
    print(f"  wiring: one bus lead per leg; the hip servo's inner end is about {math.hypot(HC / 2 - (BZ - 7.0), YIN - 6.5) + 10:.0f} mm of lead from its socket under the board "
          f"(ASSUMED socket positions); the knee and foot servos chain on as in any design")
    st = structure(fx, fy)
    al_, bo_ = st["alone"], st["both"]
    print(f"board as structure, robot {MASS} kg on two diagonal feet ({st['F']:.1f} N each, feet {fy:.0f} mm off the centre line): "
          f"free span between the servo rows {st['span']:.1f} mm; twist {st['T'] / 1000:.2f} N.m, bending {st['M'] / 1000:.2f} N.m")
    print(f"  1.6 mm board ALONE over that span: twists {al_['twist']:.1f} deg, sags {al_['sag']:.2f} mm, surface stress {al_['sig']:.0f} MPa bending + {al_['tau']:.0f} MPa shear, "
          f"stretch {al_['strain'] * 1e6:.0f} microstrain standing; x{LAND:.0f} for a landing = {LAND * al_['twist']:.0f} deg and {LAND * al_['strain'] * 1e6:.0f} microstrain "
          f"(limit taken {STRAIN_OK * 1e6:.0f}; FR4 breaks near {S_FR4:.0f} MPa). It would not break, but it is far too soft and would crack parts: NOT believable alone")
    print(f"  board + belly pan as two skins {st['h']:.1f} mm apart: each skin carries {bo_['V']:.0f} N shear and {bo_['N']:.0f} N pull in its own plane; board {max(bo_['tau_b'], bo_['sig_b']):.2f} MPa, "
          f"{bo_['strain'] * 1e6:.0f} microstrain, twist {bo_['twist']:.3f} deg; pan {max(bo_['tau_p'], bo_['sig_p']):.2f} MPa, buckles at {bo_['buckle']:.0f} N. "
          f"Landing x{LAND:.0f}: {LAND * bo_['V']:.0f} N. Believable, IF the pan is treated as structure (eight case screws) and the servo cases as the webs between the skins")
    # ---- clashes in the drawn pose
    bad = body_clashes(P)
    hit = leg_hits(S0, SPLAY, dict(statics, between_boards=between))
    print("clashes in the drawn pose: chassis", bad if bad else "none", "; front left leg against itself, the chassis and the space between the boards:", hit or "none")
    # ---- torque
    tq = MASS / 2 * (XA - COXA) / 10
    print(f"knee torque: {tq:.2f} kg.cm standing in a trot (0.55 kg x {XA - COXA:.1f} mm), {100 * tq / RATING:.0f} % of {RATING:.0f} kg.cm; ankle about zero (tip under the ankle axis)")
    # ---- ranges
    f0, w0, f1, w1 = sl.clear_range(lambda th: leg_hits(S0, th, statics), SPLAY, -170.0, 190.0)
    print(f"hip swing: {f1 - SPLAY:.0f} deg forward and {SPLAY - f0:.0f} deg backward of the drawn pose, front left leg against the chassis and boards "
          f"(clear from {f0:.0f} to {f1:.0f} deg forward of straight out). Stops: forward {w1}, backward {w0}")
    g0, v0, g1, v1 = sl.clear_range(lambda th: leg_hits(S0, th, dict(statics, between_boards=between)), SPLAY, -170.0, 190.0)
    print(f"  same with the whole space between the two boards kept clear for components: {g0:.0f} to {g1:.0f} deg")
    print(f"  the leg reaches the centre line Y = 0 at {crossing(PTS, 1, 1)} deg and the mid-body line X = 0 at {crossing(PTS, 0, -1)} deg; other legs' positions are not checked")
    k0, kw0, k1, kw1 = sl.clear_range(lambda al: leg_hits(leg_solids(P, al, 0.0), SPLAY, statics), A, -120.0, 120.0)
    print(f"knee range: {k0:.0f} to {k1:.0f} deg above level ({k1 - k0:.0f} deg; drawn {A:.0f}), shin kept vertical. Stops: {kw0} / {kw1}")
    a0, aw0, a1, aw1 = sl.clear_range(lambda be: leg_hits(leg_solids(P, A, be), SPLAY, statics), 0.0, -150.0, 150.0)
    print(f"ankle range: {a0:.0f} deg (shin swung in under the body) to {a1:.0f} deg (out and up) from vertical ({a1 - a0:.0f} deg), knee at {A:.0f}. Stops: {aw0} / {aw1}")
    # ---- crouch and stand
    still = BODY + ("hip",) + G_LEG
    z_still = (min(PTS[n][:, 2].min() for n in still), max(PTS[n][:, 2].max() for n in still))
    (cr, ctried, cn), (sd, stried, sn) = search(PTS, z_still, (k0, k1), (a0, a1), lambda al, be: leg_hits(leg_solids(P, al, be), SPLAY, statics))
    cfx, cfy = XH + cr["reach"] * math.sin(a45), YH + cr["reach"] * math.cos(a45)
    print(f"lowest crouch: {cr['top']:.1f} mm overall, knee {cr['al']:+d} deg, shin {cr['be']:+d} deg out; feet {2 * cfx:.0f} x {2 * cfy:.0f} mm apart; {cr['low']:.1f} mm under the hip brackets, "
          f"{cr['belly']:.1f} under the pan; legs top out at {cr['legtop']:.1f}, the second board at {z_still[1] - cr['floor']:.1f}; knee torque on four feet {cr['tk4']:.1f} kg.cm")
    print(f"  found by a 1 deg grid over knee and ankle inside their clear ranges, needing 5 mm under the pan AND the hip brackets, 1.5 mm under the foot piece, "
          f"both torques within the rating on four feet; pose {ctried} of {cn} candidates was the first to pass the solid clash check")
    print(f"tallest stand: belly {sd['belly']:.1f} mm, overall {sd['top']:.1f} mm, knee {sd['al']:+d} deg, shin {sd['be']:+d} deg; knee torque in a trot {sd['tk2']:.1f} kg.cm "
          f"(limit {RATING / 2:.1f}); the limit is the knee's clear range, not torque (candidate {stried} of {sn})")
    # ---- gripper
    a_empty, gbad = gripper_fit(S0)
    print(f"gripper: {'yes, unchanged' if not gbad else 'no: ' + str(gbad)}; the baseline leg gripper on this shin rail closes empty on its palm at {a_empty:.0f} deg, "
          f"checked every 3 deg to stowed. Its own servo lead to the board is not drawn")
    if "check" in sys.argv:
        raise SystemExit
    # ---- STEP, each part in its own frame
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for f, sol in (("saddle", P["saddle_f"]), ("belly_pan", P["pan"].union(P["rail_nose"])), ("hip_knee_bracket", P["coxa"]), ("knee_foot_link", P["link"]),
                   ("foot_piece", P["shin"].union(P["rail_shin"])), ("main_board_outline", P["board"])):
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{f}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # 1: whole robot
    t = (8, 0, 44)
    r1 = lc.shot("sbc_1.png", files, robot_items(), cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: standing (left) and lowest crouch (right)
    DS, DC = -160.0, 150.0
    two = robot_items(dx=DS) + robot_items(al=cr["al"], be=cr["be"], dz=-cr["floor"], dx=DC)
    t = (0, 0, 30)
    r2 = lc.shot("sbc_2.png", files, two, cam=at(t, (0.10, -1.0, 0.30), 1600), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg
    leg = [("hip", None)] + [(n, None) for n in G_LEG] + [(n, KM(A)) for n in G_THIGH] + [(n, SM(A, 0)) for n in G_SHIN]
    t = (45, 0, 4)
    r3 = lc.shot("sbc_3.png", files, leg, cam=at(t, (0.45, -0.80, 0.34), 560), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    # 4: chassis and the front left leg pulled apart
    Z0 = -FLOOR + 26.0
    up = dict(pan=0, rail_nose=0, saddle_f=68, saddle_r=68, sockets=106, board=106, screws=106, pillars=124, board2=146)
    ex = [(n, (0.0, 0.0, Z0 + dz)) for n, dz in up.items()]
    ex += [("hip", leg_M(sx, sy, 0.0, Z0 + 32.0)) for sx in (1, -1) for sy in (1, -1)]
    MR = leg_M(1, 1, SPLAY, Z0 + 32.0)
    off = dict(horn_hip=(0, 0, 0), coxa=(34, 0, 0), knee=(34, 0, 52), horn_knee=(34, 0, 52), link=(96, 0, 58), horn_foot=(96, 0, 58), foot=(96, 0, 6), shin=(96, 0, -16),
               rail_shin=(96, 0, -16), boot=(96, 0, -30))
    for n, d in off.items():
        ex.append((n, MR @ Tr(*d) @ (KM(A) if FRAME[n] == "thigh" else SM(A, 0) if FRAME[n] == "shin" else np.eye(4))))
    t = (52, 48, 120)
    r4 = lc.shot("sbc_4.png", files, ex, cam=at(t, (0.80, -0.40, 0.40), 1350), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 2: the circuit board is the chassis. Hip servos hang under it; a thin belly pan is the second skin",
             [f"Main board {2 * BX:.0f} x {2 * BY:.0f} mm + nose tab ({bn['area'] / 100:.0f} cm2), second board {GAP2:.0f} mm above. Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, "
              f"feet {2 * fx:.0f} x {2 * fy:.0f} apart, belly {belly:.0f}. Printed {grams:.0f} g in {pieces} pieces (baseline 342 g in 14).",
              f"On two diagonal feet the board alone would twist {al_['twist']:.0f} deg between the servo rows; with the pan as second skin it carries {bo_['V']:.0f} N in its own plane. "
              f"Servo sizes, screws and sockets are assumed; no leads drawn."],
             [(r1, "Whole robot, review colours\nNo tub, no deck: dark green main board on two grey saddles, light green second board on four pillars."),
              (r2, f"Standing {hi[2]:.0f} mm (left) and lowest crouch {cr['top']:.0f} mm (right)\nCrouch: knee {cr['al']:+d} deg, shin {cr['be']:+d} deg out, {cr['low']:.0f} mm under the hip brackets. The board stack sets it."),
              (r3, "One leg\nHip: flat, shaft vertical. Knee: on end, shaft on top. Foot: hangs on end from the link's fork."),
              (r4, "Chassis and one leg pulled apart\nPan, four hip servos, two saddles, main board (sockets under it), pillars, second board; one leg.")],
             [("belly pan", COLOURS["pan"]), ("saddles", COLOURS["saddle_f"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot link", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("servos", COLOURS["hip"]), ("main board", COLOURS["board"]),
              ("second board", COLOURS["board2"]), ("pillars, screws", STEEL), ("bus sockets", IVORY)], cols=2)
    print("sheet written")
