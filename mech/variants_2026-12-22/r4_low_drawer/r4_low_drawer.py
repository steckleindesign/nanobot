"""Round-4 design "r4_low_drawer" (2026-12-23): the flattest robot, a dustpan on legs. CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The hip stack is BROKEN on purpose: the legs are ../sprawl_flat_leg (every servo lies flat, knee servo beside the hip), so the tallest thing is
the 47 mm hip bracket. Between the front legs the body is a DRAWER whose own floor is the robot's belly. The robot sits down, the drawer's front
lip lies on the floor like a dustpan, and the front left leg swings a wide blade like a windscreen wiper: whatever lies in front goes in.
  sweeper   the blade is also the drawer's FRONT DOOR. At the end of the sweep it closes the mouth and its top edge is under the drawer's
            header bar. The leg lifts straight up out of it (dovetail tongue pointing up) and walks away; to take it the leg comes down again.
            Sideways = door in/out, up = coupling on/off, so neither depends on a magnet being stronger than another.
  socket    printed block screwed on the ankle disc of the front left shin (longer disc screws). It works with the shin level (beta = 90).
  drawer    hangs on two ledges in the side walls, slides out forwards between the front legs, door and all; emptied by hand.
  boards    crosswise at the back (100 mm across the robot), under a closed lid. Nose tool rail moved to the tail.
Frames: chassis X forward, Y left, z = 0 underside of the hip servos. Leg frame and angles as in sprawl_flat_leg: theta hip (0 = straight ahead,
90 = straight out, negative = across the front), alpha thigh above level, beta shin leaning out from vertical.
Run as in ../BRIEF.md: python r4_low_drawer.py check | <samples>"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_flat_leg")); sys.path.insert(0, os.path.join(HERE, ".."))
import sprawl_flat_leg as fl
import r4_common as r4
from sprawl_flat_leg import (cc, cil, gr, lc, box, rbox, zc, yc, xc, Rz, Tr, mv, vol, bb, tf, boxed, hits, chain, W, L, HC, OFF, c, COXA, FEM, TIB,
                             KZ, PY1, ZT1, ZB0, RATED, DG)
TMP = lc.TMP
NYLON = 1.01
# ---- chassis ----
XH, YH = 66.0, 75.0                  # hip axes
WALL = 3.0
YI1 = YH - W / 2 - c                 # inner wall of a side rail, outer and inner face
YI0 = YI1 - WALL
YO0 = YH + W / 2 + c; YO1 = YO0 + WALL
RX = XH - 12.5                       # rails stop here, the servo discs turn beyond
ZBEL = -9.0                          # belly: 1.5 mm below the hip brackets, so the robot can sit on it
XR = -XH - 20.0                      # back of the body
XF = 50.0                            # drawer front = mouth
XC0, XC1 = -22.0, -19.5              # cross wall between boards and drawer
ZD0, ZD1 = HC, HC + 3.0              # lid
XBD = (XR + WALL + XC0) / 2          # boards' centre
BZ1 = ZBEL + 2.5 + 8.0; BZ2 = BZ1 + 1.6 + 22.0
POSTS = [(XBD + sx * 26.0, sy * 46.0) for sx in (1, -1) for sy in (1, -1)]
LIDSCR = [(0.0, YH), (0.0, -YH), (XR + 6.5, 40.0), (XR + 6.5, -40.0)]
BEAM = (39.0, 50.0)                  # front bridge of the lid
# ---- drawer ----
DWY, DWALL, DFL = 57.0, 1.6, 1.6     # outer half width, walls, floor
DYI = DWY - DWALL
DX0 = XC1 + 0.5; DXI = DX0 + DWALL
ZLEDGE, RIM = 24.0, HC - 0.6
ZDF = ZBEL + DFL                     # drawer's inner floor
HDZ = 27.5                           # header bar underside
# ---- sweeper (drawn parked = door closed) ----
TH_P, AL_P, BE_W = -75.0, 1.0, 90.0  # leg pose with the door closed: hip, thigh, shin level
BX0, BX1 = 47.8, 49.8                # blade
BY0, BY1 = -54.0, 54.0
BZB, BZT = ZDF + 0.2, HDZ - 0.3
UA = COXA + FEM * math.cos(math.radians(AL_P)); ZA = KZ + FEM * math.sin(math.radians(AL_P))     # ankle, leg frame, parked
SK0 = -PY1                           # socket: inner face, outer face (leg frame y)
SK1 = SK0 - 7.5
TNG, TAP, GAP = 13.0, 0.14, 0.25     # tongue length, taper per side (mm per mm), clearance
ZT_TOP = ZA + 3.0                    # top of the seated tongue
LIFT = 15.0
DOWN = 1.45                          # the leg lowers the blade this much once it is outside the drawer

def M_leg(name, theta):
    sx, sy = SIDE[name]
    return Tr(sx * XH, sy * YH, 0) @ np.diag([sx, sy, 1.0, 1.0]) @ Rz(theta)
SIDE = {"front left": (1, 1), "front right": (1, -1), "rear left": (-1, 1), "rear right": (-1, -1)}
M_PARK = Tr(XH, YH, 0) @ Rz(TH_P)    # leg frame -> chassis, door closed

# ---------------------------------------------------------------- printed parts
def pan():
    p = rbox(XR, XC1, -YI1, YI1, ZBEL, ZBEL + 2.5, 5.0).union(box(XR, XC1, -YI1, YI1, ZBEL + 2.4, HC).edges("|Z and <X").fillet(5.0)
        .cut(rbox(XR + WALL, XC0, -YI0, YI0, ZBEL + 2, HC + 1, 2.5)))
    for sy in (1.0, -1.0):
        s = lambda a, b: sorted((sy * a, sy * b))
        p = p.union(box(XC0, XF, *s(YI0, YI1), ZBEL, HC))                                        # side walls of the drawer bay
        p = p.union(box(XC1, XF - 1, *s(YI0 - 2.0, YI0 + 0.5), ZLEDGE - 2.0, ZLEDGE))             # ledge the drawer hangs on
        rail = rbox(-RX, RX, *s(YI0 + 1, YO1), -WALL, HC, 2.0).cut(box(-RX - 1, RX + 1, *s(YI1, YO0), 0.0, HC + 1))
        rail = rail.intersect(rbox(-RX, RX, *s(YO1 - 40, YO1), -WALL - 1, HC + 1, 8.0, "|Z"))
        p = p.union(rail).union(box(-4, 4, *s(YH - 4, YO0 + 0.5), -0.5, HC))
        for sx in (1.0, -1.0):
            for dx, z in cil.HIPSCREWS:
                p = p.cut(yc(sx * (XH - dx), z, 1.15, *s(YO0 - 1, YO1 + 1))).cut(yc(sx * (XH - dx), z, 2.1, *s(YO1 - 1.3, YO1 + 1)))
        p = p.cut(box(-31.0, -23.5, *s(YI0 - 1, YI1 + 1), 4.0, 16.0))   # leads: lead pocket -> board bay
        p = p.union(box(XR + 2.5, XR + 10.5, *s(36.0, 44.0), 14.0, HC))                          # lid screw boss at the back
    for x, y in POSTS:
        p = p.union(zc(x, y, 3.5, ZBEL + 2, BZ1)).cut(zc(x, y, 1.7, ZBEL - 1, BZ1 + 1)).cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.4).translate((x, y, ZBEL - 0.01)))
    for (x, y), op in zip(LIDSCR, ((0, 9), (0, -9), (9, 0), (9, 0))):
        p = p.cut(zc(x, y, 1.7, 18.0, HC + 1)).cut(cil.nut_slot(x, y, 24.0, op))
    for y0, y1 in ((-30, -12), (12, 30)): p = p.cut(box(XR - 1, XR + WALL + 1, y0, y1, 6.0, 22.0))        # PLACEHOLDER cable windows
    return p.cut(xc(0, HC / 2 + 1, 1.7, XR - 1, XR + WALL + 1))

def lid():
    f = box(XR, XF, -YI1, YI1, ZD0, ZD1).edges("|Z and <X").fillet(5.0)
    for sy in (1.0, -1.0): f = f.union(rbox(-RX, RX, *sorted((sy * 20.0, sy * YO1)), ZD0, ZD1, 8.0))
    f = f.cut(box(RX - 14, RX + 1, -30, 30, ZD0 - 1, ZD1 + 1)).union(box(BEAM[0], BEAM[1], -YI1, YI1, ZD0, ZD1))
    f = f.cut(box(XF, XF + 20, -YI1 - 0.1, YI1 + 0.1, ZD0 - 1, ZD1 + 1))                       # nothing in front of the mouth: the leg passes there
    f = f.cut(rbox(XC1 - 0.5, BEAM[0], -DYI + 1, DYI - 1, ZD0 - 1, ZD1 + 1, 5.0))
    for k in range(7): f = f.cut(rbox(XBD - 14, XBD + 14, -31.5 + 10 * k, -28.5 + 10 * k, ZD0 - 1, ZD1 + 1, 1.4))
    for x, y in LIDSCR: f = f.cut(zc(x, y, 1.7, ZD0 - 1, ZD1 + 1))
    return f

def drawer():
    d = box(DX0, XF, -DWY + 0.2, DWY - 0.2, ZBEL, ZLEDGE + 0.3).union(box(DX0, XF, -YI0 + 0.35, YI0 - 0.35, ZLEDGE + 0.3, RIM))
    d = d.cut(box(DXI, XF + 1, -DYI, DYI, ZDF, RIM + 1))
    d = d.union(box(XF - 6.0, XF, -DYI - 0.5, DYI + 0.5, HDZ, RIM))                              # header: ties the front, holds the door down
    d = d.cut(cq.Workplane("XZ").polyline([(XF - 7.0, ZDF), (XF + 0.1, ZDF), (XF + 0.1, ZBEL + 0.3)]).close().extrude(-2 * DYI).translate((0, -DYI, 0)))    # dustpan bevel
    for y in (-30, 0, 30): d = d.cut(rbox(DX0 - 1, DXI + 1, y - 10, y + 10, 4.0, 22.0, 3.0, "|X"))
    return d

def tongue(g=0.0, extra=0.0):
    """Dovetail pointing up, leg frame, seated: narrow at the socket's mouth face, wide inside; both flanks taper."""
    def sec(k):                      # k = distance below the top
        t = TAP * (k - TNG)
        return [(UA - 4.5 - t - g, SK1 - 0.5), (UA - 7.0 - t - g, SK1 + 3.6 + g), (UA + 7.0 + t + g, SK1 + 3.6 + g), (UA + 4.5 + t + g, SK1 - 0.5)]
    p = cq.Workplane("XY", origin=(0, 0, ZT_TOP - TNG - extra)).polyline(sec(TNG + extra)).close().workplane(offset=TNG + extra + g).polyline(sec(-g)).close().loft(ruled=True)
    if g: return p                   # the slot; the tongue itself is also thinned towards its top by YLEAD, on the inner face only
    yi, zb = SK1 + 3.6, ZT_TOP - TNG
    return p.cut(cq.Workplane("YZ").polyline([(yi, zb), (yi + 3, zb), (yi + 3, ZT_TOP + 1), (yi - YLEAD, ZT_TOP + 1), (yi - YLEAD, ZT_TOP)]).close().extrude(60).translate((UA - 30, 0, 0)))
FLANK = GAP - 2.5 * GAP / (4.1 + GAP)    # sideways clearance left on the sloping flanks when seated
YLEAD = 1.5

def socket():                        # leg frame, parked pose; screwed on the ankle disc through the shin's fork plate
    s = rbox(UA - 11.5, UA + 11.5, SK1, SK0, ZT_TOP - TNG, ZT_TOP + 5.0, 2.0, "|Y").cut(tongue(GAP, 2.0))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        x, z = UA + 7 * math.cos(a), ZA + 7 * math.sin(a)
        s = s.cut(yc(x, z, 1.15, SK1 - 1, SK0 + 1)).cut(yc(x, z, 2.1, SK1 - 1, SK0 - 2.0))
    return s

def sweeper():                       # chassis frame, parked = door closed
    b = box(BX0, BX1, BY0, BY1, BZB, BZT)
    for y0, y1 in ((-51.4, -49.6), (49.6, 51.4)):                                              # side wings: keep the load on the blade, and carry the dock load to the drawer's floor
        b = b.union(cq.Workplane("XZ").polyline([(BX1, BZB), (33.0, BZB), (33.0, BZB + 9.0), (BX1, 18.0)]).close().extrude(-(y1 - y0)).translate((0, y0, 0)))
    b = b.union(box(BX1 - 0.5, BX1 + 2.5, BY0 + 2, 45.0, 7.0, 9.5))                             # stiffening rib in front
    for k in range(4): b = b.cut(rbox(BX0 - 1, BX1 + 1, -32.0 + 18.5 * k, -20.0 + 18.5 * k, 12.5, 22.5, 3.0, "|X"))      # windows: see the load; 10 mm high, no test object passes
    plate = tf(rbox(UA - 9.5, UA + 9.5, SK1 - 3.3, SK1 - 0.3, ZT_TOP - TNG - 4.0, ZT_TOP, 2.0, "|Y").union(tongue()), M_PARK)
    arm = box(BX1 - 0.5, 63.0, -45.0, -36.0, ZT_TOP - TNG - 4.0, 4.0)
    arm = arm.cut(tf(box(UA - 30, UA + 30, SK1 - 0.3, SK1 + 40, -30, 40), M_PARK))
    return b.union(arm).union(plate)

def lipstrip():                      # rubber edge along the blade's foot
    return box(BX0 - 0.6, BX0 + 0.1, BY0 + 4, BY1 - 4, BZB + 0.05, BZB + 4.0)
def camera():                        # PLACEHOLDER, on the bridge, looks forward over the door
    return rbox(40.0, 47.5, -6, 6, ZD1, ZT1 - 0.4, 1.0, "|X").union(xc(0, ZD1 + 2.0, 1.7, 47.4, 49.0))
def board(z):
    return cc.board().translate((0, 0, z - cc.BZ)).rotate((0, 0, 0), (0, 0, 1), 90).translate((XBD, 0, 0))
def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(22.0).translate((x, y, BZ1 + 1.6)); p = k if p is None else p.union(k)
    return p
def screws():
    p = None
    for x, y in LIDSCR:
        k = zc(x, y, 1.5, ZD1 - 11, ZD1).union(zc(x, y, 2.75, ZD1, ZD1 + 1.8)); p = k if p is None else p.union(k)
    return p
def rail_tail():
    return cc.rail_nose().translate((-cc.NX, 0, 0)).rotate((0, 0, 0), (0, 0, 1), 180).translate((XR, 0, 0))

# ---------------------------------------------------------------- assembly
BODY = ("pan", "lid", "board", "board2", "pillars", "screws", "rail_tail", "camera", "drawer")
G_FIX, G_COXA, G_LINK, G_FOOT = fl.LEG_FIXED, fl.G_COXA, fl.G_LINK, fl.G_FOOT
TOOL = ("sweeper", "lipstrip")
PRINTED = (("pan", 1), ("lid", 1), ("drawer", 1), ("coxa", 4), ("link", 4), ("shin", 4), ("socket", 1), ("sweeper", 1))
COL = dict(fl.COLOURS, lid=cc.COLOURS["deck"], screws=cil.STEEL, rail_tail="#f2c230", camera="#16181c", drawer="#93c572", sweeper="#f0609a", lipstrip="#1a1a1c", socket="#f2c230",
           brick_r="#cc140f", brick_y="#f2b80d", brick_b="#0f40bf", sofa="#7d8794", sofaleg="#5b3b22", cap="#c0392b", wrapper="#d9a441")
lc.ROUGH.update(screws=0.12, lipstrip=0.5, drawer=0.35, sofa=0.9)
S_SOCK = np.linalg.inv(chain(AL_P, BE_W)[1])      # leg frame (parked) -> modelled shin frame

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=zc(0, 0, cc.HR, HC + cc.HG, HC + cc.ARM0).union(zc(0, 0, cc.HR, -cc.ARM0, -cc.HG)), coxa=fl.coxa(), knee=fl.servo_flat(COXA, KZ),
             horn_knee=fl.discs(COXA, KZ), link=fl.thigh(), foot=fl.servo_flat(fl.XA0, fl.ZA0), horn_foot=fl.discs(fl.XA0, fl.ZA0), shin=fl.shin(),
             rail_shin=cc.rail_shin().translate(DG), boot=cc.boot().translate(DG), pan=pan(), lid=lid(), drawer=drawer(), socket=tf(socket(), S_SOCK),
             sweeper=sweeper(), lipstrip=lipstrip(), camera=camera(), board=board(BZ1), board2=board(BZ2), pillars=pillars(), screws=screws(), rail_tail=rail_tail(),
             g_base=gr.base().translate(DG), g_servo=gr.servo().translate(DG), g_palm=gr.palm().translate(DG), g_finger=gr.finger(gr.STOW).translate(DG), g_pad=gr.pad(gr.STOW).translate(DG),
             brick_r=r4.brick(), brick_y=r4.brick(), brick_b=r4.brick(), cap=r4.cap(), wrapper=r4.wrapper(),
             sofa=box(0, 400, -400, 400, 60, 150).edges("|Y").fillet(10).cut(box(-1, 401, -401, 401, 0, 60)), sofaleg=zc(0, 0, 14, 0, 62))
    files, info, pts = {}, {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[n] = os.path.join(TMP, f"ld_{n}.ply"); lc.write_flat(files[n], V, F)
        cen = sol.val().Center() if hasattr(sol.val(), "Center") else V.mean(0)
        info[n] = (sol.val().Volume(), V.min(0), V.max(0), np.array([cen.x, cen.y, cen.z])); pts[n] = V[ConvexHull(V).vertices]
    return s, files, info, pts

def tool_M(theta, al, be=BE_W):      # parked chassis coordinates -> chassis, tool held by the front left leg in this pose
    return M_leg("front left", theta) @ chain(al, be)[1] @ np.linalg.inv(chain(AL_P, BE_W)[1]) @ np.linalg.inv(M_PARK)
def leg_groups(name):
    return dict(fix=G_FIX, coxa=G_COXA, link=G_LINK, foot=G_FOOT + (("socket",) if name == "front left" else ()))
def leg_mats(name, pose):
    th, al, be = pose; sx, sy = SIDE[name]; M = M_leg(name, th); K, FB = chain(al, be)
    return dict(fix=Tr(sx * XH, sy * YH, 0) @ np.diag([sx, sy, 1.0, 1.0]), coxa=M, link=M @ K, foot=M @ FB)
def items(legs, tool=None, at=(0, 0, 0), body=BODY, drawer_dx=0.0, skip=()):
    """legs: {name: (theta, alpha, beta)}; tool: matrix of the sweeper (None = parked). at = where the chassis origin goes."""
    P = Tr(*at); out = [(n, P @ Tr(drawer_dx, 0, 0) if n == "drawer" else P) for n in body]
    T = Tr(drawer_dx, 0, 0) if tool is None else tool
    out += [(n, P @ T) for n in TOOL if n not in skip]
    for name, pose in legs.items():
        m = leg_mats(name, pose)
        for g, names in leg_groups(name).items(): out += [(q, P @ m[g]) for q in names]
    return out
def placed(s, name, pose, groups=("fix", "coxa", "link", "foot")):
    """Leg solids on the chassis (mirrored legs by mirroring the solid)."""
    sx, sy = SIDE[name]; th, al, be = pose; K, FB = chain(al, be); M = Tr(XH, YH, 0) @ Rz(th)
    mm = dict(fix=Tr(XH, YH, 0), coxa=M, link=M @ K, foot=M @ FB); out = []
    for g in groups:
        for q in leg_groups(name)[g]:
            t = tf(s[q], mm[g])
            if sx < 0: t = t.mirror("YZ")
            if sy < 0: t = t.mirror("XZ")
            out.append((f"{name[0]}{name.split()[1][0]}:{q}", t))
    return out
def pose_check(s, legs, tool=None, extra=(), objs=()):
    """Every leg against the body, the tool, the objects and the other legs; the tool against the body; and inside each leg."""
    bad = []; T = np.eye(4) if tool is None else tool
    body = boxed([(n, s[n]) for n in BODY] + list(extra)); tl = [("sweeper", tf(s["sweeper"], T))]
    sets = {n: placed(s, n, p) for n, p in legs.items()}
    bad += hits(tl, body, 0.3) + hits(objs, body, 0.3) + hits(objs, boxed(tl), 0.3)
    names = list(sets)
    for i, n in enumerate(names):
        fixed, mov = sets[n][:2], sets[n][2:]
        bad += hits(fixed, body) + hits(mov, body + boxed(tl) + boxed(objs))
        for k in names[i + 1:]: bad += hits(sets[n], boxed(sets[k]))
        for a in range(len(sets[n])):
            for b in range(a + 1, len(sets[n])):
                pair = {sets[n][a][0].split(":")[1], sets[n][b][0].split(":")[1]}
                if pair in ({"shin", "rail_shin"}, {"shin", "boot"}): continue
                bad += hits([sets[n][a]], boxed([sets[n][b]]))
    return sorted(set(bad))

class Hts:
    def __init__(self, pts, info):
        self.pts = pts; self.link = np.vstack([pts[n] for n in G_LINK]); self.shin = np.vstack([pts["shin"], pts["rail_shin"]]); self.sock = pts["socket"]
        self.still = max(info[n][2][2] for n in BODY + G_FIX + G_COXA); self.body = max(info[n][2][2] for n in BODY)
        self.clo = min(info[n][1][2] for n in G_COXA)
    def at(self, al, be):
        K, FB = chain(al, be); zl, zs, B = mv(K, self.link)[:, 2], mv(FB, self.shin)[:, 2], mv(FB, self.pts["boot"])
        zs = np.r_[zs, mv(FB, self.sock)[:, 2]]; f = B[:, 2].min(); fx = B[B[:, 2] < f + 0.05, 0].mean()
        top = max(zl.max(), zs.max(), B[:, 2].max())
        return dict(al=al, be=be, floor=f, foot=fx, belly=ZBEL - f, coxa=self.clo - f, link=zl.min() - f, shin=zs.min() - f, linktop=top - f, h=max(self.still, top) - f)
def search(H, belly, coxa, link, shin, foot=None, tall=False, limits=((-45, 45), (-119, 116))):
    best = None
    for al in np.arange(limits[0][0], limits[0][1] + .1, 1.0):
        for be in np.arange(0 if tall else -20, 131, 1.0):
            if not limits[1][0] <= 90 - be + al <= limits[1][1]: continue
            r = H.at(al, be)
            if min(r["belly"] - belly, r["coxa"] - coxa, r["link"] - link, r["shin"] - shin) < 0: continue
            if tall and (abs(r["foot"] - COXA) * 0.055 > RATED / 2 or be > 90): continue
            k = -r["belly"] if tall else (round(r["h"], 1), abs(r["foot"] - (foot or r["foot"])), abs(r["foot"] - COXA))
            if best is None or k < best[0]: best = (k, r)
    return best[1]
def seat_pose(H, foot):              # feet stay where they are, belly on the floor (solved finely)
    best = None
    for al in np.arange(-2, 60, 0.5):
        for be in np.arange(-10, 100, 1.0):
            r = H.at(al, be)
            if r["link"] < 0.3 or r["shin"] < 0.3: continue
            k = abs(r["belly"]) * 2 + abs(r["foot"] - foot) * 0.5
            if best is None or k < best[0]: best = (k, r)
    return best[1]

def al_sweep(th):                    # the leg lowers the blade by DOWN once it is clear of the drawer's lip
    k = min(1.0, max(0.0, (th + 51.0) / 9.0))
    return math.degrees(math.asin((ZA - DOWN * k - KZ) / FEM))
def al_lift(d): return math.degrees(math.asin((ZA + d - KZ) / FEM))
def obj_on_blade(s, name, y, th, size):
    """Object lying against the blade (parked coordinates: against x = BX0, centred at y), carried with the blade in plan, flat on whatever is under it."""
    dx, dy = size; T = tool_M(th, al_sweep(th)); a = math.radians(th - TH_P)
    q = T @ np.array([BX0 - 0.9 - dx / 2, y, 0, 1.0]); M = Tr(q[0], q[1], 0) @ Rz(th - TH_P + (90 if name in ("brick", "wrapper") else 0))
    corners = [(M @ np.array([ex, ey, 0, 1]))[:2] for ex in (-dy / 2, dy / 2) for ey in (-dx / 2, dx / 2)] if name in ("brick", "wrapper") else [(M @ np.array([ex, ey, 0, 1]))[:2] for ex in (-dx / 2, dx / 2) for ey in (-dy / 2, dy / 2)]
    M[2, 3] = (ZDF if min(p[0] for p in corners) < XF else ZBEL) + 0.02
    return M

def mass_items(info, its, load=0.0):
    out = []
    for n, M in its:
        ce = mv(np.asarray(M), info[n][3][None])[0]; v = info[n][0] / 1000
        if n in ("hip", "knee", "foot"): out.append((r4.SERVO_G, ce))
        elif n in ("board", "board2"): out.append((r4.BOARDS_G / 2, ce))
        elif n in ("pan", "lid", "drawer", "coxa", "link", "shin", "socket", "sweeper", "rail_tail", "rail_shin"): out.append((v * NYLON, ce))
        elif n == "boot": out.append((v * 1.1, ce))
    if load: out.append((load, np.array([15.0, 0, 0])))
    return out
def bricks_in_drawer(rng=np.random.default_rng(4)):
    out = []; cols = ("brick_r", "brick_y", "brick_b"); k = 0
    for iz in range(3):
        for ix in range(3):
            for iy in range(3):
                if iz == 2 and (ix, iy) != (1, 1): continue      # 19 bricks, the loose-fill number
                x, y = DXI + 10.5 + 18.5 * ix, -34.5 + 34.5 * iy
                R = Rz(90 + rng.uniform(-5, 5))
                if iz == 2: R = Rz(90 + rng.uniform(-9, 9)) @ np.array(cil.raise_about(0, 0, rng.uniform(-9, 9)))
                out.append((cols[(ix + iy + iz) % 3], Tr(x, y, ZDF + 11.6 * iz + (0.1 if iz < 2 else 1.6)) @ R)); k += 1
    return out

if __name__ == "__main__":
    check = "check" in sys.argv; spp = next((int(a) for a in sys.argv[1:] if a.isdigit()), 20)
    s, files, info, PTS = build(); H = Hts(PTS, info)
    ALs, BEs = 15.0, 29.0
    st = H.at(ALs, BEs); STAND = {n: (45.0, ALs, BEs) for n in SIDE}
    cr = search(H, 5.0, 3.0, 3.0, 1.5); ta = search(H, 5.0, 3.0, 3.0, 1.5, tall=True, limits=((-90, 45), (-113, 115)))
    CROUCH = {n: (45.0, cr["al"], cr["be"]) for n in SIDE}
    se = seat_pose(H, cr["foot"]); SEAT = {n: (45.0, se["al"], se["be"]) for n in SIDE}
    SEAT["front right"] = (90.0, se["al"], se["be"])
    ext = lambda its: (lambda P: (P.min(0), P.max(0)))(np.vstack([mv(np.asarray(M), PTS[n]) for n, M in its]))
    def work(th, al): return dict(SEAT, **{"front left": (th, al, BE_W)})
    if check:
        P = print
        lo, hi = ext(items(STAND)); fz = -st["floor"]
        P(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]+fz:.1f} mm, door closed")
        lo, hi = ext([(n, np.eye(4)) for n in BODY]); P(f"chassis: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]-lo[2]:.1f} mm (incl. tail rail and camera placeholder; hip servos stick out to {2*(XH+OFF):.0f} long)")
        d = st["foot"] * math.sqrt(.5); P(f"stance: {2*(XH+d):.0f} x {2*(YH+d):.0f} mm")
        P(f"belly: {st['belly']:.1f} mm; body top: {H.body+fz:.1f} (lid {ZD1+fz:.1f}); leg top: {max(ZT1+fz, st['linktop']):.1f} mm")
        P(f"lowest crouch: {cr['h']:.1f} mm on its feet (belly {cr['belly']:.1f}, brackets {cr['coxa']:.1f}, thighs {cr['link']:.1f}; thigh {cr['al']:+.0f}, shin {cr['be']:+.0f}, feet {cr['foot']:.0f} mm from the hip axis, knee {(cr['foot']-COXA)*.055:.1f} kg.cm)")
        P(f"    sitting on its belly (collecting, taking the tool): {ZT1-ZBEL:.1f} mm; set by the hip bracket {ZT1-ZB0:.0f} = hip servo {HC:.0f} + discs 9 + arms 6, plus 1.5 of drawer floor under it")
        P(f"    seat pose thigh {se['al']:+.1f} shin {se['be']:+.0f}: belly {se['belly']:+.2f}, foot {se['foot']:.0f}, leg parts under it {min(se['link'], se['shin']):.1f}, top {se['h']:.1f}")
        TALL = {n: (45.0, ta["al"], ta["be"]) for n in SIDE}
        P(f"tallest stand: belly {ta['belly']:.1f} mm, {ta['h']:.0f} overall, thigh {ta['al']:+.0f} shin {ta['be']:+.0f}, knee {(ta['foot']-COXA)*.055:.1f} kg.cm")
        g = 0; pc = 0
        for n, k in PRINTED:
            v = info[n][0] + (info["rail_shin"][0] if n == "shin" else info["rail_tail"][0] if n == "pan" else 0); g += k * v / 1000 * NYLON; pc += k
            P(f"    {n:8s} x{k} {v/1000*NYLON:5.1f} g  {' x '.join('%.0f' % q for q in info[n][2]-info[n][1])}")
        P(f"printed: {g:.0f} g, {pc} pieces")
        its = items(STAND); m, cm = r4.com(mass_items(info, its)); P(f"mass: {m:.0f} g with empty drawer and door, no battery, leads or screws; centre {cm.round(1)}")
        # ---- ranges
        body = boxed([(n, s[n]) for n in BODY] + [("own hip", tf(s["hip"], Tr(XH, YH, 0)))])
        door = boxed([("door", s["sweeper"])])
        def rng(at, a, step, lim):
            stop = []
            while abs(a - lim) > 0.1:
                stop = at(a + step)
                if stop: break
                a += step
            return a, sorted(set(h.split(":")[-1] for h in stop))
        fr = lambda name, st_: (lambda th: hits(placed(s, name, (th, ALs, BEs), ("coxa", "link", "foot")), st_))
        fr2 = lambda th: hits([(n, t.mirror("XZ")) for n, t in placed(s, "front right", (th, ALs, BEs), ("coxa", "link", "foot"))], boxed([("own hip", tf(s["hip"], Tr(XH, YH, 0)))] + [(n, s[n].mirror("XZ")) for n in BODY + ("sweeper",)]))
        rr = lambda th: hits([(n, t.mirror("YZ")) for n, t in placed(s, "rear left", (th, ALs, BEs), ("coxa", "link", "foot"))], boxed([("own hip", tf(s["hip"], Tr(XH, YH, 0)))] + [(n, s[n].mirror("YZ")) for n in BODY]))
        for lab, f in (("front left, door closed", fr("front left", body + door)), ("front left, door off", fr("front left", body)), ("front right, door closed", fr2), ("rear", rr)):
            a, wa = rng(f, 45.0, -3, -96); b, wb = rng(f, 45.0, 3, 120); P(f"hip swing: {lab}: {45-a:.0f} forward / {b-45:.0f} backward of 45 ({a:.0f} to {b:.0f}); stops {wa} / {wb}")
        MR = Tr(XH, YH, 0) @ Rz(45); stl = body + boxed([(n, tf(s[n], MR)) for n in ("coxa", "knee")])
        kf = lambda al: hits([(n, tf(s[n], MR @ chain(al, 0)[0])) for n in ("link", "foot")], stl)
        k0, w0 = rng(kf, ALs, -3, -100); k1, w1 = rng(kf, ALs, 3, 120); P(f"knee range: {k0:+.0f} to {k1:+.0f} from level; stops {w0} / {w1}")
        K = MR @ chain(ALs, 0)[0]; sa = stl + boxed([(n, tf(s[n], K)) for n in G_LINK])
        af = lambda ga: hits([(n, tf(s[n], MR @ chain(ALs, 90 + ALs - ga)[1])) for n in G_FOOT + ("socket",)], sa)
        a0, w0 = rng(af, 76.0, -3, -135); a1, w1 = rng(af, 76.0, 3, 135); P(f"ankle range: {a0:+.0f} to {a1:+.0f} (0 = in line), with the socket on; stops {w0} / {w1}")
        T = (st["foot"] - COXA) * .055; P(f"knee torque: {T:.1f} of {RATED:.0f} kg.cm in a trot; with 1.1 kg + full drawer {T*(1100+18*2.3)/1100:.1f}")
        mvp = np.vstack([mv(np.asarray(M), PTS[n]) for n, M in items({'front left': STAND['front left']}, body=()) if n in G_COXA + G_LINK + G_FOOT]); P(f"leg height: {mvp[:,2].max()+fz:.1f} mm")
        hf = max((KZ + FEM * math.sin(math.radians(a)) + TIB * math.sin(math.radians(b - 90)) + 0.0, a, b) for a in range(-40, int(k1)) for b in range(-30, 210) if a0 <= 90 - b + a <= a1)
        P(f"reach: {COXA+FEM+TIB:.0f} mm from the hip axis; highest foot point {hf[0]+fz:.0f} mm above the floor standing (thigh {hf[1]}, geometry only)")
        P(f"payload: {RATED/2/((FEM+TIB)/10):.2f} kg at the foot, leg stretched level, knee at half rating")
        best = None
        for th in range(-10, 100, 10):
            for al in range(0, int(k1), 8):
                for be in range(int(90 + al - a1) + 1, int(90 + al - a0), 12):
                    X = np.vstack([mv(leg_mats('front left', (th, al, be))[g], PTS[n]) for g, ns in (("coxa", G_COXA), ("link", G_LINK), ("foot", G_FOOT)) for n in ns])
                    if X[:, 2].min() < ZBEL: continue
                    a, b = 2 * max(X[:, 0].max(), 86.0 if th < 200 else 0), 2 * max(X[:, 1].max(), YO1)
                    if best is None or a * b < best[0]: best = (a * b, a, b, X[:, 2].max() - ZBEL, th, al, be)
        P(f"folded: about {best[1]:.0f} x {best[2]:.0f} x {best[3]:.0f} mm on its belly (hip {best[4]}, thigh {best[5]}, shin {best[6]}; coarse search, folded pose not clash-checked, ends taken alike)")
        # ---- basket
        Lx, Wy = BX0 - DXI, 2 * DYI; b = r4.basket_numbers(Lx, Wy, HDZ - ZDF); b2 = r4.basket_numbers(Lx, Wy, RIM - ZDF)
        P(f"basket: {Lx:.0f} x {Wy:.0f} x {HDZ-ZDF:.0f} mm to the top of the door, {b['ml']} ml, {b['bricks']} bricks loose ({RIM-ZDF:.0f} deep to the rim: {b2['ml']} ml, {b2['bricks']}); rim {RIM+fz:.0f} above the floor standing, {RIM-ZBEL:.0f} sitting; emptied by hand")
        out = []
        for dx in range(0, 81, 4):
            out += [f"{dx}:{h}" for h in hits([(n, s[n].translate((dx, 0, 0))) for n in ("drawer", "sweeper")], boxed([(n, s[n]) for n in BODY if n != "drawer"] + [q for n in STAND for q in placed(s, n, STAND[n])]))]
        P("drawer pulled 0..80 mm forward with its door, standing, legs at 45:", out or "clear")
        # ---- poses
        for lab, legs in (("standing", STAND), ("crouch", CROUCH), ("tallest", TALL), ("sitting", SEAT)): P(f"clashes {lab}, door closed:", pose_check(s, legs) or "none")
        # ---- pick
        seatpoly = [(XR, YI1), (XR, -YI1), (XF, -DWY), (XF, DWY)]; worst = 1e9
        ths = [25, 10, -5, -20, -35, -45, -53, -58, -62, -66, -70, int(TH_P)]
        for th in ths:
            al = al_sweep(th); T = tool_M(th, al); Mb = obj_on_blade(s, "brick", -20, th, (15.8, 31.8))
            bad = pose_check(s, work(th, al), T, objs=[("obj", tf(s["brick_r"], Mb))])
            its = items(work(th, al), T); m, cm = r4.com(mass_items(info, its) + [(2.3, Mb[:3, 3])]); mg = r4.balance_margin(cm, seatpoly); worst = min(worst, mg)
            X = np.vstack([mv(np.asarray(M), PTS[n]) for n, M in its])
            P(f"  pick hip {th:+4.0f} thigh {al:+.2f}: brick at X {Mb[0,3]:.0f} Y {Mb[1,3]:.0f}, margin {mg:.0f} mm, lowest {mv(T, PTS['sweeper'])[:,2].min()-ZBEL:.1f}, top {X[:,2].max()-ZBEL:.1f}; clashes {bad or 'none'}")
        P(f"pick to basket: worst margin {worst:.1f} mm (sitting on its belly)")
        for nm, sz, h, sol in (("small brick", (15.8, 15.8), 11.4, r4.small_brick()), ("cap", (30, 30), 12, r4.cap()), ("wrapper", (35, 50), 20, r4.wrapper()), ("capsule", (22, 31), 24, box(-11, 11, -15.5, 15.5, 0, 24))):
            bad = []
            for th in (10, -20, -45, -58, -62, -66, -70, TH_P):
                M = obj_on_blade(s, nm, -10, th, sz); T = tool_M(th, al_sweep(th)); o = [("obj", tf(sol, M))]
                bad += hits(o, boxed([("sweeper", tf(s["sweeper"], T))]) + body, 0.3) + hits(placed(s, "front left", (th, al_sweep(th), BE_W), ("coxa", "link", "foot")), boxed(o))
            P(f"  {nm}: {sorted(set(bad)) or 'clear at 8 poses'}")
        m, cm = r4.com(mass_items(info, items(CROUCH)))
        fs = lambda sh: [tuple((mv(leg_mats(n, CROUCH[n])['foot'], np.array([[fl.XA0, 0, fl.FZ]]))[0][:2])) for n in SIDE if n != "front left"]
        P(f"three feet, crouched, front left up: margin {r4.balance_margin(cm, fs(0)):.1f} with no shift; {r4.balance_margin(cm + np.array([-20,-20,0]), fs(0)):.1f} with the body moved 20 back and 20 right")
        # ---- swap
        o = np.array([UA, (SK1 + SK0) / 2, ZT_TOP - TNG]); seat = Tr(*o); F0 = np.linalg.inv(chain(AL_P, BE_W)[1])
        path = [chain(al_lift(d), BE_W)[1] @ F0 @ seat for d in range(15, -1, -1)]
        ok = True
        for row, d in zip(r4.insertion(path, seat), range(15, -1, -1)):
            tol = FLANK + TAP * d if d < TNG else None
            al = al_lift(d)
            bad = pose_check(s, work(TH_P, al)); ok &= not bad and (tol is None or row[1] <= tol)
            P(f"  dock {d:2d} mm to go: sideways {row[1]:.2f}, tilt {row[2]:.2f}, twist {row[3]:.2f}; lead-in {'not engaged yet' if tol is None else '%.2f' % tol}; clashes {bad or 'none'}")
        al = al_lift(0); bad = []
        for k in np.arange(0, 22.1, 0.5):
            th = TH_P + k; T = tool_M(th, al_sweep(th)); bad += [f"{k}:{h}" for h in hits([("sweeper", tf(s["sweeper"], T))], body, 0.3)]
        P("door swung out/in, every 0.5 deg over 22 deg against the drawer:", bad or "clear")
        up = tool_M(TH_P, al_lift(1.0)); P("held down? tool raised 1 mm with the leg, against the drawer header:", hits([("sweeper", tf(s["sweeper"], up))], boxed([("drawer", s["drawer"])]), 0.3) or "NOT held")
        bad = []
        for k in range(0, 13): bad += pose_check(s, {"front left": (TH_P + 10 * k, al_lift(LIFT), BE_W), "front right": SEAT["front right"]})
        P(f"empty leg arriving {LIFT:.0f} mm above the door, hip 45 to {TH_P:.0f}:", sorted(set(bad)) or "clear", "| swap", "OK" if ok else "FAILS")
        X = np.vstack([mv(np.asarray(M), PTS[n]) for n, M in items(work(TH_P, al_lift(LIFT)))]); P(f"highest point while docking: {X[:,2].max()-ZBEL:.1f} mm above the floor")
        P("one 0.24 deg servo step at the coupling: %.2f mm" % (math.radians(.24) * UA), "| across the leg the lead-in is %.2f seated, %.2f at 12 mm to go" % (GAP, GAP + YLEAD * 12 / TNG))
        raise SystemExit
    for n, _ in PRINTED: cq.exporters.export(s[n], os.path.join(HERE, "step", f"r4_low_drawer_{'thigh' if n == 'link' else n}.step"))
    import pictures_low_drawer as pic
    pic.render(sys.modules[__name__], s, files, info, dict(STAND=STAND, CROUCH=CROUCH, SEAT=SEAT, work=work, st=st, cr=cr, se=se), spp)
