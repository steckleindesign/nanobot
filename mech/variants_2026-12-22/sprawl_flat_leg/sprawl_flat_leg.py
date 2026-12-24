"""Round 2 variant "sprawl_flat_leg" (2026-12-22): chassis + leg CONCEPT. FOR REVIEW ONLY, nothing is fitted or ordered.

The one idea: EVERY SERVO LIES FLAT, so that the robot is as low as the hip joint allows.
  hip servo    lies along the body in a side rail, shaft vertical (45 x 25 footprint, 32 high). Round 1's
               `chassis_inline_low` pan and frame are used UNCHANGED (imported), both boards sit between the rails.
  knee servo   lies on its side pointing outward: long axis along the leg, shaft across the leg at the OUTER end,
               25 mm high. Its inner half is pushed into a sleeve that is part of the hip bracket.
  foot servo   lies on its side along the thigh, shaft at the thigh's outer end, 25 mm high. Its inner 17 mm sit in a
               cradle that is the thigh. Only the shin turns on it: a fork on the two discs and a 14 mm stick.
No servo stands on end. What is left as the tallest thing is the hip bracket itself: it has to reach over and under
the 32 mm hip servo to hold both of its discs (32 + 2 x 4.5 disc stack + 2 x 3 mm arms = 47 mm).

Printed parts (5 different, 14 pieces):
  pan, frame   chassis, from chassis_inline_low (see that script).
  coxa         hip-to-knee bracket: two 3 mm arms on the hip servo's discs, a back wall, and a five-sided sleeve for
               the knee servo whose floor is level with the lower arm.
  link         thigh: two plates on the knee servo's discs and a five-sided cradle for the foot servo.
  shin         foot piece: fork on the foot servo's discs, bridge, stick, standard tool rail, push-on rubber tip.

Angles. theta: hip, 0 = straight along the body away from the middle, 90 = straight out (drawn 45).
alpha: thigh above level. beta: shin leaning outward from vertical. gamma = 90 - beta + alpha: the bend at the
ankle, 0 = shin in line with the thigh, 90 = square to it. The parts are modelled at alpha = beta = 0.
Frames: leg frame as in chassis_concept (x outward, z up, hip axis = z axis, z = 0 = underside of the hip servo);
chassis solids X forward, Y left, same z. Pictures: Z up from the floor.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python sprawl_flat_leg.py [spp] [check]
  -> sprawl_flat_leg.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
from OCP.gp import gp_Trsf
HERE = os.path.dirname(os.path.abspath(__file__))
for p in (("..", "..", "chassis_concept"), ("..", "chassis_inline_low"), ("..", "..", "gripper_concept")):
    sys.path.insert(0, os.path.join(HERE, *p))
import chassis_concept as cc         # baseline: servo constants, helpers, rail, rubber tip. Importing builds nothing
import chassis_inline_low as cil     # round 1: the pan, frame, boards and their screws, used unchanged
import leg_gripper_concept as gr     # baseline leg gripper, for the fit check
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, HG, HR, c, T, ARM0, HY, COL
from chassis_inline_low import XH, YH, XE, NX, WALL, BZ, B2Z, YO1, TAILX, Rz, Tr, raise_about, mv, vol, bb
lc = cc.lc
TMP = lc.TMP

# ---- layout (the servo itself is cc's: 45.2 x 24.7 catalogue; 32 high, shaft 11 from the end, discs: ASSUMED) ----
TH = 3.0                             # hip bracket arms (baseline 4): every mm here is a mm of robot height, twice
ZT0, ZT1 = HC + ARM0, HC + ARM0 + TH             # top arm, on the hip servo's output disc
ZB1, ZB0 = -ARM0, -ARM0 - TH                     # bottom arm, on its idler disc
XW0, XW1, WH = 18.0, 22.0, 11.0      # bracket back wall (the hip servo's corner sweeps a 16.5 mm circle) and its half width
SW = 3.0                             # sleeve and cradle walls
CH = 3.6                             # sleeve back corners are cut along x - |y| = CH (leaves 1.5 mm at the pocket corner)
COXA = XW1 + c + (L - OFF)           # hip axis -> knee axis: 56.5. The knee servo's inner end is against the back wall
KZ = ZB1 + c + W / 2                 # knee axis height: the sleeve floor is the continuation of the bottom arm
YS, VS = HY + c + SW, W / 2 + c + SW # half width and half height of the sleeve / cradle over a lying servo
XS1 = COXA - HR - 1.0                # the sleeve ends here: the knee servo's discs start 1 mm further out
FEM = 55.0                           # knee axis -> ankle axis
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # thigh plates and shin fork arms, on the outer faces of the discs
UC0, UC1 = FEM - (L - OFF) - c - 3.3, FEM - 17.0   # thigh cradle along the thigh: back wall just outside the knee
                                     # servo's 16.5 mm corner sweep; outer end 17 mm short of the ankle so the fork can fold
TIB = 62.0                           # ankle axis -> floor with the shin vertical (baseline 90)
BR0, BR1 = 17.2, 21.2                # fork bridge, measured from the ankle axis (the foot servo's corner sweeps 16.5)
XA0, ZA0 = COXA + FEM, KZ            # ankle axis in the modelled pose (thigh level)
FZ = ZA0 - TIB                       # floor in the modelled pose
DG = (XA0 - cc.XA, 0.0, FZ - cc.FLOOR)           # moves baseline shin furniture (rail, tip, gripper) onto this shin
SPLAY, ALPHA, BETA = 45.0, 15.0, 29.0            # drawn stand: thigh 15 up, shin 29 out -> belly 30 mm
MASS = 1.1                           # kg, given in the brief for the torque numbers
RATED = 17.0                         # kg.cm at 6 V
CLR_BELLY, CLR_LEG, CLR_SHIN = 5.0, 3.0, 1.5     # crouch rule: under the chassis; under brackets, thighs, servos; under the shin stick

def gamma_of(alpha, beta):
    return 90.0 - beta + alpha

# ---------------------------------------------------------------- servos lying on their side
def servo_flat(xa, za):              # shaft along y at (xa, za), 11 mm from the OUTER end; 24.7 high
    return (box(xa - (L - OFF), xa + OFF, -HY, HY, za - W / 2, za + W / 2)
            .union(yc(xa, za, 6.0, HY, HY + HG)).union(yc(xa, za, 6.0, -HY - HG, -HY)))

def discs(xa, za):
    return yc(xa, za, HR, HY + HG, HY + ARM0).union(yc(xa, za, HR, -HY - ARM0, -HY - HG))

def disc_holes(p, xa, za):           # shaft access and four disc screws through both plates of a fork
    for y0, y1 in ((PY0 - 1, PY1 + 1), (-PY1 - 1, -PY0 + 1)):
        p = p.cut(yc(xa, za, 4.0, y0, y1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(yc(xa + 7 * math.cos(a), za + 7 * math.sin(a), 1.15, y0, y1))
    return p

# ---------------------------------------------------------------- printed leg parts
def coxa():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -WH, WH, ZT0, ZT1))
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW1, -WH, WH, ZB0, ZB1))
    wall = box(XW0, XW1, -WH, WH, ZB0, ZT1)
    zs1 = KZ + VS
    sleeve = rbox(XW0, XS1, -YS, YS, ZB0, zs1, 2.5, "|X").cut(box(XW1, XS1 + 1, -HY - c, HY + c, KZ - W / 2 - c, KZ + W / 2 + c))
    rib = (cq.Workplane("XZ").polyline([(XW1 - 0.5, ZT1), (XS1, zs1 - 0.5), (XW1 - 0.5, zs1 - 0.5)]).close().extrude(-5.0)
           .translate((0, -2.5, 0)))                                       # ties the tall back wall to the sleeve roof
    p = top.union(bot).union(wall).union(sleeve).union(rib)
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for x in (XW1 + 7.0, XW1 + 17.0):                                      # ASSUMED: screws into the knee servo's case, both sides
        for z in (KZ - 6.0, KZ + 6.0):
            p = p.cut(yc(x, z, 1.15, -YS - 1, YS + 1))
    p = p.cut(xc(0, KZ, 5.0, XW0 - 1, XW1 + 1))                            # PLACEHOLDER: lead hole through the back wall
    for sy in (1.0, -1.0):                                                 # back corners of the sleeve cut at 45 deg: more hip swing
        tri = [(XW0 - 1, sy * (XW0 - 1 - CH)), (XW0 - 1, sy * (YS + 1)), (YS + 1 + CH, sy * (YS + 1))]
        p = p.cut(cq.Workplane("XY").polyline(tri).close().extrude(zs1 - ZB0 + 2).translate((0, 0, ZB0 - 1)))
    return p

def thigh():
    """Modelled level. Frame of this function: u from the knee axis along the thigh, v up; moved to the leg at the end."""
    k = rbox(UC0, UC1, -PY1, PY1, -VS, VS, 3.0, "|X").cut(box(UC0 + 3.3, UC1 + 1, -PY0, PY0, -W / 2 - c, W / 2 + c))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(yc(0, 0, 11.0, y0, y1)).union(box(0, UC0 + 2, y0, y1, -11, 11))          # plate on a knee disc
        y0, y1 = sorted((sy * (HY + c), sy * (PY0 + 0.1)))
        for u in (UC0 + 5.3, UC0 + 14.3):                                                    # pads that locate the case sideways
            k = k.union(box(u, u + 4.0, y0, y1, -W / 2 - c, W / 2 + c))
            y2, y3 = sorted((sy * (HY - 1), sy * (PY1 + 1)))
            k = k.cut(yc(u + 2.0, 0, 1.15, y2, y3))                                          # ASSUMED: screw into the foot servo's case
    for v0, v1 in ((W / 2, VS + 1), (-VS - 1, -W / 2)):
        k = k.cut(rbox(UC0 + 7.0, UC1 - 4.0, -11, 11, v0, v1, 2.0))                          # windows, top and bottom: weight, leads
    k = k.cut(box(UC0 - 1, UC0 + 4.3, -9, 9, -6, 6))                                         # lead window in the back wall
    k = disc_holes(k, 0.0, 0.0)
    return k.translate((COXA, 0, KZ))

def shin():
    """Modelled vertical, outer face towards +x. Fork arms on the foot servo's discs, bridge, stick."""
    zb = ZA0 - BR1
    s = box(XA0 - COL, XA0 + COL, -PY1, PY1, zb, ZA0 - BR0)                                  # bridge
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(XA0, ZA0, 11.0, y0, y1)).union(box(XA0 - COL, XA0 + COL, y0, y1, zb, ZA0))
    taper = (cq.Workplane("XY").workplane(offset=zb - 14.0).rect(2 * COL, 2 * COL).workplane(offset=14.0).rect(2 * COL, 2 * PY1).loft()
             .translate((XA0, 0, 0)))
    s = s.union(taper).union(box(XA0 - COL, XA0 + COL, -COL, COL, FZ + 16.0, zb)).union(zc(XA0, 0, 5.5, FZ + 6.0, FZ + 16.0))
    s = disc_holes(s, XA0, ZA0)
    zl = FZ + (cc.RZ0 + cc.RZ1) / 2 - cc.FLOOR                                               # tool lock: M3 through the rail, nut slides in from the side
    return s.cut(xc(0, zl, 1.7, XA0 - 2, XA0 + COL + 1)).cut(box(XA0 + 1.5, XA0 + 4.2, -COL - 1, 2.9, zl - 2.9, zl + 2.9))

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
G_COXA, G_LINK, G_FOOT = ("coxa", "knee", "horn_knee"), ("link", "foot", "horn_foot"), ("shin", "rail_shin", "boot")
LEG_MOVING = G_COXA + G_LINK + G_FOOT
G_GRIP = ("g_base", "g_servo", "g_finger", "g_pad")
BODY = ("pan", "rail_nose", "frame", "board", "board2", "pillars", "screws_l", "screws_r", "screws_top")
CHASSIS = ("pan", "frame", "board", "board2", "pillars", "rail_nose", "screws_top", "screws_l")   # what the front left leg can meet
PRINTED = (("pan", 1), ("frame", 1), ("coxa", 4), ("link", 4), ("shin", 4))
COLOURS = dict(cil.COLOURS, g_base="#f2c230", g_servo="#2f5fc0", g_finger="#7fb2e5", g_pad="#141416", g_palm="#141416")
lc.ROUGH.update(g_palm=0.5, g_pad=0.5)

def chain(alpha, beta):
    """Leg-frame matrices for the thigh group and the shin group."""
    K = raise_about(COXA, KZ, alpha)
    ax, _, az, _ = K @ np.array([XA0, 0, ZA0, 1.0])
    return K, raise_about(ax, az, beta - alpha) @ K

def leg_frames(theta=SPLAY, dz=0.0, dx=0.0):
    out = []
    for sx, fr in ((1.0, "front"), (-1.0, "rear")):
        for sy, side in ((1.0, "left"), (-1.0, "right")):
            M = Tr(dx + sx * XH, sy * YH, dz) @ np.diag([sx, sy, 1.0, 1.0])
            out.append((f"{fr} {side}", M, M @ Rz(theta)))
    return out

def leg_items(theta=SPLAY, alpha=ALPHA, beta=BETA, dz=0.0, dx=0.0, grip_on=None):
    K, FB = chain(alpha, beta)
    items = []
    for name, M, MR in leg_frames(theta, dz, dx):
        foot = G_FOOT if name != grip_on else ("shin", "rail_shin", "g_palm") + G_GRIP
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in G_COXA] + [(n, MR @ K) for n in G_LINK] + [(n, MR @ FB) for n in foot]
    return items

def build():
    s = dict(hip=cc.servo_hip(), knee=servo_flat(COXA, KZ), foot=servo_flat(XA0, ZA0), horn_knee=discs(COXA, KZ), horn_foot=discs(XA0, ZA0),
             horn_hip=zc(0, 0, HR, HC + HG, HC + ARM0).union(zc(0, 0, HR, -ARM0, -HG)), coxa=coxa(), link=thigh(), shin=shin(),
             rail_shin=cc.rail_shin().translate(DG), boot=cc.boot().translate(DG), pan=cil.pan(), frame=cil.frame(),
             rail_nose=cc.rail_nose().translate((NX - cc.NX, 0, 0)), board=cil.board(BZ), board2=cil.board(B2Z), pillars=cil.pillars(),
             screws_l=cil.screws_hip(1), screws_r=cil.screws_hip(-1), screws_top=cil.screws_top(),
             g_base=gr.base().translate(DG), g_servo=gr.servo().translate(DG), g_palm=gr.palm().translate(DG),
             g_finger=gr.finger(gr.STOW).translate(DG), g_pad=gr.pad(gr.STOW).translate(DG))
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"sfl_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]                              # enough for any extreme of the part after a rigid move
    return s, files, info, pts

def extent(pts, items):
    P = np.vstack([mv(M if np.ndim(M) == 2 else Tr(*M), pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- clash checks (solids)
def tf(sol, M):
    t = gp_Trsf()
    t.SetValues(*[float(v) for v in np.asarray(M)[:3].ravel()])
    return cq.Workplane("XY").newObject([sol.val().moved(cq.Location(t))])

def group(s, names, M):
    return [(n, tf(s[n], M)) for n in names]

def boxed(parts):
    return [(n, p) + bb(p) for n, p in parts]

def hits(moving, static, tol=0.5):
    out = []
    for na, a in moving:
        lo, hi = bb(a)
        for nb, b, blo, bhi in static:
            if np.all(lo < bhi) and np.all(blo < hi) and vol(a, b) > tol:
                out.append(f"{na}/{nb}")
    return out

M0 = Tr(XH, YH, 0)                   # the front left hip on the chassis

def chassis_static(s):
    return boxed([(n, s[n]) for n in CHASSIS] + [("own hip servo", tf(s["hip"], M0))])

def scan(clash_at, start, step, limit):
    """Walk from `start` in 5-degree steps (sign of step) until clash_at(angle) is non-empty, then refine to 1 degree.
    Returns (last clear angle, what stops it)."""
    a, stop = start, []
    while abs(a - start) < limit:
        stop = clash_at(a + 5 * step)
        if stop:
            break
        a += 5 * step
    if stop:
        for _ in range(4):
            h = clash_at(a + step)
            if h:
                stop = h
                break
            a += step
    return a, stop

def hip_range(s, static):
    K, FB = chain(ALPHA, BETA)
    leg = group(s, G_COXA, np.eye(4)) + group(s, G_LINK, K) + group(s, G_FOOT, FB)
    at = lambda th: hits([(n, tf(p, M0 @ Rz(th))) for n, p in leg], static)
    assert not at(SPLAY), at(SPLAY)
    return scan(at, SPLAY, -1, 170), scan(at, SPLAY, 1, 170)

def knee_range(s, static):
    """Thigh with the foot servo in it, against the hip bracket, the knee servo and the chassis. The shin is left out:
    where it can go is the ankle's business."""
    MR = M0 @ Rz(SPLAY)
    st = static + boxed(group(s, ("coxa", "knee"), MR))
    at = lambda al: hits(group(s, ("link", "foot"), MR @ chain(al, 0.0)[0]), st)
    assert not at(ALPHA), at(ALPHA)
    return scan(at, ALPHA, -1, 175), scan(at, ALPHA, 1, 175)

def ankle_range(s, static, extra=()):
    """Shin (plus `extra` parts riding on it) against the thigh, the foot servo, the hip bracket, the knee servo and the
    chassis, thigh held at the drawn angle. In gamma: 0 = shin in line with the thigh, + = folded down and in."""
    MR = M0 @ Rz(SPLAY)
    K, _ = chain(ALPHA, BETA)
    st = static + boxed(group(s, ("coxa", "knee"), MR) + group(s, ("link", "foot"), MR @ K))
    at = lambda g: hits(group(s, G_FOOT + tuple(extra), MR @ chain(ALPHA, 90.0 + ALPHA - g)[1]), st)
    g0 = gamma_of(ALPHA, BETA)
    assert not at(g0), at(g0)
    return scan(at, g0, -1, 200), scan(at, g0, 1, 200)

def pose_clashes(s, static, alpha, beta, theta=SPLAY):
    """Every pair inside one leg, and the leg against the chassis, at the given pose."""
    MR = M0 @ Rz(theta)
    K, FB = chain(alpha, beta)
    leg = group(s, LEG_FIXED, M0) + group(s, G_COXA, MR) + group(s, G_LINK, MR @ K) + group(s, G_FOOT, MR @ FB)
    bad = hits(leg[2:], static)
    ok = ({"shin", "rail_shin"}, {"shin", "boot"})
    for i, (na, a) in enumerate(leg):
        for nb, b in leg[i + 1:]:
            if {na, nb} not in ok and vol(a, b) > 0.5:
                bad.append(f"{na}/{nb}")
    return bad

def body_clashes(s):
    bad = []
    for i, a in enumerate(BODY):
        for b in BODY[i + 1:]:
            if {a, b} != {"pan", "rail_nose"} and vol(s[a], s[b]) > 0.5:
                bad.append(f"{a}/{b}")
    for sx in (1.0, -1.0):                                                 # the four hip servos in their pockets
        for sy in (1.0, -1.0):
            for n in LEG_FIXED:
                h = cil.place(s[n], 0.0, sx, sy)
                bad += [f"{n} {sx:+.0f}{sy:+.0f}/{b}" for b in ("pan", "frame", "board", "board2", "screws_top") if vol(h, s[b]) > 0.5]
    return bad

def gripper_fit(s, static):
    """Baseline leg gripper on this shin's rail, drawn pose: base and servo against everything, finger swept closed to stowed."""
    MR = M0 @ Rz(SPLAY)
    K, FB = chain(ALPHA, BETA)
    st = static + boxed(group(s, ("coxa", "knee"), MR) + group(s, ("link", "foot", "horn_foot"), MR @ K) + group(s, ("shin",), MR @ FB))
    bad = hits(group(s, ("g_base", "g_servo"), MR @ FB), st, tol=0.3)
    if vol(s["g_base"], s["rail_shin"]) > 0.3:
        bad.append("g_base/rail_shin")
    for ang in range(-10, int(gr.STOW) + 1, 5):
        f = tf(gr.finger(ang).translate(DG), MR @ FB)
        bad += [f"finger at {ang}/{h.split('/')[1]}" for h in hits([("f", f)], st, tol=0.3)]
    return bad

# ---------------------------------------------------------------- heights (hull points)
class Heights:
    def __init__(self, pts, info):
        self.pts = pts
        self.link = np.vstack([pts[n] for n in G_LINK])
        self.shin = np.vstack([pts[n] for n in ("shin", "rail_shin")])
        self.belly = info["pan"][1][2]
        self.coxa_lo = min(info[n][1][2] for n in G_COXA)
        self.still_hi = max(info[n][2][2] for n in BODY + LEG_FIXED + G_COXA)
        self.body_hi = max(info[n][2][2] for n in BODY)
        self.coxa_hi = max(info[n][2][2] for n in G_COXA)

    def at(self, alpha, beta):
        K, FB = chain(alpha, beta)
        zl, zs, B = mv(K, self.link)[:, 2], mv(FB, self.shin)[:, 2], mv(FB, self.pts["boot"])
        floor = B[:, 2].min()
        fx = B[B[:, 2] < floor + 0.05, 0].mean()                           # where the rubber tip touches
        return dict(alpha=alpha, beta=beta, gamma=gamma_of(alpha, beta), floor=floor, foot=fx, arm=fx - COXA, belly=self.belly - floor,
                    under_coxa=self.coxa_lo - floor, under_link=zl.min() - floor, under_shin=zs.min() - floor,
                    legtop=max(self.coxa_hi, zl.max(), zs.max(), B[:, 2].max()) - floor, linktop=max(zl.max(), zs.max(), B[:, 2].max()) - floor,
                    h=max(self.still_hi, zl.max(), zs.max(), B[:, 2].max()) - floor)

def torque(arm, feet=2):             # kg.cm at the knee for a foot `arm` mm out from the knee axis
    return MASS / feet * arm / 10.0

def crouch(H, kr, ar, leg_clear):
    """Lowest overall height on a 1-degree grid of thigh and shin angles inside the clear joint ranges, tools off, standing on
    the four rubber tips with CLR_BELLY under the chassis, `leg_clear` under brackets / thighs / servos and CLR_SHIN (or
    leg_clear if smaller) under the shin stick. Among equal heights: the smallest knee torque."""
    best = None
    for al in range(max(-45, kr[0]), min(45, kr[1]) + 1):
        for be in range(-20, 131):
            if not ar[0] <= gamma_of(al, be) <= ar[1]:
                continue
            r = H.at(al, be)
            if r["belly"] < CLR_BELLY or min(r["under_coxa"], r["under_link"]) < leg_clear or r["under_shin"] < min(CLR_SHIN, leg_clear):
                continue
            key = (round(r["h"], 1), r["arm"])
            if best is None or key < best[0]:
                best = (key, r)
    return best[1]

def tallest(H, kr, ar):
    """Largest belly height on the same grid with the knee at or under half its rating in a trot, shin not leaning inward."""
    best = None
    for al in range(kr[0], min(45, kr[1]) + 1):
        for be in range(0, 91):
            if not ar[0] <= gamma_of(al, be) <= ar[1]:
                continue
            r = H.at(al, be)
            if abs(torque(r["arm"])) > RATED / 2 or min(r["under_coxa"], r["under_link"]) < CLR_LEG or r["under_shin"] < CLR_SHIN:
                continue
            if best is None or r["belly"] > best["belly"] + 1e-6:
                best = r
    return best

def centre_cross(pts, plane, step):
    """First hip angle, walking from the drawn one, at which the front left leg (drawn pose) reaches the robot's centre plane:
    plane 1 (Y = 0) = it would meet the other front leg if both swing in alike; plane 0 (X = 0) = the rear leg."""
    K, FB = chain(ALPHA, BETA)
    P = np.vstack([pts[n] for n in G_COXA] + [mv(K, pts[n]) for n in G_LINK] + [mv(FB, pts[n]) for n in G_FOOT])
    th = SPLAY
    while abs(th - SPLAY) < 180:
        if mv(M0 @ Rz(th), P)[:, plane].min() < 0:
            return th
        th += step
    return None

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    check = "check" in sys.argv
    s, files, info, PTS = build()
    H = Heights(PTS, info)
    static = chassis_static(s)
    # ---- joint ranges first: the crouch and tall-stand searches stay inside them
    (h0, hw0), (h1, hw1) = hip_range(s, static)
    (k0, kw0), (k1, kw1) = knee_range(s, static)
    (a0, aw0), (a1, aw1) = ankle_range(s, static)
    kr, ar = (int(k0), int(k1)), (a0, a1)
    st = H.at(ALPHA, BETA)
    lo_c = crouch(H, kr, ar, CLR_LEG)
    lo_b = crouch(H, kr, ar, 0.0)                                          # the brief's rule alone: 5 mm under the belly
    hi_s = tallest(H, kr, ar)
    fz = -st["floor"]                                                      # leg frame -> height above the floor, standing
    body_items = [(n, (0.0, 0.0, fz)) for n in BODY]
    lo, hi = extent(PTS, body_items + leg_items(dz=fz))
    tip = mv(M0 @ Rz(SPLAY) @ chain(ALPHA, BETA)[1], np.array([[XA0, 0.0, FZ + 8.5]]))[0]
    clo, chi = extent(PTS, [(n, np.eye(4)) for n in ("pan", "frame", "rail_nose", "screws_top")])
    grams, pieces, per_leg = 0.0, 0, 0.0
    rows = []
    for n, k in PRINTED:
        v, plo, phi = info[n]
        v += info["rail_nose"][0] if n == "pan" else info["rail_shin"][0] if n == "shin" else 0.0
        grams += k * v / 1000 * 1.01
        pieces += k
        per_leg += v / 1000 * 1.01 if k == 4 else 0.0
        rows.append(f"    {n:5s} {v / 1000:6.2f} cm3 = {v / 1000 * 1.01:5.1f} g nylon (x{k})   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm")
    moving = extent(PTS, [it for it in leg_items(dz=fz) if it[0] in LEG_MOVING][:len(LEG_MOVING)])
    g0 = gamma_of(ALPHA, BETA)

    print(f"layout: hip axes at X +-{XH:.1f}, Y +-{YH:.2f}; hip -> knee axis {COXA:.1f}, knee -> ankle {FEM:.0f}, ankle -> floor {TIB:.0f}; knee axis {KZ:.2f} above the hip servo's underside")
    print(f"servo orientations: hip lying along the body, shaft vertical ({L:.0f} x {W:.0f} footprint, {HC:.0f} high); knee and foot lying on their side, shaft across the leg "
          f"at the outer end ({L:.0f} along the leg, {HC:.0f} across, {W:.0f} high). None stands on end. 12 leg servos.")
    print(f"drawn stand: hip {SPLAY:.0f}, thigh {ALPHA:.0f} up, shin {BETA:.0f} out (ankle bend {g0:.0f})")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.1f} mm (length x width x height), no tools")
    print(f"chassis: {chi[0] - clo[0]:.0f} x {chi[1] - clo[1]:.0f} x {chi[2] - clo[2]:.1f} mm (round 1 inline_low pan + frame, incl. nose rail, tail block and screw heads)")
    print(f"stance: {2 * tip[0]:.0f} x {2 * tip[1]:.0f} mm between the feet (length x width); a foot is {st['foot']:.0f} mm out from its hip axis")
    print(f"belly: {st['belly']:.1f} mm (belly plate); the hip brackets and knee sleeves hang lower: {st['under_coxa']:.1f} mm; thighs {st['under_link']:.1f} mm")
    print(f"body top: {H.body_hi + fz:.1f} mm (frame screw heads); second board top {B2Z + 1.6 + fz:.1f}, main board top {BZ + 1.6 + fz:.1f}")
    print(f"leg top: {st['legtop']:.1f} mm = top arm of the hip bracket; thigh / foot servo / shin top out at {st['linktop']:.1f}, knee servo sleeve at {KZ + VS + fz:.1f}")
    print(f"lowest crouch: {lo_c['h']:.1f} mm overall, thigh {lo_c['alpha']:+d}, shin {lo_c['beta']:+d} out (ankle bend {lo_c['gamma']:.0f}); 1-degree grid search over thigh and shin "
          f"angles inside the clear joint ranges; rule: on the rubber tips, >= {CLR_BELLY:.0f} under the belly, >= {CLR_LEG:.0f} under brackets and thighs, >= {CLR_SHIN} under the shin stick")
    print(f"    there: belly {lo_c['belly']:.1f}, under the hip brackets {lo_c['under_coxa']:.1f}, under the thighs {lo_c['under_link']:.1f}; highest part = hip bracket top arm at "
          f"{H.still_hi - lo_c['floor']:.1f}; rest of the leg tops out at {lo_c['linktop']:.1f}, second board at {B2Z + 1.6 - lo_c['floor']:.1f}; first to touch if lowered further = "
          f"hip bracket bottom arm / knee sleeve floor")
    cx = mv(M0 @ Rz(SPLAY), np.array([[lo_c['foot'], 0.0, 0.0]]))[0]
    print(f"    there: feet {lo_c['foot']:.0f} mm from the hip axis = {2 * cx[0]:.0f} x {2 * cx[1]:.0f} mm apart; knee torque in a trot {torque(lo_c['arm']):.1f} kg.cm ({100 * torque(lo_c['arm']) / RATED:.0f} %)")
    print(f"    with ONLY the brief's rule (5 mm under the belly, nothing asked of the brackets): {lo_b['h']:.1f} mm, but the hip brackets are then {lo_b['under_coxa']:.1f} mm off the floor")
    print(f"    hard floor of this layout: hip bracket {ZT1 - ZB0:.0f} mm = hip servo {HC:.0f} + two disc stacks {2 * ARM0:.0f} + two arms {2 * TH:.0f}")
    print(f"tallest stand: belly {hi_s['belly']:.1f} mm ({hi_s['h']:.1f} overall) at thigh {hi_s['alpha']:+d}, shin {hi_s['beta']:+d} out; knee torque there {torque(hi_s['arm']):.1f} kg.cm. "
          f"Limited by leg length and the knee's clear range, not by torque: the longest possible arm, {FEM + TIB:.0f} mm, gives {torque(FEM + TIB):.1f} kg.cm, under {RATED / 2:.1f}")
    print(f"printed: {grams:.0f} g solid nylon, {pieces} pieces ({len(PRINTED)} different), whole robot incl. tool rails; per leg {per_leg:.0f} g, 3 pieces; 12 servos {12 * cc.SERVO_G:.0f} g")
    print("\n".join(rows))
    print(f"hip swing: {SPLAY - h0:.0f} forward, {h1 - SPLAY:.0f} backward of the drawn pose (clear from {h0:+.0f} to {h1:+.0f}; 0 = straight ahead, 90 = straight out)")
    print(f"    stops forward on {', '.join(hw0) or 'nothing (scan limit)'}; backward on {', '.join(hw1) or 'nothing (scan limit)'}")
    print(f"    front left leg reaches the centre plane Y = 0 (other front leg) at {centre_cross(PTS, 1, -1)} deg and X = 0 (rear leg on its side) at {centre_cross(PTS, 0, 1)} deg")
    print(f"knee range: thigh {k0:+.0f} to {k1:+.0f} from level = {ALPHA - k0:.0f} down, {k1 - ALPHA:.0f} up of the drawn pose; stops down on {', '.join(kw0) or 'nothing'}; up on {', '.join(kw1) or 'nothing'}")
    print(f"ankle range: bend {a0:+.0f} to {a1:+.0f} (0 = shin in line with the thigh) = {g0 - a0:.0f} outward / up, {a1 - g0:.0f} inward of the drawn pose; "
          f"stops outward on {', '.join(aw0) or 'nothing'}; inward on {', '.join(aw1) or 'nothing'}")
    print(f"knee torque: {torque(st['arm']):.1f} kg.cm standing in a trot (2 feet, {MASS} kg, foot {st['arm']:.0f} mm out from the knee axis) against {RATED:.0f} = {100 * torque(st['arm']) / RATED:.0f} %; "
          f"on four feet {torque(st['arm'], 4):.1f}")
    print(f"    hip overhang: the foot is {st['foot']:.0f} mm from the hip axis, so a trot puts {torque(st['foot']):.1f} kg.cm of BENDING across the hip servo's two discs (baseline reach {cc.XA:.0f} mm)")
    print(f"leg height: {moving[1][2] - moving[0][2]:.1f} mm, floor to the top of the hip bracket, for one leg's moving parts in the drawn pose; "
          f"bracket alone {ZT1 - ZB0:.0f}, lying knee servo in its sleeve {2 * VS:.1f}, thigh with the foot servo {2 * VS:.1f} thick")
    if check:
        gbad = gripper_fit(s, static)
        (ga0, gw0), _ = ankle_range(s, static, extra=("g_base", "g_servo", "g_finger"))
        print(f"gripper: {'yes, unchanged' if not gbad else 'NO: ' + str(sorted(set(gbad)))}: baseline leg gripper on this shin's rail (same 14 mm stick, same rail, same height above the floor), "
              f"drawn pose, finger swept -10..{gr.STOW:.0f} deg. With it fitted and stowed the ankle opens to bend {ga0:+.0f} instead of {a0:+.0f} (stops on {', '.join(gw0) or 'nothing'})")
        bad = body_clashes(s)
        print("clashes, chassis and hip servos:", bad if bad else "none")
        for label, al, be in (("drawn stand", ALPHA, BETA), ("lowest crouch", lo_c["alpha"], lo_c["beta"]), ("tallest stand", hi_s["alpha"], hi_s["beta"]),
                              ("modelled pose", 0.0, 0.0)):
            bad = pose_clashes(s, static, al, be)
            print(f"clashes, one leg in the {label} (all pairs in the leg + leg against chassis, hip {SPLAY:.0f}):", bad if bad else "none")
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "pan" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"sprawl_flat_leg_{'thigh' if n == 'link' else n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    # 1: the whole robot, baseline leg gripper on the front left shin rail
    t = (10, 0, 22)
    r1 = lc.shot("sfl_r1.png", files, body_items + leg_items(dz=fz, grip_on="front left"), cam=at(t, (0.74, 0.50, 0.46), 1040), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side, standing (left) and lowest crouch (right)
    DS, DC = -190.0, 195.0
    zc_ = -lo_c["floor"]
    two = ([(n, (DS, 0.0, fz)) for n in BODY] + leg_items(dz=fz, dx=DS)
           + [(n, (DC, 0.0, zc_)) for n in BODY] + leg_items(alpha=lo_c["alpha"], beta=lo_c["beta"], dz=zc_, dx=DC))
    t = (8, 0, 20)
    r2 = lc.shot("sfl_r2.png", files, two, cam=at(t, (0.0, -1.0, 0.24), 1840), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: one leg in the drawn pose
    K, FB = chain(ALPHA, BETA)
    one = [(n, Tr(0, 0, fz)) for n in LEG_FIXED + G_COXA] + [(n, Tr(0, 0, fz) @ K) for n in G_LINK] + [(n, Tr(0, 0, fz) @ FB) for n in G_FOOT]
    t = (62, 0, 26)
    r3 = lc.shot("sfl_r3.png", files, one, cam=at(t, (0.34, -0.84, 0.42), 640), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 4: chassis pulled apart upward; the front left leg pulled apart straight out sideways, in the modelled pose (thigh level,
    #    shin vertical). Each servo is drawn slid out of its sleeve the way it goes in.
    hips = [(n, M) for _, M, _ in leg_frames(dz=fz) for n in LEG_FIXED]
    MR = Tr(XH, YH, fz) @ Rz(90.0)
    ex = lambda n, dx, dz=0.0: (n, MR @ Tr(dx, 0, dz))
    lift = lambda n, dz: (n, (0.0, 0.0, fz + dz))
    apart = ([lift("pan", 0), lift("rail_nose", 0), lift("board", 0), lift("pillars", 34), lift("board2", 34), lift("frame", 74), lift("screws_top", 96)] + hips
             + [ex("coxa", 22), ex("knee", 62), ex("horn_knee", 62), ex("link", 98), ex("foot", 138), ex("horn_foot", 138),
                ex("shin", 172), ex("rail_shin", 172), ex("boot", 172, -16)])
    t = (30, 158, 48)
    r4 = lc.shot("sfl_r4.png", files, apart, cam=at(t, (0.84, 0.22, 0.50), 1150), target=t, fov=24, colours=COLOURS, floor=fz + FZ - 16, spp=spp)
    lc.sheet(os.path.join(HERE, "sprawl_flat_leg.png"), "Round 2: sprawl_flat_leg. Every servo lies flat; the hip bracket is the only tall thing left",
             [f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, belly {st['belly']:.0f} mm; lowest crouch {lo_c['h']:.0f} mm on its feet. Chassis = round 1 inline_low (hips along the body, both boards between). "
              f"Feet {2 * tip[0]:.0f} x {2 * tip[1]:.0f} mm apart.",
              f"What sets the height: the hip bracket, {ZT1 - ZB0:.0f} mm = hip servo {HC:.0f} + discs {2 * ARM0:.0f} + two arms {2 * TH:.0f}. Printed {grams:.0f} g, {pieces} pieces. Servo height {HC:.0f}, shaft offset, discs and all screw positions are assumed."],
             [(r1, "Whole robot, review colours\nDrawn stand: legs turned out 45, thigh 15 up, shin 29 out. Baseline leg gripper on the front left shin rail."),
              (r2, f"From the side: standing {hi[2]:.0f} mm (left), lowest crouch {lo_c['h']:.0f} mm (right)\nCrouch: {lo_c['under_coxa']:.0f} mm under the orange brackets, {lo_c['belly']:.1f} under the belly; the brackets are also the top."),
              (r3, "One leg\nHip: lying along the body, shaft vertical. Knee: on its side, pointing out. Foot: on its side in the thigh."),
              (r4, "Chassis and one leg pulled apart\nEach lying servo slides into a pocket: knee into the hip bracket, foot into the thigh. Shin = fork + stick.")],
             [("pan", COLOURS["pan"]), ("frame", COLOURS["frame"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("leg gripper", COLOURS["g_finger"]), ("servos", COLOURS["hip"]),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]), ("screws, pillars", cil.STEEL)], cols=2)
    print("sheet written")
