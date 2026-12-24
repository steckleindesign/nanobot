"""Variant "chassis_mammal" (2026-12-22): legs under the body, like a dog. FOR REVIEW ONLY: nothing here is fitted or ordered.

Compared with the baseline (mech/chassis_concept) every servo is turned:
  roll   first servo of a leg. It lies across the body in the chassis with its SHAFT ALONG THE BODY, so it swings the
         whole leg sideways (hip roll). Held like the baseline hip: the chassis grips its inner 21 mm, screws through
         the pocket walls into the case.
  pitch  second servo, shaft across the body. It stands on end (long end up, a "shoulder") just ahead of the roll
         servo, centred on the roll axis, so the two hip axes cross in one point. Swings the thigh fore and aft.
  knee   third servo, shaft across the body, inside the shin sleeve exactly as the baseline foot servo.
The leg works in a fore-aft plane in line with the chassis corner, not beside the body. That keeps the robot narrow,
but the thigh cannot swing back into the chassis: front knees point forward, rear knees point backward.

Five printed parts (14 pieces):
  tub      chassis lower half: four pockets for the roll servos, a cable channel down the middle, and a hollow snout
           between the front legs that carries the nose tool rail level with the front knees.
  deck     chassis lid: clamps the roll servos (2 x M3 into captive nuts) and carries the 100 x 60 mm board on posts.
  bracket  roll-to-pitch bracket: a C on the roll servo's two discs, with an upright that the pitch servo is screwed
           to from behind. Left-hand and right-hand versions (mirror images).
  thigh    two side plates on the discs of the pitch and knee servos, joined by a hood over the kneecap side.
  shin     the baseline foot piece, unchanged: sleeve round the knee servo, leg, tool rail, push-on rubber tip.

Axes: X forward, Y left, Z up. Parts are built as the FRONT LEFT leg with z = 0 at the roll axes, thigh and shin
straight down ("zero pose"), and are posed with matrices. Joint angles: roll + = foot outward; pitch + = thigh
forward of straight down; knee + = shin folded back from straight.
ASSUMED, as in the baseline: servo case height, shaft offset, disc size, every screw-hole position in a servo case.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python chassis_mammal.py [spp] [check]
  -> chassis_mammal.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc         # servo constants, shape helpers, the baseline foot piece; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, HG, HT, HR, c, T, ARM0
lc = cc.lc
TMP = lc.TMP

# ---- layout (all mm) ----
YR, XH = 42.0, 31.0                  # roll axis from the centre line; centre of a roll servo along the body
FEM, TIB = 60.0, cc.TIB              # pitch axis -> knee axis; knee axis -> floor along the shin (baseline foot piece)
TIP_R = 8.5                          # radius of the rubber tip (baseline boot)
HY = HC / 2
WT = 3.5                             # pocket walls on the two disc faces of a roll servo
ZC, ZS = W / 2 + c, W / 2 + c + 3.0  # inside and outside of the chassis floor and lid, from the roll axes
YIN = YR - (L - OFF)                 # inner end of a roll servo
YG = YR - 13.0                       # the chassis ends here: the bracket arms (12 mm discs) turn outside it
XE = XH + HY + c + WT                # front and back faces of the chassis
XR0 = XH - HY - c - WT               # bay side of the rear wall of a front pocket
XF0, XF1 = XH + HY + ARM0, XH + HY + ARM0 + T        # bracket arm on the front disc
XB0, XB1 = XH - HY - ARM0 - T, XH - HY - ARM0        # bracket arm on the rear disc
RW0, RW1 = 18.0, 22.0                # bracket wall round the roll servo's outer end (its corner sweeps 16.5 mm)
XP = XF1 + c + W / 2                 # pitch axis (and the hip point) along the body
ZU = L - OFF + c                     # top of the bracket's upright = top of the pitch servo
CK = HY + c                          # cheeks beside the pitch servo's upper half
PY0, PY1 = HY + ARM0, HY + ARM0 + T  # thigh side plates
HU0, HU1, HV0, HV1 = 13.0, FEM + 2.0, 17.5, 20.5     # thigh hood: along the thigh, and out from the line of the axes
NX = 122.0                           # front face of the snout
SN_Y, SN_Z = 9.0, 9.0                # snout half width and top
BZ = ZS + 2.5                        # underside of the board (room for the deck screw heads)
BOARD = cc.BOARD
STAND_A = 50.0                       # drawn standing pose: thigh this far forward; the knee angle puts the foot under the hip
MASS_KG, FEET_DOWN, SERVO_KGCM = 1.1, 2, 17.0        # trot: two feet carry the robot
NYLON = 1.01

def hexnut(x, y, z0, z1, af=5.7):    # M3 nut pocket, axis along z
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

# ---------------------------------------------------------------- servos and discs (front left, zero pose)
def servo_roll():                    # lies across the body, shaft along x at the outer end
    return (box(XH - HY, XH + HY, YIN, YR + OFF, -W / 2, W / 2)
            .union(xc(YR, 0, 6.0, XH + HY, XH + HY + HG)).union(xc(YR, 0, 6.0, XH - HY - HG, XH - HY)))

def servo_pitch():                   # stands on end ahead of the roll servo, shaft along y at the lower end
    return (box(XP - W / 2, XP + W / 2, YR - HY, YR + HY, -OFF, L - OFF)
            .union(yc(XP, 0, 6.0, YR + HY, YR + HY + HG)).union(yc(XP, 0, 6.0, YR - HY - HG, YR - HY)))

def servo_knee():                    # in the shin sleeve, long end down
    return cc.servo_side(XP, -FEM).translate((0, YR, 0))

def horns():
    roll = xc(YR, 0, HR, XH + HY + HG, XF0).union(xc(YR, 0, HR, XB1, XH - HY - HG))
    side = lambda z: yc(XP, z, HR, YR + HY + HG, YR + PY0).union(yc(XP, z, HR, YR - PY0, YR - HY - HG))
    return roll, side(0.0), side(-FEM)

# ---------------------------------------------------------------- printed leg parts (front left, zero pose)
def bracket():
    """Roll-to-pitch bracket. Arms on both discs of the roll servo, a wall round its outer end, an upright for the pitch servo."""
    b = box(XB0, XF1, YR + RW0, YR + RW1, -12, 12)
    for x0, x1 in ((XF0, XF1), (XB0, XB1)):
        b = b.union(xc(YR, 0, 12.0, x0, x1)).union(box(x0, x1, YR, YR + RW1, -12, 12))
    b = b.union(rbox(XF0, XF1, YR - 12, YR + 14, -6, ZU, 3.0, "|X"))                      # upright behind the pitch servo
    b = b.union(rbox(XF0, XF1, YR - CK - 3, YR + CK + 3, 14, ZU, 3.0, "|X"))              # its wide top
    for sy in (1.0, -1.0):                                                               # cheeks beside the servo's upper half
        y0, y1 = sorted((YR + sy * CK, YR + sy * (CK + 3)))
        b = b.union(box(XF1 - 0.5, XF1 + 12.0, y0, y1, 14, ZU))
    for x0, x1 in ((XF0 - 1, XF1 + 1), (XB0 - 1, XB1 + 1)):                               # shaft access and four disc screws per arm
        b = b.cut(xc(YR, 0, 4.0, x0, x1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            b = b.cut(xc(YR + 7 * math.cos(a), 7 * math.sin(a), 1.15, x0, x1))
    for y in (-8.0, 8.0):                                                                # ASSUMED: screws into the pitch servo's case
        for z in (18.0, 30.0):
            b = b.cut(xc(YR + y, z, 1.15, XF0 - 1, XF1 + 1))
    return b

def side_plate(y0, y1):              # thigh frame: u along the thigh, y, v towards the kneecap
    s = yc(0, 0, 11.0, y0, y1).union(yc(FEM, 0, 11.0, y0, y1)).union(box(0, FEM, y0, y1, -11, 11))
    return s.union(box(HU0, HU1, y0, y1, 0, HV1))

def thigh():
    k = side_plate(PY0, PY1).union(side_plate(-PY1, -PY0))
    k = k.union(rbox(HU0, HU1, -PY1, PY1, HV0, HV1, 1.2, "|X"))                           # hood: joins the plates, covers the knee lead
    for u in (0.0, FEM):
        for y0, y1 in ((PY0 - 1, PY1 + 1), (-PY1 - 1, -PY0 + 1)):
            k = k.cut(yc(u, 0, 4.0, y0, y1))
            for j in range(4):
                a = math.radians(45 + 90 * j)
                k = k.cut(yc(u + 7 * math.cos(a), 7 * math.sin(a), 1.15, y0, y1))
    return k.rotate((0, 0, 0), (0, 1, 0), 90).translate((XP, YR, 0))                      # u -> down, v -> forward

def from_baseline(sol):              # a baseline foot part (ankle axis at XA, ZA) hung on this leg's knee axis
    return sol.translate((XP - cc.XA, YR, -FEM - cc.ZA))

# ---------------------------------------------------------------- chassis (whole-robot axes, z = 0 at the roll axes)
def tub():
    t = rbox(-XE, XE, -YG, YG, -ZS, -ZC, 4.0)
    for sx in (1.0, -1.0):
        for a, b in ((XR0, XR0 + WT), (XE - WT, XE)):                                     # the two walls of a pocket pair
            x0, x1 = sorted((sx * a, sx * b))
            t = t.union(box(x0, x1, -YG, YG, -ZC, ZC))
        x0, x1 = sorted((sx * (XR0 + WT), sx * (XE - WT)))
        for sy in (1.0, -1.0):                                                           # end stops; the cable channel is between them
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, -ZC, ZC))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YG - 4.0), sy * YG))
        t = t.union(box(-XR0, XR0, y0, y1, -ZC, ZC))                                      # side walls of the middle bay
        t = t.union(zc(0, sy * 20.0, 4.5, -ZC, ZC)).union(box(-4.5, 4.5, min(sy * 20, sy * (YG - 4)), max(sy * 20, sy * (YG - 4)), -ZC, ZC))   # deck screw bosses
    snout = rbox(XE - 1, NX, -SN_Y, SN_Y, -ZS, SN_Z, 2.0, "|X")
    t = t.union(snout.cut(box(XE, NX - 8.0, -SN_Y + 2.5, SN_Y - 2.5, -ZS + 2.5, SN_Z - 2.5)))   # hollow: a nose tool's lead runs inside
    t = t.union(box(NX, NX + cc.RAIL_D, -cc.RAIL_F / 2, cc.RAIL_F / 2, -ZS, -ZS + 3.5))   # stop under the nose rail
    ch = YIN - c - 3.0
    t = t.cut(box(XE - WT - 1, XE + 1, -ch, ch, -ZC + 3.0, SN_Z - 2.5))                   # snout -> channel
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XR0 - 1), sx * (XR0 + WT + 1)))
        t = t.cut(box(x0, x1, -ch, ch, -ZC + 3.0, ZC - 6.0))                              # channel -> bay
        for sy in (1.0, -1.0):                                                           # ASSUMED: two screws per wall into the roll servo's case
            for y in (YIN + 6.0, YIN + 16.0):
                for a, b in ((XR0, XR0 + WT), (XE - WT, XE)):
                    x0, x1 = sorted((sx * a - sx, sx * b + sx))
                    t = t.cut(xc(sy * y, 0.0, 1.15, x0, x1))
    for sy in (1.0, -1.0):                                                               # deck screws: M3 down into a nut in the floor
        t = t.cut(zc(0, sy * 20.0, 1.7, -ZS - 1, ZC + 1)).cut(hexnut(0, sy * 20.0, -ZS - 0.1, -ZS + 2.6))
    zl = (-ZS + 3.5 + SN_Z) / 2                                                           # nose rail lock: M3 from the front, nut slot from above
    t = t.cut(xc(0, zl, 1.7, NX - 9, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, SN_Z + 1))
    return t

def rail_nose():
    zl = (-ZS + 3.5 + SN_Z) / 2
    return cc.dovetail_x(NX, 0, -ZS + 3.5, SN_Z).cut(xc(0, zl, 1.7, NX - 1, NX + cc.RAIL_D + 1))

def deck():
    d = rbox(-XE, XE, -YG, YG, ZC, ZS, 4.0)
    bl, bw, hx, hy = BOARD
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):                                                           # board posts: M3 from above, nut trapped over the servo
            d = d.union(zc(sx * hx / 2, sy * hy / 2, 3.5, ZC, BZ))
            d = d.cut(zc(sx * hx / 2, sy * hy / 2, 1.7, ZC - 1, BZ + 1)).cut(hexnut(sx * hx / 2, sy * hy / 2, ZC - 0.1, ZC + 2.5))
    for sy in (1.0, -1.0):
        d = d.cut(zc(0, sy * 20.0, 1.7, ZC - 1, ZS + 1))
    return d.cut(rbox(-8, 8, -11, 11, ZC - 1, ZS + 1, 3.0))                               # leads up to the board

def board():
    bl, bw, hx, hy = BOARD
    b = box(-bl / 2, bl / 2, -bw / 2, bw / 2, BZ, BZ + 1.6)
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            b = b.cut(zc(sx * hx / 2, sy * hy / 2, 1.5, BZ - 1, BZ + 3))
    return b

# ---------------------------------------------------------------- assembly and poses
GROUP = dict(tub="fixed", rail_nose="fixed", deck="fixed", board="fixed", roll="fixed", horn_roll="fixed",
             bracket="roll", pitch="roll", horn_pitch="roll",
             thigh="pitch", horn_knee="pitch",
             knee="knee", shin="knee", rail_shin="knee", boot="knee")
BODY = ("tub", "rail_nose", "deck", "board")
LEG = ("roll", "horn_roll", "bracket", "pitch", "horn_pitch", "thigh", "horn_knee", "knee", "shin", "rail_shin", "boot")
PRINTED = (("tub", 1), ("deck", 1), ("bracket", 4), ("thigh", 4), ("shin", 4))
TOUCH = ({"shin", "rail_shin"}, {"shin", "boot"}, {"tub", "rail_nose"})                  # joined or push-fit on purpose
COLOURS = dict(tub=cc.COLOURS["tub"], deck=cc.COLOURS["deck"], board=cc.COLOURS["board"], rail_nose=cc.COLOURS["rail_nose"],
               roll=cc.COLOURS["hip"], pitch=cc.COLOURS["hip"], knee=cc.COLOURS["hip"],
               horn_roll=cc.COLOURS["horn_hip"], horn_pitch=cc.COLOURS["horn_hip"], horn_knee=cc.COLOURS["horn_hip"],
               bracket=cc.COLOURS["coxa"], thigh=cc.COLOURS["link"], shin=cc.COLOURS["shin"], rail_shin=cc.COLOURS["rail_shin"], boot=cc.COLOURS["boot"])
lc.ROUGH.update(horn_roll=0.15, horn_pitch=0.15, horn_knee=0.15, board=0.3, boot=0.5)

def rot(axis, deg, p):
    a = math.radians(deg)
    cs, sn = math.cos(a), math.sin(a)
    R, T0, T1 = np.eye(4), np.eye(4), np.eye(4)
    if axis == "x":
        R[1, 1], R[1, 2], R[2, 1], R[2, 2] = cs, -sn, sn, cs
    else:
        R[0, 0], R[0, 2], R[2, 0], R[2, 2] = cs, sn, -sn, cs
    T0[:3, 3], T1[:3, 3] = -np.asarray(p, float), p
    return T1 @ R @ T0

def pose_M(th, al, ka):
    """Matrices of the four part groups of the front left leg for roll th, pitch al, knee ka (degrees)."""
    Ro, Pi, Kn = rot("x", th, (0, YR, 0)), rot("y", -al, (XP, 0, 0)), rot("y", ka, (XP, 0, -FEM))
    return dict(fixed=np.eye(4), roll=Ro, pitch=Ro @ Pi, knee=Ro @ Pi @ Kn)

def stand_pose(al=STAND_A):
    """Roll 0, thigh `al` forward, knee folded so the centre of the foot tip is under the hip."""
    be = math.degrees(math.asin(FEM * math.sin(math.radians(al)) / (TIB - TIP_R)))
    return (0.0, al, al + be)

def location(M):                     # a rigid 4x4 matrix as a cadquery location
    from OCP.gp import gp_Trsf
    tr = gp_Trsf()
    tr.SetValues(*[float(v) for v in M[:3].ravel()])
    return cq.Location(tr)

def moved(P, M):
    return P @ M[:3, :3].T + M[:3, 3]

def build():
    hr, hp, hk = horns()
    s = dict(tub=tub(), rail_nose=rail_nose(), deck=deck(), board=board(), roll=servo_roll(), horn_roll=hr, bracket=bracket(), pitch=servo_pitch(),
             horn_pitch=hp, thigh=thigh(), horn_knee=hk, knee=servo_knee(), shin=from_baseline(cc.shin()), rail_shin=from_baseline(cc.rail_shin()),
             boot=from_baseline(cc.boot()))
    files, info, cloud = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"cm_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        cloud[name] = V
    return s, files, info, cloud

def vol(a, b):
    try:
        return a.intersect(b).Volume()
    except Exception:
        return 0.0

def pose_clash(s, cloud, pose):
    """Clashes of the front left leg in a pose: its parts against the body and against each other across joints,
    and against the mirror-image legs (which move the same way, so they meet on the centre planes)."""
    Ms = pose_M(*pose)
    bb, shp = {}, {}
    for n in GROUP:
        P = moved(cloud[n], Ms[GROUP[n]])
        bb[n] = (P.min(0) - 0.1, P.max(0) + 0.1)
    def shape(n):
        if n not in shp:
            g = GROUP[n]
            shp[n] = s[n].val() if g == "fixed" else s[n].val().moved(location(Ms[g]))
        return shp[n]
    hits, names = [], list(GROUP)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if GROUP[a] == GROUP[b] or {a, b} in TOUCH:
                continue
            if np.any(bb[a][1] < bb[b][0]) or np.any(bb[b][1] < bb[a][0]):
                continue
            if vol(shape(a), shape(b)) > 0.5:
                hits.append(f"{a}/{b}")
    for n in GROUP:
        if GROUP[n] != "fixed":
            if bb[n][0][1] < 0.0:
                hits.append(f"{n}/right leg")
            if bb[n][0][0] < 0.0:
                hits.append(f"{n}/rear leg")
    return hits

def built_clash(s):
    """Parts that never move against each other, checked once."""
    bad, names = [], list(GROUP)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if GROUP[a] != GROUP[b] or {a, b} in TOUCH:
                continue
            v = vol(s[a].val(), s[b].val())
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    return bad

def sweep(s, cloud, joint, base, lo, hi, step=5):
    """Clear range of one joint, the other two held at the standing pose. Returns (lowest clear, highest clear, what stops it at each end)."""
    def at(v):
        p = list(base)
        p[joint] = v
        return pose_clash(s, cloud, tuple(p))
    start = step * round(base[joint] / step)
    ends = []
    for sgn, lim in ((-1, lo), (1, hi)):
        v, why = start, "end of the sweep"
        while (v + sgn * step) * sgn <= lim * sgn:
            h = at(v + sgn * step)
            if h:
                why = ", ".join(h[:3])
                break
            v += sgn * step
        ends.append((v, why))
    return ends

class Clouds:
    """Hull points of each moving group, for fast height searches."""
    def __init__(self, cloud):
        from scipy.spatial import ConvexHull
        self.g = {}
        for g in ("roll", "pitch", "knee"):
            P = np.vstack([cloud[n] for n in GROUP if GROUP[n] == g and n != "boot"])
            self.g[g] = P[ConvexHull(P).vertices]
        self.boot = cloud["boot"][ConvexHull(cloud["boot"]).vertices]
        self.fixed_top = max(cloud[n][:, 2].max() for n in GROUP if GROUP[n] == "fixed")
        self.fixed_x = max(cloud[n][:, 0].max() for n in GROUP if GROUP[n] == "fixed")

    def measure(self, pose):
        Ms = pose_M(*pose)
        B = moved(self.boot, Ms["knee"])
        k = int(np.argmin(B[:, 2]))
        P = {g: moved(self.g[g], Ms[g]) for g in self.g}
        allp = np.vstack(list(P.values()) + [B])
        return dict(floor=B[k, 2], contact=B[k], top=max(self.fixed_top, allp[:, 2].max()), low_other=min(p[:, 2].min() for p in P.values()),
                    lo=allp.min(0), hi=allp.max(0))

def torques(pose, contact):
    """Static joint torques (kg.cm) for a vertical load on the foot tip; leg weight and side forces ignored."""
    Ms = pose_M(*pose)
    F = np.array([0.0, 0.0, MASS_KG / FEET_DOWN])
    out = {}
    for name, p0, a0, M in (("roll", (0, YR, 0), (1, 0, 0), np.eye(4)), ("pitch", (XP, YR, 0), (0, 1, 0), Ms["roll"]), ("knee", (XP, YR, -FEM), (0, 1, 0), Ms["pitch"])):
        p, a = moved(np.array([p0], float), M)[0], M[:3, :3] @ np.array(a0, float)
        out[name] = abs(float(np.dot(np.cross(contact - p, F), a))) / 10.0
    return out

def crouch(s, cloud, K, rolls, tries=60):
    """Lowest overall height (top of the robot to the floor under the feet). Search on a 5 degree grid of pitch and knee
    for the given roll angles, keeping poses where: the foot tip is the lowest point by 2 mm, the belly is 8 mm clear,
    no joint needs more than half the servo's torque in a trot, the foot is within 45 mm fore-aft of the hip.
    Candidates are then clash-checked with the solids, lowest first."""
    cand = []
    for th in rolls:
        for al in range(0, 126, 5):
            for ka in range(40, 166, 5):
                m = K.measure((th, al, ka))
                if m["low_other"] < m["floor"] + 2.0 or -ZS < m["floor"] + 8.0 or abs(m["contact"][0] - XP) > 45.0 or m["lo"][1] < 0 or m["lo"][0] < 0:
                    continue
                tq = torques((th, al, ka), m["contact"])
                if max(tq.values()) > SERVO_KGCM / 2:
                    continue
                cand.append((m["top"] - m["floor"], (float(th), float(al), float(ka)), m, tq))
    cand.sort(key=lambda r: r[0])
    for h, pose, m, tq in cand[:tries]:
        if not pose_clash(s, cloud, pose):
            return h, pose, m, tq
    return None

def robot_items(pose, H, legs=((1, 1), (1, -1), (-1, 1), (-1, -1)), parts=LEG):
    Ms, items = pose_M(*pose), []
    for sx, sy in legs:
        Mi = np.diag([sx, sy, 1.0, 1.0])
        Mi[2, 3] = H
        items += [(n, Mi @ Ms[GROUP[n]]) for n in parts]
    return items

def shift(d, M):
    S = np.eye(4)
    S[:3, 3] = d
    return S @ M

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    s, files, info, cloud = build()
    K = Clouds(cloud)
    POSE = stand_pose()
    m = K.measure(POSE)
    H = -m["floor"]                                                       # roll axes above the floor, standing
    tq = torques(POSE, m["contact"])
    # the matrices and the solids must agree: compare a matrix-moved cloud with a cadquery-moved solid
    chk = s["shin"].rotate((XP, 0, -FEM), (XP, 1, -FEM), POSE[2]).rotate((XP, 0, 0), (XP, 1, 0), -POSE[1]).val().BoundingBox()
    P = moved(cloud["shin"], pose_M(*POSE)["knee"])
    assert abs(chk.xmin - P[:, 0].min()) < 0.3 and abs(chk.zmin - P[:, 2].min()) < 0.3, "pose matrices disagree with cadquery"
    front = max(m["hi"][0], K.fixed_x)
    length, width, height = front + m["hi"][0], 2 * m["hi"][1], m["top"] + H
    fx, fy = m["contact"][0], m["contact"][1]
    print(f"standing pose: roll {POSE[0]:.0f}, thigh {POSE[1]:.0f} deg forward, knee folded {POSE[2]:.1f} deg (inside angle {180 - POSE[2]:.1f}); "
          f"thigh {FEM:.0f} mm, shin {TIB:.0f} mm; hip point {H:.1f} above the floor, at X +-{XP:.1f}, Y +-{YR:.0f}")
    print(f"overall, standing: {length:.0f} long (snout and rail {K.fixed_x:.0f} ahead of centre, rear knees {m['hi'][0]:.0f} behind) x {width:.0f} wide over the legs x "
          f"{height:.0f} high (top of the pitch servos); top of the board {BZ + 1.6 + H:.0f}, belly {H - ZS:.0f} above the floor")
    print(f"chassis {2 * XE:.0f} long (+{NX + cc.RAIL_D - XE:.0f} snout and rail) x {2 * YG:.0f} wide ({2 * (YR + OFF):.0f} over the roll servo ends) x {2 * ZS:.0f} high")
    print(f"feet at X +-{fx:.0f}, Y +-{fy:.0f}: stance {2 * fx:.0f} long x {2 * fy:.0f} wide")
    grams, pieces = 0.0, 0
    for n, k in PRINTED:
        v, lo, hi = info[n]
        if n == "shin":
            v += info["rail_shin"][0]
        if n == "tub":
            v += info["rail_nose"][0]
        grams += k * v / 1000 * NYLON
        pieces += k
        print(f"  {n:8s} {v / 1000:6.2f} cm3 = {v / 1000 * NYLON:5.1f} g nylon (x{k})   {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm")
    print(f"  printed parts {grams:.0f} g solid nylon in {pieces} pieces (5 different, the bracket in two hands); 12 servos {12 * cc.SERVO_G:.0f} g")
    print(f"static torque standing in a trot ({MASS_KG} kg on {FEET_DOWN} feet): knee {tq['knee']:.2f}, hip pitch {tq['pitch']:.2f}, hip roll {tq['roll']:.2f} kg.cm "
          f"of {SERVO_KGCM:.0f} (knee uses {100 * tq['knee'] / SERVO_KGCM:.0f} %)")
    base_knee = MASS_KG / FEET_DOWN * (cc.XA - cc.COXA) / 10.0
    base_hip_arm = cc.XA
    print(f"  baseline, same load, from its constants: knee {base_knee:.2f} kg.cm, board top {cc.BZ + 1.6 - cc.FLOOR:.0f} above the floor, foot {base_hip_arm:.0f} mm out from the hip axis")
    bad = built_clash(s) + [h for h in pose_clash(s, cloud, POSE)]
    print("clashes in the drawn pose:", bad if bad else "none")
    if "check" in sys.argv:
        for j, name, lo, hi in ((0, "roll", -90, 90), (1, "pitch", -60, 150), (2, "knee", -60, 170)):
            (a, wa), (b, wb) = sweep(s, cloud, j, POSE, lo, hi)
            print(f"  {name:5s} clear from {a:.0f} to {b:.0f} deg in 5 deg steps (standing {POSE[j]:.0f}); stopped below by: {wa}; above by: {wb}")
        (a, wa), (b, wb) = sweep(s, cloud, 1, (0.0, POSE[1], 0.0), -60, 150)
        print(f"  pitch with the knee straight: clear from {a:.0f} to {b:.0f} deg; stopped below by: {wa}; above by: {wb}")
        for label, rolls in (("no roll", (0,)), ("legs rolled out as well", range(0, 61, 5))):
            r = crouch(s, cloud, K, rolls)
            if r is None:
                print(f"  crouch, {label}: no clear pose found")
                continue
            h, pose, mm, t2 = r
            print(f"  lowest crouch, {label}: overall {h:.0f} mm high at roll {pose[0]:.0f}, thigh {pose[1]:.0f}, knee {pose[2]:.0f} deg; board top {BZ + 1.6 - mm['floor']:.0f}, "
                  f"belly {-ZS - mm['floor']:.0f} above the floor; feet at X +-{mm['contact'][0]:.0f}, Y +-{mm['contact'][1]:.0f}; "
                  f"torque knee {t2['knee']:.1f}, pitch {t2['pitch']:.1f}, roll {t2['roll']:.1f} kg.cm")
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"mammal_{n}{'_left_front' if n == 'bracket' else ''}.step"))
    cq.exporters.export(s["bracket"].mirror("XZ"), os.path.join(HERE, "step", "mammal_bracket_right_front.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    Z = (0.0, 0.0, H)
    body = [(n, Z) for n in BODY]
    whole = body + robot_items(POSE, H)
    t = (12, 0, 66)
    r1 = lc.shot("cm_1.png", files, whole, cam=at(t, (0.72, 0.54, 0.42), 940), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    t = (0, 0, 74)
    r2 = lc.shot("cm_2.png", files, whole, cam=at(t, (1.0, 0.0, 0.24), 860), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    t = (XP + 8, YR, 70)
    r3 = lc.shot("cm_3.png", files, robot_items(POSE, H, legs=((1, 1),)), cam=at(t, (0.50, 0.78, 0.30), 640), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # pulled apart: chassis opened upwards, the front left leg taken off sideways and forwards
    Ms = pose_M(*POSE)
    lift = 75.0
    up = lambda n, d: (n, shift((d[0], d[1], d[2] + H + lift), Ms[GROUP[n]]))
    sd = Ms["knee"][:3, :3] @ np.array([0.0, 0.0, -1.0])                    # down the shin
    ex = [("tub", (0, 0, H + lift)), ("rail_nose", (0, 0, H + lift)), ("deck", (0, 0, H + lift + 30)), ("board", (0, 0, H + lift + 52))]
    ex += robot_items(POSE, H + lift, legs=((1, -1), (-1, 1), (-1, -1)), parts=("roll", "horn_roll"))
    ex += [up("roll", (0, 0, 0)), up("horn_roll", (0, 0, 0)), up("bracket", (0, 50, 0)), up("pitch", (42, 50, 0)), up("horn_pitch", (42, 50, 0)),
           up("thigh", (42, 124, 0)), up("horn_knee", (42, 50, 0)), up("knee", (42, 50, 0))]
    ex += [up(n, np.array([42, 50, 0]) + k * sd) for n, k in (("shin", 44.0), ("rail_shin", 44.0), ("boot", 64.0))]
    t = (50, 55, H + lift - 40)
    r4 = lc.shot("cm_4.png", files, ex, cam=at(t, (0.70, 0.56, 0.44), 1120), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, "chassis_mammal.png"), "Variant: legs under the body, like a dog (hip roll, hip pitch, knee)",
             [f"Same servo and foot piece as the baseline. Chassis {2 * XE:.0f} x {2 * YG:.0f} mm; standing {length:.0f} long x {width:.0f} wide x {height:.0f} high, feet {2 * fx:.0f} x {2 * fy:.0f} mm apart, "
              f"belly {H - ZS:.0f} mm and board {BZ + 1.6 + H:.0f} mm above the floor.",
              f"Standing in a trot the knee needs {tq['knee']:.1f} of the servo's {SERVO_KGCM:.0f} kg.cm. Front knees point forward, rear knees backward. Servo hole positions are assumed; leads are not drawn."],
             [(r1, "Whole robot, review colours\nThe roll servos lie in the chassis; each pitch servo stands ahead of (behind) its roll servo."),
              (r2, f"From the front\nFeet {2 * fy:.0f} mm apart, {width:.0f} mm over the legs; the snout carries the nose rail between the front knees."),
              (r3, "One leg (front left)\nRoll servo, bracket with the pitch servo on end, thigh on both discs, baseline foot piece."),
              (r4, "Chassis and one leg pulled apart\nDeck clamps the four roll servos and carries the board; the leg comes off as bracket, thigh, foot piece.")],
             [("tub + snout", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("roll-to-pitch bracket", COLOURS["bracket"]), ("thigh", COLOURS["thigh"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("servos", COLOURS["roll"]), ("servo discs", COLOURS["horn_roll"]),
              ("board", COLOURS["board"])], cols=2)
    print("sheet written")
