"""Leg variant "the servo is the link" for the baseline chassis (2026-12-22). FOR REVIEW ONLY: nothing is fitted or ordered.

Idea: the baseline stands the knee and foot servos on end and joins them with a separate two-plate link. Here the
servo cases are the leg. The knee servo lies ALONG the thigh and its case IS the thigh; the foot servo hangs from the
ankle and its case IS the upper shin. The printed parts shrink to three end pieces.

Servo orientations (all Hiwonder LX-16A / HX-20L, sizes and assumptions taken from chassis_concept.py):
  hip    unchanged: in the baseline tub, lying across the body, shaft vertical.
  knee   shaft along the body at the INNER end of the thigh, long end pointing outward. Its two discs are bolted to
         the hip bracket's fork; the case swings with the thigh.
  foot   shaft along the body at the TOP of the shin, long end pointing down. Its two discs are bolted to a fork on
         the outer end of the knee servo's case; the case swings with the shin.
  The ankle axis is put DV below the knee servo's centre line (a dog-leg). On the centre line the shin would hit the
  thigh a few degrees past the standing pose; the drop is what buys the fold range.

Three printed parts per leg (same colours as the baseline's parts with the same job):
  coxa   hip-to-knee bracket: the baseline's two arms on the hip servo's discs, joined to two cheeks that carry the
         knee servo's discs. No shelf, no back wall: the knee servo's tail turns between the cheeks.
  link   knee-to-foot bracket: an end plate and a top strap screwed to the outer end of the knee servo's case, with
         two cheeks that carry the foot servo's discs.
  shin   foot piece: a shallow cup screwed to the lower end of the foot servo's case, the baseline's 14 mm square leg
         with the standard tool rail, and the baseline's push-on rubber tip.

ASSUMED, as in the baseline: case height HC, shaft offset OFF, disc size, and EVERY screw position in a servo case.
New assumption here: that the case and its screw bosses can carry the leg's bending load. Leads are not drawn.
Axes of one leg as in the baseline: x outward, y along the body, z up, hip axis = z axis, z = 0 = underside of the hip
servo. Thigh frame: u along the knee servo from the knee axis, y, v up. Shin frame: ankle axis at 0, leg along -z.
Angles: knee = knee servo's long axis above level. Ankle = shin measured from the knee servo's long axis, 0 = straight
on, 90 = square to it, larger = folded under the thigh.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python leg_servo_as_link.py [spp] [check]
  -> leg_servo_as_link.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, zc, yc, xc, lc, L, W, HC, OFF, HG, HR, c, ARM0, ZT0, ZT1, ZB0, ZB1, HY, COL, XH, YH, SPLAY
TMP = lc.TMP
SLUG = "leg_servo_as_link"

# ---- layout ----
TC = 3.0                             # fork cheek thickness (the baseline's plates are 4)
COXA = 35.0                          # hip axis -> knee axis, as the baseline: the two 16.5 mm corner sweeps pass 2 mm apart
KZ = ZT1 - 11.0                      # knee axis height: the cheek's ring is flush with the top arm (baseline knee is 0.5 higher)
DU, DV = 55.0, 16.0                  # ankle axis in the thigh frame: along the knee servo, and BELOW its centre line
A = 25.0                             # drawn pose: knee servo this far above level, shin vertical (gives the baseline's belly height)
PY0, PY1 = HY + ARM0, HY + ARM0 + TC # cheeks, outside the discs
XB0, XB1 = 13.5, 19.0                # cross bars of the hip bracket (the knee servo's tail sweeps from x = 18.5 at knee height)
XC0, XWING = 17.5, 24.0              # cheeks start here, so their back edge passes the tub's front corner; the bars' wings reach this far along them
TP, TS = 3.0, 3.0                    # knee-to-foot bracket: end plate, top strap
U0, U1 = L - OFF + c, L - OFF + c + TP
V0, V1 = -W / 2, W / 2 + c + TS
CUP_F, CUP_H, LIP, TAPER = 3.0, 15.0, 6.0, 6.0       # foot piece: cup floor, wall height on the two screwed faces, lip on the other two, taper
WX, WY = W / 2 + c + 3.0, HY + c + 2.0
TIB = (L - OFF) + c + CUP_F + TAPER + 40.5           # ankle -> floor: servo, cup, taper, then the baseline's leg (rail and tip) unchanged
SZ0 = -(L - OFF) - c - CUP_F         # shin frame: underside of the cup
CZ0, CZ1 = -TIB + 16.0, SZ0 - TAPER  # straight leg, same heights above the floor as the baseline
RZ0, RZ1 = CZ0 + 1.5, CZ1 - 1.0      # shin rail, same as the baseline
FEM = math.hypot(DU, DV)
ca, sa = math.cos(math.radians(A)), math.sin(math.radians(A))
XA, ZA = COXA + DU * ca + DV * sa, KZ + DU * sa - DV * ca
FLOOR = ZA - TIB
NYLON = 1.01                         # g/cm3, as the baseline

# ---------------------------------------------------------------- placing
def thigh_to_leg(wp, a=A):
    return wp.rotate((0, 0, 0), (0, 1, 0), -a).translate((COXA, 0, KZ))

def shin_to_thigh(wp, psi):
    return wp.rotate((0, 0, 0), (0, 1, 0), psi - 90.0).translate((DU, 0, -DV))

def shin_to_leg(wp, a=A, psi=None):
    return thigh_to_leg(shin_to_thigh(wp, 90.0 + a if psi is None else psi), a)

def hull_plate(corners, cx, cz, r, y0, y1):
    """Plate in the x-z plane: the convex outline of some corner points and a circle, from y0 to y1."""
    from scipy.spatial import ConvexHull
    P = np.array(list(corners) + [(cx + r * math.cos(t), cz + r * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 48, endpoint=False)])
    pts = [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0)).union(yc(cx, cz, r, y0, y1))

def prism_xz(pts, y0, y1):
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def disc_holes(p, x, z, y0, y1):     # shaft access and four disc screws, along y
    p = p.cut(yc(x, z, 4.0, y0, y1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(x + 7 * math.cos(a), z + 7 * math.sin(a), 1.15, y0, y1))
    return p

# ---------------------------------------------------------------- servos and discs
def servo_thigh():                   # thigh frame: shaft along y at u = 0, long end towards +u
    return box(-OFF, L - OFF, -HY, HY, -W / 2, W / 2).union(yc(0, 0, 6.0, HY, HY + HG)).union(yc(0, 0, 6.0, -HY - HG, -HY))

def servo_shin():                    # shin frame: shaft along y at the top, long end down
    return cc.servo_side(0.0, 0.0)

def discs(x, z):
    return yc(x, z, HR, HY + HG, HY + ARM0).union(yc(x, z, HR, -HY - ARM0, -HY - HG))

# ---------------------------------------------------------------- printed leg parts
def coxa():                          # leg frame
    p = None
    for z0, z1 in ((ZT0, ZT1), (ZB0, ZB1)):                                # the baseline's two arms, each ending in a cross bar
        arm = zc(0, 0, 12.0, z0, z1).union(box(0, XB1, -12, 12, z0, z1)).union(box(XB0, XB1, -PY1, PY1, z0, z1))
        for sy in (1.0, -1.0):                                             # wings outside the knee servo's width: the cheeks hang from these
            y0, y1 = sorted((sy * (HY + 0.5), sy * PY1))
            arm = arm.union(box(XB0, XWING, y0, y1, z0, z1))
        p = arm if p is None else p.union(arm)
    for y0, y1 in ((PY0, PY1), (-PY1, -PY0)):                              # cheeks: from both wings to the knee servo's disc
        p = p.union(hull_plate([(XC0, ZB0), (XWING, ZB0), (XC0, ZT1)], COXA, KZ, 11.0, y0, y1))
        p = p.cut(prism_xz([(21.5, -1.0), (21.5, 29.0), (32.5, 12.0)], y0 - 1, y1 + 1))   # lightening window
        p = disc_holes(p, COXA, KZ, y0 - 1, y1 + 1)
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    return p

def link():                          # thigh frame (u, y, v)
    k = box(U0, U1, -PY1, PY1, V0, V1)                                     # end plate over the outer end of the knee servo
    k = k.union(box(U1 - 18.0, U1, -12, 12, W / 2 + c, V1))                # strap along the top of the case
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(hull_plate([(U0, V0), (U1, V0), (U1, V1), (U0, V1)], DU, -DV, 11.0, y0, y1))   # cheek to the foot servo's disc
        g = cq.Workplane("XY").polyline([(U1, sy * 16.5), (U1 + 5.0, sy * PY0), (U1, sy * PY0)]).close().extrude(V1 - V0).translate((0, 0, V0))
        k = disc_holes(k.union(g), DU, -DV, y0 - 1, y1 + 1)                # gusset in the corner, clear of the foot servo's sweep
    k = k.cut(rbox(U0 - 1, U1 + 1, -8, 8, -7, 7, 2.0, "|X"))               # window in the end plate: lighter, and the lead can pass
    for y in (-7.0, 7.0):                                                  # ASSUMED: two screws down through the strap into the case
        k = k.cut(zc(U1 - 12.0, y, 1.15, W / 2, V1 + 1))
    for y in (-11.5, 11.5):                                                # ASSUMED: two screws through the end plate into the case end
        k = k.cut(xc(y, 0.0, 1.15, U0 - 1, U1 + 1))
    return k

def shin():                          # shin frame
    top = SZ0 + CUP_F + CUP_H
    s = rbox(-WX, WX, -WY, WY, SZ0, top, 3.0)
    s = s.cut(box(-W / 2 - c, W / 2 + c, -HY - c, HY + c, SZ0 + CUP_F, top + 1))          # the servo's end sits in the cup
    s = s.cut(box(-W / 2 - c, W / 2 + c, -WY - 1, WY + 1, SZ0 + CUP_F + LIP, top + 1))    # only a low lip on the two disc faces
    taper = cq.Workplane("XY").workplane(offset=CZ1).rect(2 * COL, 2 * COL).workplane(offset=SZ0 - CZ1).rect(2 * WX, 2 * WY).loft()
    s = s.union(taper).union(box(-COL, COL, -COL, COL, CZ0, CZ1)).union(zc(0, 0, 5.5, -TIB + 6.0, CZ0))
    for y in (-8.0, 8.0):                                                  # ASSUMED: two screws through each wall into the servo's case
        s = s.cut(xc(y, SZ0 + CUP_F + 9.0, 1.15, -WX - 1, WX + 1))
    zl = (RZ0 + RZ1) / 2                                                   # tool lock: M3 through the rail, captive nut slid in from the side
    return s.cut(xc(0, zl, 1.7, -2, COL + 1)).cut(box(1.5, 4.2, -COL - 1, 2.9, zl - 2.9, zl + 2.9))

def rail_shin():                     # the standard tool rail, same size and same height above the floor as the baseline's
    zl = (RZ0 + RZ1) / 2
    return cc.dovetail_x(COL, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, COL - 1, COL + cc.RAIL_D + 1))

def boot():                          # the baseline's rubber tip
    f = -TIB
    return zc(0, 0, 8.5, f + 8.5, f + 17.0).union(cq.Workplane("XY").sphere(8.5).translate((0, 0, f + 8.5))).cut(zc(0, 0, 5.7, f + 6.0, f + 18.0))

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
LEG_MOVING = ("coxa", "knee", "horn_knee", "link", "foot", "horn_foot", "shin", "rail_shin", "boot")
THIGH = ("knee", "link", "horn_foot")                # what turns with the knee servo's case (the ankle discs are bolted to the link)
SHANK = ("foot", "shin", "rail_shin", "boot")        # what turns with the foot servo's case
COLOURS = dict(cc.COLOURS)
for _n in LEG_FIXED + LEG_MOVING:
    COLOURS["b_" + _n] = cc.COLOURS[_n]
lc.ROUGH.update(b_horn_hip=0.15, b_horn_knee=0.15, b_horn_foot=0.15, b_boot=0.5)

def local_parts():
    """Every part in its own frame: (frame, solid)."""
    return dict(hip=("leg", cc.servo_hip()), horn_hip=("leg", cc.horns()[0]), coxa=("leg", coxa()), horn_knee=("leg", discs(COXA, KZ)),
                knee=("thigh", servo_thigh()), link=("thigh", link()), horn_foot=("thigh", discs(DU, -DV)),
                foot=("shin", servo_shin()), shin=("shin", shin()), rail_shin=("shin", rail_shin()), boot=("shin", boot()))

def posed(P, a=A, psi=None, names=None):
    out = {}
    for n, (frame, sol) in P.items():
        if names and n not in names:
            continue
        out[n] = sol if frame == "leg" else thigh_to_leg(sol, a) if frame == "thigh" else shin_to_leg(sol, a, psi)
    return out

def baseline_leg():
    hh, hk, hf = cc.horns()
    return dict(hip=cc.servo_hip(), horn_hip=hh, coxa=cc.coxa(), knee=cc.servo_side(cc.COXA, cc.KZ), horn_knee=hk, link=cc.link(),
                foot=cc.servo_side(cc.XA, cc.ZA), horn_foot=hf, shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot())

def leg_matrices():
    a = math.radians(-SPLAY)
    R = np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    out = []
    for xh, d, fr in ((XH, -1.0, "front"), (-XH, 1.0, "rear")):
        for sd, side in ((1.0, "left"), (-1.0, "right")):
            M = np.array([[0, d, 0, xh], [sd, 0, 0, sd * YH], [0, 0, 1, -FLOOR], [0, 0, 0, 1.0]])
            out.append((f"{fr} {side}", M, M @ R))
    return out

def mesh(sol, tol=0.03, ang=0.15):
    vs, ts = sol.val().tessellate(tol, ang)
    return np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)

# ---------------------------------------------------------------- checks
def vol(a, b):
    try:
        ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
        if (ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin):
            return 0.0
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def first_hit(moving, fixed, lim=0.5):
    for a, sa_ in moving.items():
        for b, sb in fixed.items():
            if vol(sa_, sb) > lim:
                return f"{a}/{b}"
    return None

def clear_range(test, start, lo, hi, step=5.0):
    """Walk out from `start` both ways until test(angle) names a clash; edges refined to 1 deg. -> (lo, why, hi, why)"""
    res = []
    for sgn, end in ((-1.0, lo), (1.0, hi)):
        a, why = start, None
        while sgn * (end - a) > 0:
            why = test(a + sgn * step)
            if why:
                break
            a += sgn * step
        if why:
            for _ in range(int(step) - 1):
                w = test(a + sgn)
                if w:
                    why = w
                    break
                a += sgn
        res += [a, why or "end of the sweep"]
    return res

def to_leg_frame(sol, swing=SPLAY):  # a chassis solid seen from the front left leg turned `swing` forward (inverse of cc.front_left)
    return sol.translate((-XH, -YH, 0)).rotate((0, 0, 0), (0, 0, 1), -90).rotate((0, 0, 0), (0, 0, 1), swing)

def ankle_range(P, extra=None, fixed_extra=None):
    """Shin swept about the ankle, in the thigh frame. extra: more solids on the shin (shin frame)."""
    fixed = {n: P[n][1] for n in THIGH}
    if fixed_extra:
        fixed.update({n: s.translate((-COXA, 0, -KZ)).rotate((0, 0, 0), (0, 1, 0), A) for n, s in fixed_extra.items()})   # leg frame -> thigh frame at the drawn knee angle
    mov = {n: P[n][1] for n in SHANK}
    if extra:
        mov.update(extra)
    return clear_range(lambda psi: first_hit({n: shin_to_thigh(s, psi) for n, s in mov.items()}, fixed), 90.0 + A, -180.0, 200.0)

def knee_range(P, body, plo, phi):
    """Thigh swept about the knee with the leg at the drawn splay; the shin is kept vertical where the ankle allows."""
    fixed = {n: P[n][1] for n in ("hip", "horn_hip", "coxa", "horn_knee")}
    fixed.update(body)
    def test(a):
        psi = min(max(90.0 + a, plo + 2.0), phi - 2.0)
        return first_hit(posed(P, a, psi, THIGH + SHANK), fixed)
    return clear_range(test, A, -150.0, 160.0)

def swing_check(S, body):
    out = {}
    for sw in (-90, -75, -60, -45, -30, 0, 30, 45, 60, 75, 90):
        hits = []
        for a in ("coxa", "knee", "link", "foot", "shin"):
            m = cc.front_left(S[a], sw)
            for b, sb in body.items():
                if vol(m, sb) > 0.5:
                    hits.append(f"{a}/{b}")
        out[sw] = hits
    return out

def silhouette(meshes, e1, e2, px=4.0):
    """Area (cm2) and extent (mm) of the outline of some meshes seen along e1 x e2."""
    from PIL import Image, ImageDraw
    pr = [(V @ np.array([e1, e2], float).T, F) for V, F in meshes]
    lo = np.min([p.min(0) for p, _ in pr], axis=0)
    hi = np.max([p.max(0) for p, _ in pr], axis=0)
    im = Image.new("1", tuple(int(v) + 3 for v in (hi - lo) * px), 0)
    d = ImageDraw.Draw(im)
    for p, F in pr:
        q = (p - lo) * px + 1
        for t in F:
            d.polygon([tuple(q[i]) for i in t], fill=1)
    return np.asarray(im).sum() / px ** 2 / 100.0, hi - lo

def gripper_fit(P):
    """The baseline leg gripper, unchanged, on this shin. Done in the BASELINE's leg frame: this leg is moved there."""
    import leg_gripper_concept as lg
    D = (cc.XA - XA, 0.0, cc.FLOOR - FLOOR)
    mine = {n: s.translate(D) for n, s in posed(P, names=("knee", "link", "horn_foot", "foot", "shin", "rail_shin")).items()}
    g = dict(g_servo=lg.servo(), g_base=lg.base(), g_palm=lg.palm())
    a_empty = lg.close_on(g["g_palm"], 30, (g["g_base"], mine["shin"]))
    bad = []
    for a, sa_ in g.items():
        for b, sb in mine.items():
            if {a, b} == {"g_palm", "shin"}:
                continue
            v = vol(sa_, sb)
            if v > 0.3:
                bad.append((a, b, round(v, 1)))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 3):
        f = lg.finger(ang)
        for b, sb in mine.items():
            v = vol(f, sb)
            if v > 0.3:
                bad.append((f"finger at {ang}", b, round(v, 1)))
    back = (-cc.XA, 0.0, -cc.ZA + (cc.TIB - TIB))                           # baseline leg frame -> this shin frame
    on_shin = {n: s.translate(back) for n, s in dict(g, g_finger=lg.finger(lg.STOW)).items() if n != "g_palm"}
    return a_empty, bad, on_shin

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 64
    P = local_parts()
    S = posed(P)
    B = baseline_leg()
    chassis = dict(tub=cc.tub(), deck=cc.deck(), board=cc.board(), rail_nose=cc.rail_nose())
    a45 = math.radians(SPLAY)
    fx, fy = XH + XA * math.sin(a45), YH + XA * math.cos(a45)
    belly, top_board = -3.0 - FLOOR, cc.BZ + 1.6 - FLOOR
    print(f"drawn pose: knee servo {A:.0f} deg above level, shin vertical (ankle {90 + A:.0f} deg from the knee servo's axis)")
    print(f"hip axis -> knee axis {COXA:.0f} mm; knee -> ankle {FEM:.1f} mm ({DU:.0f} along the knee servo, {DV:.0f} below its centre line); ankle -> floor {TIB:.0f} mm"
          f"   [baseline {cc.COXA:.0f} / {cc.FEM:.0f} / {cc.TIB:.0f}]")
    print(f"knee axis z {KZ:.1f}; ankle ({XA:.1f}, {ZA:.1f}); floor {-FLOOR:.1f} below the hip servo's underside   [baseline {-cc.FLOOR:.1f}]")
    print(f"on the baseline chassis: belly {belly:.0f} mm, top of the board {top_board:.0f} mm above the floor; feet at X +-{fx:.0f}, Y +-{fy:.0f}: "
          f"stance {2 * fx:.0f} x {2 * fy:.0f} mm at {SPLAY:.0f} deg   [baseline belly 43, board 89, stance 209 x 209]")
    # --- weights
    g, gb = {}, {}
    for n in ("coxa", "link", "shin"):
        bb = P[n][1].val().BoundingBox()
        g[n], gb[n] = P[n][1].val().Volume() / 1000 * NYLON, B[n].val().Volume() / 1000 * NYLON
        print(f"  {n:5s} {g[n]:5.1f} g nylon (baseline {gb[n]:.1f})   {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm")
    leg_g, leg_gb = sum(g.values()), sum(gb.values())
    body_g = sum(chassis[n].val().Volume() for n in ("tub", "deck")) / 1000 * NYLON
    rail_g = P["rail_shin"][1].val().Volume() / 1000 * NYLON
    print(f"  printed per leg {leg_g:.1f} g against the baseline's {leg_gb:.1f} g ({100 * (1 - leg_g / leg_gb):.0f} % less); the rail adds {rail_g:.1f} g to either")
    print(f"  printed parts, whole robot: {4 * leg_g + body_g:.0f} g solid nylon (baseline {4 * leg_gb + body_g:.0f}); 14 printed parts (3 per leg + tub + deck), 12 servos {12 * cc.SERVO_G:.0f} g")
    # --- size and slimness
    Mm = {n: mesh(S[n], 0.1, 0.3) for n in LEG_MOVING}
    Mb = {n: mesh(B[n], 0.1, 0.3) for n in LEG_MOVING}
    zt, ztb = max(V[:, 2].max() for V, _ in Mm.values()) - FLOOR, max(V[:, 2].max() for V, _ in Mb.values()) - cc.FLOOR
    pts = np.vstack([(np.c_[V, np.ones(len(V))] @ MR.T)[:, :3] for _, _, MR in leg_matrices() for V, _ in Mm.values()])
    ext = pts.max(0) - pts.min(0)
    print(f"overall, drawn pose: {ext[0]:.0f} long x {ext[1]:.0f} wide over the legs x {max(zt, top_board):.0f} mm high (highest point of a leg {zt:.0f}, baseline leg {ztb:.0f}; board {top_board:.0f})")
    wy = lambda M, names: max(M[n][0][:, 1].max() for n in names) - min(M[n][0][:, 1].min() for n in names)
    print(f"width along the body (y): hip bracket {wy(Mm, ['coxa']):.0f}, bare thigh {2 * HY:.0f}, ankle fork {wy(Mm, ['link']):.0f}, foot piece {wy(Mm, ['shin']):.0f} mm"
          f"   [baseline: hip bracket {wy(Mb, ['coxa']):.0f}, link {wy(Mb, ['link']):.0f}, foot piece {wy(Mb, ['shin']):.0f}]")
    views = (("end-on from outside (along the leg)", (0, 1, 0), (0, 0, 1)), ("from the robot's front, leg at 45 deg", (0.7071, 0.7071, 0), (0, 0, 1)),
             ("from the side of the leg (along the body)", (1, 0, 0), (0, 0, 1)))
    sil = {}
    for name, e1, e2 in views:
        (am, em), (ab, eb) = silhouette(Mm.values(), e1, e2), silhouette(Mb.values(), e1, e2)
        sil[name] = (am, ab, em, eb)
        print(f"  outline {name}: {am:.1f} cm2, {em[0]:.0f} wide x {em[1]:.0f} high   [baseline {ab:.1f} cm2, {eb[0]:.0f} x {eb[1]:.0f}]")
    # --- torque
    arm, arm_b = XA - COXA, cc.XA - cc.COXA
    tq, tqb = 0.55 * arm / 10, 0.55 * arm_b / 10
    print(f"static knee torque, trot (1.1 kg on two feet, drawn pose): 0.55 kg x {arm:.1f} mm = {tq:.2f} kg.cm = {100 * tq / 17:.0f} % of 17 kg.cm   [baseline {tqb:.2f}]"
          f"; ankle: about zero, the foot is under the ankle axis")
    # --- clashes
    bad = []
    names = LEG_FIXED + LEG_MOVING
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}):
                continue
            v = vol(S[a], S[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    body = {n: chassis[n] for n in ("tub", "deck", "board")}
    for n in LEG_MOVING:
        for b, sb in body.items():
            v = vol(cc.front_left(S[n], SPLAY), sb)
            if v > 0.5:
                bad.append((n, b, round(v, 1)))
    print("clashes in the drawn pose (leg parts with each other, and with tub, deck, board):", bad if bad else "none")
    plo, w0, phi, w1 = ankle_range(P)
    print(f"ankle clear range, shin against thigh: {plo:.0f} to {phi:.0f} deg from the knee servo's axis ({phi - plo:.0f} deg; servo travel 240)."
          f" Stops: {w0} / {w1}. From the drawn pose: {phi - 90 - A:.0f} deg further under, {90 + A - plo:.0f} deg out and up")
    body_leg = {n: to_leg_frame(s) for n, s in body.items()}
    rest = dict({n: P[n][1] for n in ("hip", "horn_hip", "coxa", "horn_knee")}, **body_leg)
    plo2, w2, phi2, w3 = ankle_range(P, fixed_extra=rest)
    print(f"  same with the hip bracket, hip servo and chassis in place, knee at {A:.0f}: {plo2:.0f} to {phi2:.0f} deg. Stops: {w2} / {w3}")
    klo, w4, khi, w5 = knee_range(P, body_leg, plo, phi)
    print(f"knee clear range (leg at {SPLAY:.0f} deg splay, shin kept vertical where the ankle allows): {klo:.0f} to {khi:.0f} deg above level ({khi - klo:.0f} deg). Stops: {w4} / {w5}")
    a_empty, gbad, on_shin = gripper_fit(P)
    glo, w6, ghi, w7 = ankle_range(P, extra=on_shin)
    print(f"baseline leg gripper on this shin, unchanged: {'fits, no clash' if not gbad else gbad}; finger closes empty on the palm at {a_empty:.0f} deg (checked every 3 deg to stowed)."
          f" Ankle range with the gripper on, finger stowed: {glo:.0f} to {ghi:.0f} deg. Stops: {w6} / {w7}")
    if "check" in sys.argv:
        tools = dict(body, gripper=cc.gripper().translate((0, 0, FLOOR - cc.FLOOR)), gripper_servo=cc.gripper_servo().translate((0, 0, FLOOR - cc.FLOOR)))
        for k, v in swing_check(S, tools).items():
            print(f"  hip swing {k}: {', '.join(v) if v else 'clear'}")
        raise SystemExit
    # --- STEP, each part in its own frame
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, f in (("coxa", "hip_knee_bracket"), ("link", "knee_foot_bracket"), ("shin", "foot_piece")):
        sol = P[n][1].union(P["rail_shin"][1]) if n == "shin" else P[n][1]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{f}.step"))
    # --- meshes
    files = {}
    for n, sol in list(S.items()) + list(chassis.items()) + [("b_" + n, s) for n, s in B.items()]:
        files[n] = os.path.join(TMP, f"sl_{n}.ply")
        lc.write_flat(files[n], *mesh(sol))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    LEG = [(n, None) for n in LEG_FIXED + LEG_MOVING]
    t = (42, 0, -4)
    p1 = lc.shot("sl_1.png", files, LEG, cam=at(t, (0.45, -0.80, 0.34), 560), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    up = dict(hip=(0, 0, 0), horn_hip=(0, 0, 0), coxa=(34, 0, 0), knee=(70, 0, 0), horn_knee=(70, 0, 0), link=(70 + 26 * ca, 0, 26 * sa), foot=(128, 0, 2),
              horn_foot=(128, 0, 2), shin=(128, 0, -22), rail_shin=(128, 0, -22), boot=(128, 0, -40))
    t = (100, 0, -18)
    p2 = lc.shot("sl_2.png", files, list(up.items()), cam=at(t, (0.30, -0.88, 0.36), 790), target=t, fov=24, colours=COLOURS, floor=FLOOR - 40, spp=spp)
    Z = (0.0, 0.0, -FLOOR)
    t = (0, 0, 46)
    p3 = lc.shot("sl_3.png", files, [(n, Z) for n in chassis] + [(n, M) for _, M, _ in leg_matrices() for n in LEG_FIXED] + [(n, MR) for _, _, MR in leg_matrices() for n in LEG_MOVING],
                 cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    view = np.array((0.70, -0.60, 0.36))
    h = 92.0 * np.array((-view[1], view[0])) / math.hypot(view[0], view[1])   # the two legs are set apart across the picture, at the same depth
    both = [(n, (-h[0], -h[1], 0)) for n in LEG_FIXED + LEG_MOVING] + [("b_" + n, (h[0], h[1], FLOOR - cc.FLOOR)) for n in LEG_FIXED + LEG_MOVING]
    t = (38, 0, -6)
    p4 = lc.shot("sl_4.png", files, both, cam=at(t, view, 900), target=t, fov=24, colours=COLOURS, floor=FLOOR, spp=spp)
    am, ab = sil["end-on from outside (along the leg)"][:2]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Variant: the servo is the link. The knee servo's case is the thigh, the foot servo's case is the upper shin",
             [f"Three printed end pieces per leg, {leg_g:.0f} g against the baseline's {leg_gb:.0f} g. Hip to knee {COXA:.0f} mm, knee to ankle {FEM:.0f} mm, ankle to floor {TIB:.0f} mm. "
              f"On the baseline chassis: belly {belly:.0f} mm, feet {2 * fx:.0f} x {2 * fy:.0f} mm apart.",
              f"Clear ranges in the clash check: knee {klo:.0f} to {khi:.0f} deg from level, ankle {plo:.0f} to {phi:.0f} deg from the thigh servo's axis. "
              f"Servo case sizes and every screw position are assumed; leads are not drawn."],
             [(p1, f"One leg, review colours\nKnee servo lies along the thigh, {A:.0f} deg above level; the foot servo hangs from the ankle."),
              (p2, "Pulled apart\nHip bracket, knee servo, end bracket, foot servo, foot piece with the standard tool rail, rubber tip."),
              (p3, "Whole robot on the baseline chassis\nTub, deck, board and hip servos are the baseline's, unchanged."),
              (p4, f"This leg (left) beside the baseline leg (right), same scale\nWidth over the joints {wy(Mm, ['coxa']):.0f} against {wy(Mb, ['link']):.0f} mm; end-on outline {am:.0f} against {ab:.0f} cm2.")],
             [("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]), ("foot piece", COLOURS["shin"]), ("tool rail", COLOURS["rail_shin"]),
              ("servos", COLOURS["hip"]), ("servo discs", COLOURS["horn_hip"]), ("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("board", COLOURS["board"])], cols=2)
    print("sheet written")
