"""Leg and hip CONCEPT for the robot after rev E (2026-12-16). FOR REVIEW ONLY: nothing here is fitted, ordered
or checked for range of motion. Drawn from Paul's MG92B caliper measurements (hip bracket, 2026-12-02).

Paul's brief (2026-12-16): the give is in the knee-to-foot link; the hip must no longer hang from a horn screwed
to the PCB (it works loose): the hip servo is held by its EARS in the chassis and a new link joins its shaft to
the knee servo; leads should be hidden.

Four printed parts per leg:
  rail    part of the chassis. The hip servo drops in from above, shaft DOWN, ears on the rail, 2 x M2 + nuts.
          A half ring under the rail is a wide bearing face for the yoke.
  yoke    clamps the hip servo's horn (as the knee link does today) and holds the knee servo by its ears and
          round its back; carries the knee pin. Its top face runs on the rail's ring, so the weight of the robot
          goes rail -> ring -> yoke and the hip shaft only has to turn the leg.
  link    knee to foot, 35 mm as now. Two side plates joined over the top by a hood: one plate clamps the two
          horns, the other runs on a pin on the back of each servo, so each joint is held on both sides.
          The foot servo's lead runs under the hood.
  shin    wraps the foot servo (both ears, back, top), carries the ankle pin and the foot.
Axes: x = outward from the body, y = the way the knee shaft points (along the body), z = up. Hip axis = z axis,
z = 0 = the hip servo's shaft-end face.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python leg_concept.py [spp]
  -> leg_concept_hip.png, leg_concept_link.png, leg_concept_robot.png"""
import sys, os, math
import numpy as np
import cadquery as cq
import mitsuba as mi
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "shell"))
import shell_concepts as sc          # sets the Mitsuba variant; material and file helpers
from shell_concepts import plastic, srgb, TMP
from PIL import Image, ImageDraw, ImageFont

OUT = os.path.dirname(os.path.abspath(__file__))
T = mi.ScalarTransform4f

# ---- MG92B, measured by Paul 2026-12-02 ----
L, W, HC = 22.5, 12.0, 25.0          # body length, width, bottom to the flat case top
EAR_LEN, EAR_T, EAR_DROP = 31.0, 2.0, 2.5
HOLE_SP = 28.0
OFF = 5.0                            # shaft centre from the nearer short end
CAS_H, SPL_H = 4.0, 9.0              # round casing and spline tip above the case top
EO = (EAR_LEN - L) / 2               # ear overhang past the case end, 4.25
HORN_L, ARM_T = 16.5, 2.0            # horn: hub centre to tip, arm thickness
ARM_Z0 = 7.0                         # ASSUMED: horn arm's near face above the case top
# ---- layout ----
COXA, FEM, A = 20.0, 35.0, 15.0      # hip axis -> knee axis; knee axis -> ankle axis; link drawn this far above level
HY = HC / 2                          # knee and foot servo bodies are centred on y = 0: case top at y = +HY
KZ = -(ARM_Z0 + ARM_T + 3.0) - 0.5 - (OFF + EO)      # knee axis: upper ear just under the yoke plate
YOKE_Z0, YOKE_Z1 = -(ARM_Z0 + ARM_T + 3.0), -ARM_Z0   # yoke plate; the horn arm lies in a pocket in its top
COV_Z1 = -CAS_H - 0.3                # cover's top face = the bearing face
RAIL_Z0, RAIL_Z1 = EAR_DROP - 4.0, EAR_DROP
XA, ZA = COXA + FEM * math.cos(math.radians(A)), KZ + FEM * math.sin(math.radians(A))
PLATE_Y = (HY + ARM_Z0, HY + ARM_Z0 + 4.0)           # link's horn plate (pockets in its inner face)
COVER_Y = (HY + ARM_Z0 - 1.6, HY + ARM_Z0)
BACK_Y = (-HY - 8.5, -HY - 4.5)                      # link's back plate, on the pins
CAP_Y = (-HY - 4.0, -HY - 0.3)                       # the piece of yoke / shin behind each servo
HOOD_V = (11.8, 13.8)                # hood, above the line joining the axes (the short servo ends sweep 11.0)
HOOD_U = (20.0, FEM + 13.5)
PEG = 50.0                           # ankle axis down to the bottom of the hard foot; rubber tip 4 more
FLOOR = ZA - PEG - 4.0
HIPY, XF, XR, SPLAY = 39.3, -10.0, -90.0, 45.0   # whole robot: hip axis from the centre line, front and rear hip stations, legs turned out

def leg_items(moving=True, fixed=True):
    """Parts of the four legs with their leg -> robot matrices. Left and right legs are mirror images."""
    a = math.radians(-SPLAY)
    R = np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
    out = []
    for xh, d in ((XF, -1.0), (XR, 1.0)):
        for sd in (1.0, -1.0):
            M = np.array([[0, d, 0, xh], [sd, 0, 0, sd * HIPY], [0, 0, 1, -FLOOR], [0, 0, 0, 1.0]])
            if fixed:
                out += [(n, M) for n in ("rail", "hip", "screws_hip")]
            if moving:
                out += [(n, M @ R) for n in ("yoke", "yoke_cover", "knee", "foot", "horn_hip", "horn_knee", "horn_foot", "link", "link_cover", "shin", "boot", "screws")]
    return out

def shuttle_shell():
    """The Shuttle shell from mech/shell, widened to sit on the rails and cover the four hip servos."""
    import shell_site as ss
    z0 = -FLOOR
    sc.RIM = z0 + RAIL_Z1 - sc.ZB
    base = sc.contents
    def contents(back_top, cams):
        c = base(back_top, cams)
        for xh, d in ((XF, -1.0), (XR, 1.0)):
            xs = sorted((xh + d * (-OFF - EO), xh + d * (L - OFF + EO)))
            c.append((xs[0], xs[1], HIPY + W / 2, 0.0, z0 + HC - sc.ZB))
        return c
    sc.contents = contents
    parts, info, _ = ss.shuttle("shuttle_wide", shape=dict(b=50.0, H=42.0, p=4.6, n_f=7.0, n_b=6.5, xc=-50.0, taper=0.05, back_top=33.0, eye=(17.5, 27.0)))
    sc.contents = base
    return parts, info

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def yc(x, z, r, y0, y1):
    return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))

def to_leg(wp):                      # link frame (u along the link, y, v up from it; knee axis at 0) -> leg frame
    return wp.rotate((0, 0, 0), (0, 1, 0), -A).translate((COXA, 0, KZ))

def servo_hip():
    s = box(-W/2, W/2, -OFF, L - OFF, 0, HC).union(box(-W/2, W/2, -OFF - EO, L - OFF + EO, EAR_DROP, EAR_DROP + EAR_T))
    s = s.union(zc(0, 0, 5.9, -CAS_H, 0)).union(zc(0, 0, 2.4, -SPL_H, 0))
    for y in (-OFF + L/2 - HOLE_SP/2, -OFF + L/2 + HOLE_SP/2):
        s = s.cut(zc(0, y, 1.0, 0, 10))
    return s

def servo_side(x, z):                # shaft along +y at the upper end, long end down
    s = box(x - W/2, x + W/2, -HY, HY, z - (L - OFF), z + OFF)
    s = s.union(box(x - W/2, x + W/2, HY - EAR_DROP - EAR_T, HY - EAR_DROP, z - (L - OFF) - EO, z + OFF + EO))
    s = s.union(yc(x, z, 5.9, HY, HY + CAS_H)).union(yc(x, z, 2.4, HY, HY + SPL_H))
    for dz in (OFF - L/2 + HOLE_SP/2, OFF - L/2 - HOLE_SP/2):
        s = s.cut(yc(x, z + dz, 1.0, 0, HY))
    return s

EAR_UP, EAR_DN = OFF - L/2 + HOLE_SP/2, OFF - L/2 - HOLE_SP/2      # ear holes above / below a side servo's axis

def horns():
    hip = zc(0, 0, 3.5, -ARM_Z0 - ARM_T - 0.5, -ARM_Z0 + 2.5).union(box(0, HORN_L, -2.4, 2.4, -ARM_Z0 - ARM_T, -ARM_Z0))
    y0 = HY + ARM_Z0
    k = yc(0, 0, 3.5, y0 - 2.5, y0 + ARM_T + 0.5).union(box(0, HORN_L, y0, y0 + ARM_T, -2.4, 2.4))
    f = yc(FEM, 0, 3.5, y0 - 2.5, y0 + ARM_T + 0.5).union(box(FEM - HORN_L, FEM, y0, y0 + ARM_T, -2.4, 2.4))
    return hip, to_leg(k), to_leg(f)

def rail():
    r = box(-7, 9.5, -13, 25.5, RAIL_Z0, RAIL_Z1).union(zc(0, 0, 15.5, RAIL_Z0, RAIL_Z1).intersect(box(0, 16, -16, 16, -20, 20)))
    ring = zc(0, 0, 15.0, COV_Z1, RAIL_Z0).cut(zc(0, 0, 10.5, COV_Z1 - 1, RAIL_Z0 + 1)).intersect(box(-7, 15.5, -15, 15, -20, 20))
    r = r.union(ring)
    r = r.cut(box(-W/2 - 0.3, W/2 + 0.3, -OFF - 0.3, L - OFF + 0.3, -20, 20)).cut(zc(0, 0, 6.4, -20, 20))
    for y in (-OFF + L/2 - HOLE_SP/2, -OFF + L/2 + HOLE_SP/2):
        r = r.cut(zc(0, y, 1.15, -20, 20)).cut(cq.Workplane("XY").polygon(6, 4.7).extrude(1.8).translate((0, y, RAIL_Z0)))
    return r.cut(box(-7, -4.2, -13, -9.2, -20, 20))                     # notch: the leads go up here

def tray():                          # a little of the body for context: wall, floor
    return box(-9, -7, -13, 25.5, -17, RAIL_Z1).union(box(-34, -7, -13, 25.5, -17, -15.5))

def pcb():
    return box(-34, -9.3, -13, 25.5, -14.1, -12.5)

def yoke():
    y = box(0, COXA + W/2, -HY, 8, YOKE_Z0, YOKE_Z1).union(zc(0, 0, 6.5, YOKE_Z0, YOKE_Z1))
    y = y.union(zc(0, 0, 15.0, YOKE_Z0, YOKE_Z1).intersect(box(-2, 16, -15, 15, -30, 0)))
    spine = box(COXA - W/2 - 4.4, COXA - W/2 - 0.3, CAP_Y[0], 8, KZ - (L - OFF) - EO - 1.0, YOKE_Z0)
    up = box(COXA - W/2, COXA + W/2, 4, 8, KZ + OFF + 0.35, YOKE_Z0)
    dn = box(COXA - W/2 - 4.4, COXA + W/2, 4, 8, KZ - (L - OFF) - EO - 1.0, KZ - (L - OFF) - 0.35)
    cap = box(COXA - W/2 - 4.4, COXA + W/2 + 1, CAP_Y[0], CAP_Y[1], KZ - 8, KZ + 7.5)
    pin = yc(COXA, KZ, 3.0, BACK_Y[0] - 0.5, CAP_Y[0])
    y = y.union(spine).union(up).union(dn).union(cap).union(pin)
    y = y.cut(zc(0, 0, 3.9, -30, 0)).cut(box(0, HORN_L + 0.4, -2.75, 2.75, -ARM_Z0 - ARM_T - 0.1, 0))
    for dz in (EAR_UP, EAR_DN):
        y = y.cut(yc(COXA, KZ + dz, 1.15, 0, 9))
    return y

def yoke_cover():
    c = zc(0, 0, 15.0, YOKE_Z1, COV_Z1).intersect(box(-2, 16, -15, 15, -30, 0))
    return c.cut(zc(0, 0, 6.6, -30, 0))

def side_plate(y0, y1):
    s = yc(0, 0, 7.5, y0, y1).union(yc(FEM, 0, 7.5, y0, y1)).union(box(0, FEM, y0, y1, -7.5, 7.5))
    return s

def link():
    k = side_plate(*PLATE_Y).union(side_plate(*BACK_Y))
    outer = box(HOOD_U[0], HOOD_U[1], BACK_Y[0], PLATE_Y[1], -2.0, HOOD_V[1]).edges("|Y").fillet(6.0)
    inner = box(HOOD_U[0] - 12, HOOD_U[1] - 2.0, BACK_Y[1], PLATE_Y[0], -24.0, HOOD_V[0]).edges("|Y").fillet(4.0)
    k = k.union(outer.cut(inner))                                                                # hood and end wall, one rounded piece
    for u in (26.0, 40.0):                                                                       # lead clips
        k = k.union(box(u, u + 2.5, BACK_Y[1], BACK_Y[1] + 4.2, HOOD_V[0] - 4.6, HOOD_V[0] - 3.4))
        k = k.union(box(u, u + 2.5, BACK_Y[1] + 3.2, BACK_Y[1] + 4.2, HOOD_V[0] - 4.6, HOOD_V[0]))
    for u in (0.0, FEM):
        k = k.cut(yc(u, 0, 3.9, PLATE_Y[0] - 1, PLATE_Y[1] + 1)).cut(yc(u, 0, 3.15, BACK_Y[0] - 1, BACK_Y[1] + 1))
    k = k.cut(box(0, HORN_L + 0.4, PLATE_Y[0] - 0.1, PLATE_Y[0] + ARM_T + 0.1, -2.75, 2.75))
    k = k.cut(box(FEM - HORN_L - 0.4, FEM, PLATE_Y[0] - 0.1, PLATE_Y[0] + ARM_T + 0.1, -2.75, 2.75))
    return to_leg(k)

def link_cover():
    c = yc(0, 0, 7.5, *COVER_Y).union(yc(FEM, 0, 7.5, *COVER_Y)).union(box(0, FEM, COVER_Y[0], COVER_Y[1], -7.5, 7.5))
    for u in (0.0, FEM):
        c = c.cut(yc(u, 0, 3.9, COVER_Y[0] - 1, COVER_Y[1] + 1))
    return to_leg(c)

def shin():
    s = box(XA - 7, XA + 7, CAP_Y[0], CAP_Y[1], ZA - (L - OFF) - 6.0, ZA + 7.5)                  # behind the servo
    s = s.union(yc(XA, ZA, 3.0, BACK_Y[0] - 0.5, CAP_Y[0]))                                      # ankle pin
    s = s.union(box(XA - 7, XA + 7, CAP_Y[0], 8, ZA + OFF + 0.35, ZA + 7.5))                     # over the top
    s = s.union(box(XA - 6, XA + 6, 4, 8, ZA + OFF + 0.35, ZA + OFF + EO))                       # behind the upper ear
    s = s.union(box(XA - 7, XA + 7, CAP_Y[0], 8, ZA - (L - OFF) - 6.0, ZA - (L - OFF) - 0.35))   # under it, behind the lower ear
    s = s.union(cq.Workplane("XY").circle(6.0).workplane(offset=14).circle(4.4).loft().translate((XA, -3, ZA - (L - OFF) - 6.0 - 14)).mirror("XY", (0, 0, ZA - (L - OFF) - 6.0 - 7)))
    s = s.union(zc(XA, -3, 4.4, ZA - PEG, ZA - (L - OFF) - 6.0 - 13.9)).union(cq.Workplane("XY").sphere(4.4).translate((XA, -3, ZA - PEG)))
    for dz in (EAR_UP, EAR_DN):
        s = s.cut(yc(XA, ZA + dz, 1.15, 0, 9))
    return s

def boot():
    return zc(XA, -3, 5.4, ZA - PEG - 1.5, ZA - PEG + 9).union(cq.Workplane("XY").sphere(5.4).translate((XA, -3, ZA - PEG - 1.5))).cut(box(XA - 9, XA + 9, -12, 6, FLOOR - 9, FLOOR))

def screws():
    def hz(x, y, z, up=True, r=1.9):
        return zc(x, y, r, z, z + 1.4) if up else zc(x, y, r, z - 1.4, z)
    def hy_(x, z, y, r=1.9, out=1):
        return yc(x, z, r, y, y + 1.4) if out > 0 else yc(x, z, r, y - 1.4, y)
    fixed = hz(0, -OFF + L/2 - HOLE_SP/2, EAR_DROP + EAR_T).union(hz(0, -OFF + L/2 + HOLE_SP/2, EAR_DROP + EAR_T))
    s = hz(5.0, 6.8, YOKE_Z0, False).union(hz(5.0, -6.8, YOKE_Z0, False))
    for x, z in ((COXA, KZ), (XA, ZA)):
        s = s.union(hy_(x, z + EAR_UP, HY - EAR_DROP)).union(hy_(x, z + EAR_DN, HY - EAR_DROP))
        s = s.union(hy_(x, z, BACK_Y[0] - 0.5, r=2.8, out=-1))
    lk = yc(17.5, 5.0, 1.9, PLATE_Y[1], PLATE_Y[1] + 1.4).union(yc(17.5, -5.0, 1.9, PLATE_Y[1], PLATE_Y[1] + 1.4))
    return fixed, s.union(to_leg(lk))

def link_pt(u, y, v):
    a = math.radians(A)
    return np.array([COXA + u * math.cos(a) - v * math.sin(a), y, KZ + u * math.sin(a) + v * math.cos(a)])

def tube_mesh(pts, r, n=12, sub=10):
    """Smooth tube through the points (Catmull-Rom), as a triangle mesh."""
    P = np.asarray(pts, float)
    Q = np.vstack([2 * P[0] - P[1], P, 2 * P[-1] - P[-2]])
    C = []
    for i in range(1, len(Q) - 2):
        for t in np.linspace(0, 1, sub, endpoint=False):
            C.append(0.5 * ((2 * Q[i]) + (-Q[i-1] + Q[i+1]) * t + (2*Q[i-1] - 5*Q[i] + 4*Q[i+1] - Q[i+2]) * t*t + (-Q[i-1] + 3*Q[i] - 3*Q[i+1] + Q[i+2]) * t**3))
    C = np.array(C + [P[-1]])
    tan = np.gradient(C, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    nrm = np.cross(tan[0], [0.3, 0.5, 0.8]); nrm /= np.linalg.norm(nrm)
    V = []
    for c, t in zip(C, tan):
        nrm = nrm - (nrm @ t) * t; nrm /= np.linalg.norm(nrm)
        b = np.cross(t, nrm)
        for k in range(n):
            a = 2 * math.pi * k / n
            V.append(c + r * (math.cos(a) * nrm + math.sin(a) * b))
    V = np.array(V)
    F = []
    for i in range(len(C) - 1):
        for k in range(n):
            a, b_, c_, d = i*n + k, i*n + (k+1) % n, (i+1)*n + (k+1) % n, (i+1)*n + k
            F += [(a, b_, c_), (a, c_, d)]
    return V, np.array(F)

def leads():
    yb = BACK_Y[1] + 2.2
    foot = [(XA - 6.4, -7.0, ZA - 13.0), (XA - 9.5, -9.5, ZA - 6.0), link_pt(41.0, yb, HOOD_V[0] - 2.0), link_pt(27.0, yb, HOOD_V[0] - 2.0),
            link_pt(15.0, yb - 1.0, 14.5), (COXA - 2.0, CAP_Y[0] - 3.0, KZ + 14.5), (7.0, CAP_Y[0] - 2.0, -9.0), (-1.5, -13.5, -6.0),
            (-5.6, -11.2, -1.0), (-5.6, -11.2, 12.0), (-9.5, -9.0, 20.0)]
    knee = [(COXA - 1.0, -HY - 0.2, KZ - 15.0), (COXA - 4.0, -HY - 2.5, KZ - 11.5), (COXA - 8.0, CAP_Y[0] - 2.5, KZ - 4.0), (COXA - 9.0, CAP_Y[0] - 3.5, KZ + 6.0),
            (7.0, CAP_Y[0] - 4.5, -10.0), (-1.5, -15.5, -6.0), (-5.6, -13.0, -1.0), (-5.6, -13.0, 12.0), (-9.5, -11.5, 20.0)]
    hip = [(0.0, L - OFF - 0.2, 21.0), (0.0, L - OFF + 4.0, 22.5), (-6.0, L - OFF + 4.5, 24.0), (-10.0, L - OFF, 21.0)]
    Vs, Fs, n = [], [], 0
    for path in (foot, knee, hip):
        V, F = tube_mesh(path, 1.5)
        Vs.append(V); Fs.append(F + n); n += len(V)
    return np.vstack(Vs), np.vstack(Fs)

# ---------------------------------------------------------------- meshes
REVIEW = dict(rail="#c9c5bc", tray="#b5b0a6", pcb="#1d4a31", hip="#2f5fc0", knee="#2f5fc0", foot="#2f5fc0", horn_hip="#f2f2f0", horn_knee="#f2f2f0", horn_foot="#f2f2f0",
              body="#b5b0a6", beams="#c9c5bc", board="#1d4a31",
              yoke="#e8891f", yoke_cover="#f4bb62", link="#1f9488", link_cover="#73c9bd", shin="#8a63cf", boot="#141416",
              screws="#c4c7cb", leads="#c7541e")
REVIEW["screws_hip"] = REVIEW["screws"]
LOOK = dict(REVIEW, screws_hip="#8d9095", rail="#552a16", beams="#552a16", body="#17181b", tray="#17181b", hip="#17181b", knee="#17181b", foot="#17181b", horn_hip="#17181b", horn_knee="#17181b",
            horn_foot="#17181b", yoke="#8e4726",
            yoke_cover="#8e4726", link="#8e4726", link_cover="#8e4726", shin="#8e4726", leads="#17181b", screws="#8d9095")
ROUGH = dict(screws=0.12, screws_hip=0.12, boot=0.5, pcb=0.3, board=0.3, leads=0.35)

def write_flat(path, V, F):
    P = V[F]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    sc.write_ply(path, P.reshape(-1, 3), np.repeat(n, 3, axis=0), np.arange(len(P) * 3).reshape(-1, 3))

def build():
    hh, hk, hf = horns()
    solids = dict(rail=rail(), tray=tray(), pcb=pcb(), hip=servo_hip(), knee=servo_side(COXA, KZ), foot=servo_side(XA, ZA), horn_hip=hh, horn_knee=hk,
                  horn_foot=hf, yoke=yoke(), yoke_cover=yoke_cover(), link=link(), link_cover=link_cover(), shin=shin(), boot=boot())
    solids["screws_hip"], solids["screws"] = screws()
    z0 = -FLOOR                          # whole robot, shell axes: x forward (0 = board front edge), y left, z up from the floor
    wall = box(-103, 3, 30.3, 32.3, z0 - 17, z0 + RAIL_Z1)
    solids["body"] = (box(-103, 3, -32.3, 32.3, z0 - 17, z0 - 15.5).union(wall).union(wall.mirror("XZ"))
                      .union(box(1, 3, -32.3, 32.3, z0 - 17, z0 + RAIL_Z1)).union(box(-103, -101, -32.3, 32.3, z0 - 17, z0 + RAIL_Z1)))
    beam = box(XR + 25.5, XF - 25.5, HIPY - 7, HIPY + 9.5, z0 + RAIL_Z0, z0 + RAIL_Z1)
    solids["beams"] = beam.union(beam.mirror("XZ"))
    solids["board"] = box(-100, 0, -30, 30, z0 - 14.1, z0 - 12.5)
    files, info = {}, {}
    for name, s in solids.items():
        vs, ts = s.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"leg_{name}.ply")
        write_flat(files[name], V, F)
        info[name] = (s.val().Volume(), V.min(0), V.max(0))
    V, F = leads()
    files["leads"] = os.path.join(TMP, "leg_leads.ply")
    write_flat(files["leads"], V, F)
    return solids, files, info

def clashes(solids):
    printed, fixed = ("rail", "yoke", "yoke_cover", "link", "link_cover", "shin"), ("hip", "knee", "foot", "horn_hip", "horn_knee", "horn_foot", "tray", "pcb")
    pairs = [(a, b) for a in printed for b in fixed] + [(a, b) for i, a in enumerate(printed) for b in printed[i + 1:]]
    bad = []
    for a, b in pairs:
        try:
            v = solids[a].intersect(solids[b]).val().Volume()
        except Exception:
            v = 0.0
        if v > 0.5:
            bad.append((a, b, v))
    return bad

# ---------------------------------------------------------------- pictures
def mat(name, colours, ghost=()):
    b = plastic(colours[name], ROUGH.get(name, 0.26))
    if name in ghost:
        return {"type": "mask", "opacity": 0.28, "bsdf": b}
    return b

def shot(fname, files, items, cam, target, fov=24, colours=REVIEW, ghost=(), floor=FLOOR, spp=128, size=(1040, 780), extra=None):
    """items: [(part name, 4x4 matrix or (dx, dy, dz) or None)]"""
    tgt = np.asarray(target, float)
    scene = {"type": "scene", "integrator": {"type": "path", "max_depth": 8},
             "sensor": {"type": "perspective", "fov": fov, "to_world": T().look_at(origin=list(map(float, cam)), target=list(map(float, tgt)), up=[0, 0, 1]),
                        "film": {"type": "hdrfilm", "width": size[0], "height": size[1], "rfilter": {"type": "gaussian"}},
                        "sampler": {"type": "independent", "sample_count": spp}},
             "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.78, 0.79, 0.82]}},
             "key": {"type": "rectangle", "to_world": T().look_at(origin=[float(v) for v in tgt + [220, -260, 520]], target=list(map(float, tgt)), up=[0, 0, 1]) @ T().scale([220, 220, 1]),
                     "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.2, 4.1, 3.9]}}},
             "fill": {"type": "rectangle", "to_world": T().look_at(origin=[float(v) for v in np.asarray(cam, float) + 0.6 * (np.asarray(cam, float) - tgt)], target=list(map(float, tgt)), up=[0, 0, 1]) @ T().scale([150, 150, 1]),
                      "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [1.6, 1.6, 1.6]}}},
             "floor": {"type": "rectangle", "to_world": T().translate([0, 0, float(floor)]) @ T().scale([6000, 6000, 1]),
                       "bsdf": {"type": "diffuse", "reflectance": {"type": "rgb", "value": srgb("#dedad3")}}}}
    for i, (name, tr) in enumerate(items):
        if tr is None:
            M = T()
        elif np.ndim(tr) == 1:
            M = T().translate([float(v) for v in tr])
        else:
            M = T(np.asarray(tr, float))
        scene[f"p{i}"] = {"type": "ply", "filename": files[name], "to_world": M, "face_normals": True, "bsdf": {"type": "twosided", "bsdf": mat(name, colours, ghost)["bsdf"]} if name not in ghost
                          else mat(name, colours, ghost)}
    if extra:
        scene.update(extra)
    path = os.path.join(TMP, fname)
    mi.util.write_bitmap(path, mi.render(mi.load_dict(scene)), write_async=False)
    return path

def font(size, bold=False):
    try:
        return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()

def sheet(fname, title, sub, panels, legend, cols, cw=1040, ch=780):
    pad, head, cap = 22, 96 + 26 * (len(sub) - 1), 64
    rows = (len(panels) + cols - 1) // cols
    leg_h = 46 if legend else 0
    Wd, Hd = pad + cols * (cw + pad), head + rows * (ch + cap + pad) + leg_h + pad
    im = Image.new("RGB", (Wd, Hd), "#f6f4f0")
    d = ImageDraw.Draw(im)
    d.text((pad, 18), title, fill="#161616", font=font(34, True))
    for i, s in enumerate(sub):
        d.text((pad, 64 + 26 * i), s, fill="#444", font=font(19))
    for i, (path, caption) in enumerate(panels):
        x, y = pad + (i % cols) * (cw + pad), head + (i // cols) * (ch + cap + pad)
        im.paste(Image.open(path).convert("RGB").resize((cw, ch), Image.LANCZOS), (x, y))
        for k, line in enumerate(caption.split("\n")):
            d.text((x + 2, y + ch + 8 + 24 * k), line, fill="#222" if k == 0 else "#555", font=font(19, k == 0))
    x, y = pad, Hd - leg_h - 4
    for name, col in legend:
        d.rectangle((x, y + 4, x + 26, y + 26), fill=col, outline="#333")
        d.text((x + 34, y + 4), name, fill="#222", font=font(18))
        x += 50 + int(d.textlength(name, font=font(18)))
    im.save(os.path.join(OUT, fname))
    return os.path.join(OUT, fname)

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 128
    solids, files, info = build()
    print(f"knee axis z {KZ:.1f}, ankle ({XA:.1f}, {ZA:.1f}), floor {FLOOR:.1f} below the hip servo's shaft face")
    for n in ("rail", "yoke", "yoke_cover", "link", "link_cover", "shin"):
        v, lo, hi = info[n]
        print(f"  {n:11s} {v/1000:5.2f} cm3 = {v/1000*1.01:4.1f} g nylon   {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]-lo[2]:.0f} mm")
    bad = clashes(solids)
    print("clashes:", bad if bad else "none in the drawn pose")
    if "check" in sys.argv:
        raise SystemExit
    np.save(os.path.join(TMP, "leg_info.npy"), np.array([KZ, XA, ZA, FLOOR]))
    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    HIPSET = ["rail", "tray", "pcb", "hip", "yoke", "yoke_cover", "knee", "horn_hip", "horn_knee", "screws", "screws_hip"]
    ALL = HIPSET + ["link", "link_cover", "foot", "horn_foot", "shin", "boot", "leads"]
    # --- sheet 1: the hip
    t = (22, 0, -22)
    a = shot("lc_hip1.png", files, [(n, None) for n in ALL if n != "leads"], cam=at(t, (0.62, -0.62, 0.40), 400), target=t, fov=22, spp=spp)
    t = (10, 3, -16)
    b = shot("lc_hip2.png", files, [(n, None) for n in HIPSET if n not in ("screws", "screws_hip")], cam=at(t, (0.62, -0.60, -0.50), 250), target=t, fov=22, spp=spp, floor=FLOOR - 600)
    up = dict(rail=0, tray=0, pcb=0, hip=24, yoke_cover=-9, horn_hip=-15, yoke=-27, knee=-27, horn_knee=-27)
    t = (8, 4, -24)
    c = shot("lc_hip3.png", files, [(n, (0, 0, up[n])) for n in up], cam=at(t, (0.60, -0.68, 0.36), 470), target=t, fov=22, spp=spp, floor=FLOOR - 30)
    sheet("leg_concept_hip.png", "Concept 1: the hip servo is held by the chassis, not by the board",
          ["Today the hip servo hangs from its horn, and the horn is screwed to the PCB. Here the servo drops into the chassis from above, shaft down,",
           "and is held by its two ears (2 x M2 + nuts). A new part, the yoke, clamps the horn underneath and carries the knee servo."],
          [(a, "One leg on its corner of the chassis\nHip axis to knee axis 20 mm, knee to ankle 35 mm: both as today."),
           (b, "From below, link and foot left out\nThe yoke's top face runs on a half ring under the rail, so the robot's weight\ngoes through the ring and the shaft only has to turn the leg."),
           (c, "Pulled apart\nServo in from above; cover and yoke clamp the stock horn, as the knee link does today.")],
          [("chassis rail", REVIEW["rail"]), ("hip yoke", REVIEW["yoke"]), ("yoke cover", REVIEW["yoke_cover"]), ("servos", REVIEW["hip"]),
           ("knee-to-foot link", REVIEW["link"]), ("shin + foot", REVIEW["shin"]), ("board", REVIEW["pcb"])], cols=3)
    # --- sheet 2: the link
    LEG = ["knee", "foot", "horn_knee", "horn_foot", "yoke", "yoke_cover", "link", "link_cover", "shin", "boot", "screws"]
    t = (34, 0, -30)
    a = shot("lc_link1.png", files, [(n, None) for n in LEG], cam=at(t, (0.30, 0.90, 0.25), 360), target=t, fov=22, spp=spp)
    b = shot("lc_link2.png", files, [(n, None) for n in LEG], cam=at(t, (0.35, -0.90, 0.25), 360), target=t, fov=22, spp=spp)
    lift = link_pt(0, 0, 30) - link_pt(0, 0, 0)
    t = (34, 0, -18)
    c = shot("lc_link3.png", files, [(n, None) for n in ("knee", "foot", "horn_knee", "horn_foot", "yoke", "yoke_cover", "shin", "boot")] +
             [("link", lift), ("link_cover", lift + [0, -9, 0])], cam=at(t, (0.55, -0.72, 0.42), 430), target=t, fov=22, spp=spp)
    t = (24, -2, -22)
    e = shot("lc_link4.png", files, [(n, None) for n in ALL], cam=at(t, (0.30, -0.78, 0.55), 400), target=t, fov=22, spp=spp, ghost=("link", "rail"))
    sheet("leg_concept_link.png", "Concept 2: knee-to-foot link that holds each joint on both sides, with the lead inside",
          ["Today the link is a flat plate on the two horns, so each joint hangs on one small shaft. Here a second plate runs on a pin on the back of each servo,",
           "and a hood over the top joins the two plates into one stiff piece. The foot servo's lead runs under the hood."],
          [(a, "Horn side\nThis plate clamps the two horns exactly as today's link does."),
           (b, "Back side\nThe new plate, on a pin (M3 screw) behind the knee servo and one behind the foot servo."),
           (c, "Link lifted off\nThe pins are on the yoke and on the shin, which wrap the backs of the two servos."),
           (e, "Leads (link and rail shown see-through)\nFoot lead under the hood, then up the back of the yoke with the knee lead, and into the body.")],
          [("knee-to-foot link", REVIEW["link"]), ("its horn cover", REVIEW["link_cover"]), ("hip yoke", REVIEW["yoke"]), ("shin + foot", REVIEW["shin"]),
           ("servos", REVIEW["hip"]), ("leads", REVIEW["leads"])], cols=2)
    # --- sheet 3: the whole robot
    BODY = [("body", None), ("beams", None), ("board", None)]
    t = (-45, 0, 42)
    a = shot("lc_robot1.png", files, BODY + leg_items(), cam=at(t, (0.72, -0.56, 0.42), 680), target=t, fov=24, spp=spp, floor=0.0)
    shell, sinfo = shuttle_shell()
    b = shot("lc_robot2.png", files, [(n, None) for n in ("body", "beams")] + leg_items(), cam=at(t, (0.72, -0.56, 0.42), 680), target=t, fov=24, spp=spp,
             floor=0.0, colours=LOOK, extra=shell)
    c = shot("lc_robot3.png", files, [(n, None) for n in ("body", "beams")] + leg_items(), cam=at(t, (1.0, 0.0, 0.16), 620), target=t, fov=24, spp=spp,
             floor=0.0, colours=LOOK, extra=shell)
    d = shot("lc_robot4.png", files, [(n, None) for n in ("body", "beams")] + leg_items(), cam=at(t, (0.05, -1.0, 0.12), 620), target=t, fov=24, spp=spp,
             floor=0.0, colours=LOOK, extra=shell)
    roof = sc.ZB + sc.RIM + sinfo["H"]
    print(f"shell {sinfo['L']:.0f} x {sinfo['W']:.0f} mm, roof {roof:.0f} mm above the floor, {sinfo['g_pla']:.0f} g PLA at 1 mm")
    sheet("leg_concept_robot.png", "Both concepts on the whole robot",
          [f"Four hip servos sit in two side rails of the chassis, beside the board, not under it. The shell becomes {sinfo['L']:.0f} x {sinfo['W']:.0f} mm (the Shuttle was 160 x 86) and the roof",
           f"is {roof:.0f} mm above the floor (109 today). Legs are drawn turned out 45 degrees. The board, Pi and cameras inside the body are not drawn; leads are left out here."],
          [(a, "Chassis and legs, review colours\nThe shell is off. Tray, side rails, board."),
           (b, "With the Shuttle shell, in one colour\nThe shell sits on the rails; servos in black, printed leg parts in the body colour."),
           (c, "From the front"), (d, "From the side")], [], cols=2)
    print("sheets written")
