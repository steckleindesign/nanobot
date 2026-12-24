"""Leg gripper VARIANT: two soft fin-ray fingers on the shin's tool rail (2026-12-22). FOR REVIEW ONLY, nothing is ordered.

Idea: "two soft fingers that wrap around odd shapes". One micro servo (MG90S / MG92B size) on the baseline shin's
tool rail drives TWO fingers that open and close together. The round rubber foot tip stays: the foot is not a jaw.

Why gears and not a crank with two links: two 14-tooth gears at the finger roots (one on the servo's own horn, one
on an M3 pin) are two moving parts and no small pin joints; a crank and two links would add two links and four pins
for the same symmetric motion. The price: the servo must sit with its shaft pointing OUT of the shin, so the whole
thing is deep, and the servo's torque is shared by both fingers at 1:1.

Printed parts (5 pieces):
  base         nylon. Slides up the shin rail (standard M3 lock from the front), stands a tower in front of the foot
               servo's sleeve, holds the micro servo by its two ears (2 x M2 + captive nuts) and the idler pin (M3 + nut).
  root_drive   nylon. Gear + cranked arm + shoe; sits on the servo's stock horn.
  root_idle    nylon. The mirror image, half a tooth out of step, turning on the M3 pin.
  finger x 2   TPU (left and right hand). A fin-ray: a triangular frame with thin cross ribs. Pushed onto the
               shoe's tongue, one M2 cross screw with its nut in the nylon tongue.
The finger tips are cut on a slope so that both lie flat on the floor in the pick-up pose (shin tilted PICK deg).

Pick-up pose: the fingers hang clear of the floor when the leg stands. Tilting the shin with its lower end tucked
in under the body lowers everything on the outer face; the script finds the tilt at which the tips touch the floor
and the pose (knee + shin) for PICK deg with the foot tip FOOT_CLEAR above the floor. The robot then stands on its
other three legs (NOT checked for balance).

ASSUMED / not measured: everything about the leg (see chassis_concept.py); the servo horn fixing inside the drive
gear; gear teeth are drawn as trapezoids (module 1), not involutes; TPU friction and stiffness. The bent finger in
the "closed" picture comes from a hinge-and-spring model of the frame in one section, not from a stress analysis.

Axes: the leg frame of chassis_concept.py (x outward, y along the body, z up). Finger angle: 0 = the two gripping
faces parallel, positive = open.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python gripper_two_finger_soft.py [spp] [check]
  -> gripper_two_finger_soft.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc
from chassis_concept import box, rbox, xc, yc, zc, lc, XA, ZA, FLOOR, COL, RZ0, RZ1, COXA, KZ, FEM, A
TMP = lc.TMP

# ---- micro servo, MG92B as measured (MG90S is the same size class) ----
mL, mW, mH = 22.5, 12.0, 25.0        # length, width, bottom to the flat case top
mEO, mET, mED = 4.25, 2.0, 2.5       # ear overhang past each end, ear thickness, ear below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear hole spacing
SERVO_G, TORQUE = 13.4, 2.0          # g; kg.cm (catalogue class figure, stall)
# ---- layout (dx = distance out from the shin's axis) ----
SB = 18.0                            # servo's bottom face; the shaft points outward (+x)
PV = 7.0                             # finger pivots at y = +-PV: the servo shaft and the idler pin
TEETH, MOD = 14, 1.0                 # root gears: pitch radius TEETH * MOD / 2 = PV
GX0, GX1 = SB + mH + 4.5, SB + mH + 10.5     # gear plane (the horn's place above the case top, as in the baseline)
FX0, FX1 = 39.0, GX1                 # finger width along x
FV, FB, FT = 5.0, 15.0, 3.0          # finger section, from the pivot: gripping face, back of the root, tip width
LEVELS = [-21.0, -26.0, -31.0, -36.0, -41.0, -46.0]   # rib levels below the pivot; first = root, last = tip (inner end)
WALL, RIB, SOLE = 1.2, 1.0, 1.5
PICK, FOOT_CLEAR = 30.0, 5.0         # pick-up pose: shin tilt, and the foot tip's height above the floor in it
OPEN, OVER = 40.0, 8.0               # open angle; servo travel past first touch used for the "closed" picture
BOOT_R = 8.5
TPU, NYLON = 1.21, 1.01              # g/cm3
D_PICK = (ZA - FLOOR - BOOT_R) * math.cos(math.radians(PICK)) + BOOT_R + FOOT_CLEAR   # ankle above the floor in the pick-up pose

def tip_z(dx, off=0.0):              # the sloped tip face (fingers parallel), so that it is level in the pick-up pose
    t = math.radians(PICK)
    return ZA - (D_PICK - dx * math.sin(t)) / math.cos(t) + off

ZP = tip_z(FX0) - LEVELS[-1]         # pivot height
ZT0, ZT1 = ZP - 10.5, ZP + mL - mOFF + mEO + 0.75   # tower
OBJ = dict(brick=(32.0, 16.0, 9.6), capsule=(31.0, 22.0, 24.0), quarter=(24.3, 24.3, 1.75), ball=(45.0, 45.0, 45.0))   # along x, across the jaws, height

def prism_yz(pts, x0, x1):
    return cq.Workplane("YZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(x1 - x0).translate((x0, 0, 0))

def turn(sol, ang, side=1.0):        # about a finger pivot; positive opens
    return sol.rotate((0, side * PV, ZP), (1, side * PV, ZP), side * ang)

# ---------------------------------------------------------------- parts
def servo():
    x1 = XA + SB + mH
    s = box(XA + SB, x1, PV - mW / 2, PV + mW / 2, ZP - mOFF, ZP + mL - mOFF)
    s = s.union(box(x1 - mED - mET, x1 - mED, PV - mW / 2, PV + mW / 2, ZP - mOFF - mEO, ZP + mL - mOFF + mEO))
    return s.union(xc(PV, ZP, 5.9, x1, x1 + 4.0)).union(xc(PV, ZP, 2.4, x1, x1 + 9.0))

def base():
    zl, x0 = (RZ0 + RZ1) / 2, XA + COL
    b = rbox(x0 + 0.2, x0 + 9.2, -10, 10, RZ0, RZ1, 1.5).cut(cc.slot_x(x0, 0, RZ0 - 1, RZ1 + 1))
    b = b.union(box(XA + 12, XA + 22, -10, 10, RZ1 - 6, RZ1)).union(box(XA + 16, XA + 22, -10, 10, RZ1, ZT0))         # neck, clear of the shin's taper
    xe = XA + SB + mH - mED - mET - 0.3                                                                              # just behind the ears
    b = b.union(box(XA + 16, XA + SB - 0.3, -13, 13.3, ZT0, ZT1))                                                     # back plate
    b = b.union(box(XA + 16, xe, -13, 13.3, ZT0, ZP - mOFF - 0.3))                                                    # floor = lower ear tab
    b = b.union(box(XA + 16, xe, PV - 6, PV + 6.3, ZP + mL - mOFF + 0.3, ZT1))                                        # upper ear tab
    b = b.union(xc(-PV, ZP, 5.5, XA + 16, XA + GX0 - 0.5))                                                            # pillar for the idler pin
    b = b.cut(xc(0, zl, 1.7, x0 + 3, x0 + 10))                                                                        # rail lock: the standard M3 from the front
    b = b.cut(box(XA + 15, XA + SB, -2.3, 2.3, ZA - 32.3, ZT1 + 1))                                                   # slot over the sleeve's two screw heads
    for zh in (ZP - mOFF + mL / 2 - mHOLE / 2, ZP - mOFF + mL / 2 + mHOLE / 2):                                       # ear screws: M2 + captive nut
        b = b.cut(xc(PV, zh, 1.15, XA + 15, xe + 1)).cut(box(XA + 32, XA + 33.8, PV - 2.1, 14, zh - 2.1, zh + 2.1))
    b = b.cut(xc(-PV, ZP, 1.7, XA + 30, XA + GX0)).cut(box(XA + 38, XA + 40.7, -14, -PV + 2.9, ZP - 2.9, ZP + 2.9))    # idler pin: M3 + captive nut
    return b

def gear(phase):
    r0, r1, p = PV - 1.0 * MOD, PV + 0.8 * MOD, 2 * math.pi / TEETH
    g = xc(PV, ZP, r0 + 0.05, XA + GX0, XA + GX1)
    for k in range(TEETH):
        f = phase + k * p
        pts = [(PV + r * math.cos(f + a * p), ZP + r * math.sin(f + a * p)) for r, a in ((r0 - 0.3, -0.30), (r1, -0.11), (r1, 0.11), (r0 - 0.3, 0.30))]
        g = g.union(prism_yz(pts, XA + GX0, XA + GX1))
    return g

def root_plus(phase, bore):
    r = gear(phase).union(box(XA + GX0, XA + GX1, PV - 2, PV + FB, ZP - 12, ZP - 3))                                  # gear and cranked arm
    r = r.union(box(XA + FX0, XA + FX1, PV + FV, PV + FB, ZP - 15, ZP - 12))                                          # shoe
    r = r.union(box(XA + FX0, XA + FX1, PV + 8, PV + 12, ZP - 18, ZP - 15))                                           # tongue for the finger
    r = r.cut(xc(PV, ZP, bore, XA + GX0 - 1, XA + GX1 + 1))
    return r.cut(yc(XA + 46, ZP - 16.5, 1.15, PV + 4, PV + 16)).cut(box(XA + 44, XA + 48.1, PV + 9.2, PV + 10.8, ZP - 18.6, ZP - 14.4))   # M2 cross screw, nut in the tongue

def root(side, ang):
    if side > 0:
        return turn(root_plus(math.pi, 2.6), ang)                         # on the servo's horn
    return turn(root_plus(math.pi + math.pi / TEETH, 1.7), ang).mirror("XZ")   # on the M3 pin, half a tooth out of step

def wedge(off):                      # everything below the sloped tip face
    x0, x1 = XA + FX0 - 2, XA + FX1 + 2
    pts = [(x0, tip_z(FX0 - 2, off)), (x1, tip_z(FX1 + 2, off)), (x1, ZP - 90), (x0, ZP - 90)]
    return cq.Workplane("XZ").polyline(pts).close().extrude(-80).translate((0, -40, 0))

def fin_rest():
    F = np.array([[FV, w] for w in LEVELS])
    B = np.array([[FB - (FB - FV - FT) * (LEVELS[0] - w) / (LEVELS[0] - LEVELS[-1]), w] for w in LEVELS])
    return F, B

def inset(quad, offs):
    """Move each edge of a clockwise quad inwards by its offset; None if nothing is left."""
    q, lines = np.asarray(quad, float), []
    for i in range(4):
        p, d = q[i], q[(i + 1) % 4] - q[i]
        d = d / np.linalg.norm(d)
        lines.append((p + offs[i] * np.array([d[1], -d[0]]), d))
    out = []
    for i in range(4):
        (p0, d0), (p1, d1) = lines[i - 1], lines[i]
        den = d0[0] * d1[1] - d0[1] * d1[0]
        if abs(den) < 1e-9:
            return None
        t = ((p1[0] - p0[0]) * d1[1] - (p1[1] - p0[1]) * d1[0]) / den
        out.append(p0 + t * d0)
    out = np.array(out)
    area = 0.5 * sum(out[i][0] * out[(i + 1) % 4][1] - out[(i + 1) % 4][0] * out[i][1] for i in range(4))
    return out if area < -0.8 else None                                   # clockwise = negative

def finger_plus(nodes=None, cells=True):
    """The +y finger with parallel faces. nodes = (F, B) section nodes, default the unbent shape."""
    F, B = nodes if nodes is not None else fin_rest()
    g = lambda p: (PV + p[0], ZP + p[1])
    outline = [(FV, -15.0), (FB, -15.0)] + [tuple(b) for b in B] + [tuple(f) for f in F[::-1]]
    f = prism_yz([g(p) for p in outline], XA + FX0, XA + FX1).cut(wedge(0.0))
    f = f.cut(box(XA + FX0 - 1, XA + FX1 + 1, PV + 7.8, PV + 12.2, ZP - 18.2, ZP - 14)).cut(yc(XA + 46, ZP - 16.5, 1.15, PV + 4, PV + 16))
    if cells:
        cut_ = wedge(SOLE)
        for i in range(len(F) - 1):
            q = inset([F[i], B[i], B[i + 1], F[i + 1]], [0.0 if i == 0 else RIB / 2, WALL, RIB / 2, WALL])
            if q is not None:
                f = f.cut(prism_yz([g(p) for p in q], XA + FX0 - 1, XA + FX1 + 1).cut(cut_))
    return f

def finger(side, ang, nodes=None, cells=True):
    f = turn(finger_plus(nodes, cells), ang)
    return f if side > 0 else f.mirror("XZ")

# ---------------------------------------------------------------- the bent finger: hinge-and-spring model in one section
def fin_bent(phi):
    """Section nodes when the front wall's segments turn by phi (rad, positive curls the tip inwards). Walls and ribs keep their lengths."""
    F0, B0 = fin_rest()
    F, B = [F0[0]], [B0[0]]
    for i in range(len(phi)):
        d = np.array([-math.sin(phi[i]), -math.cos(phi[i])])
        f = F[-1] + np.linalg.norm(F0[i + 1] - F0[i]) * d
        lb, lr = np.linalg.norm(B0[i + 1] - B0[i]), np.linalg.norm(B0[i + 1] - F0[i + 1])
        v = f - B[-1]
        dd = np.linalg.norm(v)
        if dd > lb + lr or dd < abs(lb - lr):
            return None
        a = (lb ** 2 - lr ** 2 + dd ** 2) / (2 * dd)
        h = math.sqrt(max(lb ** 2 - a ** 2, 0.0))
        m, perp = B[-1] + a * v / dd, np.array([-v[1], v[0]]) / dd
        b = min((m + h * perp, m - h * perp), key=lambda q: (q - f)[0] * d[1] - (q - f)[1] * d[0])
        F.append(f)
        B.append(b)
    return np.array(F), np.array(B)

def fin_energy(phi):
    r = fin_bent(phi)
    if r is None:
        return 1e3
    (F, B), (F0, B0), n = r, fin_rest(), len(phi)
    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    ang = lambda P, P0, i, j: wrap(math.atan2(*(P[j] - P[i])[::-1]) - math.atan2(*(P0[j] - P0[i])[::-1]))
    af = [ang(F, F0, i, i + 1) for i in range(n)]
    ab = [ang(B, B0, i, i + 1) for i in range(n)]
    e = sum((af[i] - (af[i - 1] if i else 0.0)) ** 2 + (ab[i] - (ab[i - 1] if i else 0.0)) ** 2 for i in range(n))
    for i in range(1, n + 1):                                             # each rib is welded to both walls
        ar = wrap(math.atan2(*(B[i] - F[i])[::-1]) - math.atan2(*(B0[i] - F0[i])[::-1]))
        fw, bw = (af[i - 1] + af[min(i, n - 1)]) / 2, (ab[i - 1] + ab[min(i, n - 1)]) / 2
        e += 0.6 * ((ar - fw) ** 2 + (ar - bw) ** 2)
    return e

def solve_bend(root_ang, hull_eq):
    """Frame shape of least spring energy with the root held at root_ang and the gripping face outside the object's outline."""
    from scipy.optimize import minimize
    ca, sa = math.cos(math.radians(root_ang)), math.sin(math.radians(root_ang))

    def gaps(phi):
        r = fin_bent(phi)
        if r is None:
            return -np.ones(2 * len(phi))
        F = r[0]
        P = np.vstack([F[1:], (F[1:] + F[:-1]) / 2])
        G = np.column_stack([PV + P[:, 0] * ca - P[:, 1] * sa, ZP + P[:, 0] * sa + P[:, 1] * ca])
        return (G @ hull_eq[:, :2].T + hull_eq[:, 2]).max(axis=1) - 0.05
    n = len(LEVELS) - 1
    best = None
    for start in (np.zeros(n), -0.05 * np.ones(n), np.linspace(-0.15, 0.1, n)):
        res = minimize(fin_energy, start, method="SLSQP", constraints=[dict(type="ineq", fun=gaps)], options=dict(maxiter=400, ftol=1e-10))
        if gaps(res.x).min() > -0.06 and (best is None or res.fun < best.fun):
            best = res
    return best

# ---------------------------------------------------------------- geometry helpers
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def verts(sol, tol=0.05):
    vs, _ = sol.val().tessellate(tol, 0.2)
    return np.array([[v.x, v.y, v.z] for v in vs])

def depth(V, tilt):                  # how far below the ankle axis the lowest point is, shin tilted with its lower end inwards
    t = math.radians(tilt)
    return float(((ZA - V[:, 2]) * math.cos(t) + (V[:, 0] - XA) * math.sin(t)).max())

def tilted(sol, tilt, d=(0.0, 0.0)):  # a shin-frame solid in the leg frame, shin tilted about the ankle and the ankle moved by d
    return sol.rotate((XA, 0, ZA), (XA, 1, ZA), tilt).translate((d[0], 0, d[1]))

def tilt_matrix(tilt, d):
    t = math.radians(tilt)
    R = np.array([[math.cos(t), 0, math.sin(t), 0], [0, 1, 0, 0], [-math.sin(t), 0, math.cos(t), 0], [0, 0, 0, 1.0]])
    T0, T1 = np.eye(4), np.eye(4)
    T0[:3, 3], T1[:3, 3] = (-XA, 0, -ZA), (XA + d[0], 0, ZA + d[1])
    return T1 @ R @ T0

def leg_pose(ankle_h):               # knee angle (link above level) that puts the ankle this far above the floor, and the ankle's shift
    a = math.degrees(math.asin((ankle_h - (KZ - FLOOR)) / FEM))
    return a, (COXA + FEM * math.cos(math.radians(a)) - XA, KZ + FEM * math.sin(math.radians(a)) - ZA)

def on_floor(name, tilt=PICK, lift=0.0):
    """A sample object in the shin frame, lying on the floor under the finger tips in the pick-up pose."""
    lx, ly, lz = OBJ[name]
    t = math.radians(tilt)
    dxm = (FX0 + FX1) / 2
    xw = XA + dxm * math.cos(t) - (D_PICK - dxm * math.sin(t)) / math.cos(t) * math.sin(t)   # under the middle of the tips
    z0 = ZA - D_PICK + lift
    if name == "ball":
        o = cq.Workplane("XY").sphere(lx / 2).translate((xw, 0, z0 + lz / 2))
    elif name == "quarter":
        o = zc(xw, 0, lx / 2, z0, z0 + lz)
    elif name == "capsule":
        o = box(xw - lx / 2, xw + lx / 2, -ly / 2, ly / 2, z0, z0 + lz).edges().fillet(9.0)
    else:
        o = box(xw - lx / 2, xw + lx / 2, -ly / 2, ly / 2, z0, z0 + lz)
    return o.rotate((XA, 0, ZA), (XA, 1, ZA), -tilt)

def close_on(target, env, rt, start=OPEN, step=0.5, stop=-25.0):
    """Close the (straight, rigid) +y finger from `start` until it meets `target`; the angle one step before contact."""
    a = start
    while a > stop:
        if vol(turn(env, a - step), target) > 0.02 or vol(turn(rt, a - step), target) > 0.02:
            return a
        a -= step
    return a

def opening(ang, L):                 # between the two gripping faces, L below the pivots
    a = math.radians(ang)
    return 2 * (PV + FV * math.cos(a) + L * math.sin(a))

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    fixed = dict(g_servo=servo(), g_base=base(), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(), foot=cc.servo_side(XA, ZA))
    env, rt0 = finger_plus(cells=False), root_plus(math.pi, 2.6)
    Venv, Vboot = verts(env), verts(fixed["boot"])
    L_in, L_out = -LEVELS[-1], ZP - tip_z(FX1)
    L_mid = (L_in + L_out) / 2
    print(f"pivots {2 * PV:.0f} mm apart, {ZP - FLOOR:.1f} mm above the floor and {GX0 + 3:.1f} mm out from the shin's axis; fingers {FX1 - FX0:.1f} mm wide, "
          f"{L_in:.0f} mm (inner edge) to {L_out:.1f} mm (outer edge) from pivot to tip")
    # --- closing: empty, and on each object
    a_empty = OPEN
    while turn(env, a_empty - 0.25).val().BoundingBox().ymin > 0.0:
        a_empty -= 0.25
    STOW = a_empty
    objs = {n: on_floor(n) for n in ("brick", "capsule", "quarter")}
    ZC = 34.5                                                             # the ball is held up under the palm, not on the floor
    objs["ball"] = cq.Workplane("XY").sphere(22.5).translate((XA + (FX0 + FX1) / 2, 0, ZP - ZC))
    touch = {n: close_on(o, env, rt0) for n, o in objs.items()}
    print(f"finger angle: stowed / closed empty {STOW:.1f} deg (tips touching), open {OPEN:.0f} deg; servo travel used {OPEN - STOW:.0f} deg of about 180")
    print(f"largest opening (at {OPEN:.0f} deg): {opening(OPEN, L_out):.0f} mm at the outer tip edge, {opening(OPEN, L_in):.0f} mm at the inner; faces parallel at {opening(0, 0):.0f} mm")
    # --- pick-up pose
    foot_d = lambda t: depth(Vboot, t)
    tip_d = lambda t, a=0.0: depth(verts(turn(env, a)), t)
    Vst = verts(turn(env, STOW))
    walk = {t: foot_d(t) - depth(Vst, t) for t in (-20, -10, 0, 10, 15, 20)}
    t_touch = next(t / 10 for t in range(0, 600) if depth(Venv, t / 10) >= foot_d(t / 10))
    H = tip_d(PICK)
    knee, dA = leg_pose(H)
    clear = H - foot_d(PICK)
    print("lowest point of the stowed fingers above the floor, foot on the floor, by shin tilt (+ = lower end inwards): "
          + ", ".join(f"{t:+d} deg {h:.1f}" for t, h in walk.items()) + " mm")
    print(f"tips and foot touch the floor together at {t_touch:.1f} deg of shin tilt (fingers parallel)")
    print(f"PICK-UP POSE: shin tilted {PICK:.0f} deg from vertical, lower end inwards; knee link at {knee:+.1f} deg (standing {A:+.0f}); foot joint turned "
          f"{PICK + knee - A:.1f} deg from standing; ankle {H:.1f} mm above the floor (standing {ZA - FLOOR:.0f}); foot tip {clear:.1f} mm above the floor; "
          f"tips land {XA + dA[0] + (FX0 + FX1) / 2 * math.cos(math.radians(PICK)) - (D_PICK - (FX0 + FX1) / 2 * math.sin(math.radians(PICK))) * math.tan(math.radians(PICK)) - XA:+.0f} mm outboard of where the foot stood")
    # --- clashes, standing
    bad = []
    hard = ("g_servo", "g_base", "shin", "rail_shin", "boot", "foot")
    for i, a in enumerate(hard):
        for b in hard[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}, {"shin", "foot"}):
                continue
            if vol(fixed[a], fixed[b]) > 0.3:
                bad.append((a, b, round(vol(fixed[a], fixed[b]), 1)))
    mesh, n_ang = 0.0, 0
    full = finger_plus()
    for ang in np.arange(STOW, OPEN + 0.1, (OPEN - STOW) / 14):
        n_ang += 1
        mv = {"finger+": turn(env, ang), "root+": root(1, ang), "finger-": turn(env, ang).mirror("XZ"), "root-": root(-1, ang)}
        for k, m in mv.items():
            for b in hard:
                if vol(m, fixed[b]) > 0.3:
                    bad.append((f"{k} at {ang:.0f}", b, round(vol(m, fixed[b]), 1)))
        mesh = max(mesh, vol(mv["root+"], mv["root-"]))
        for a, b in (("finger+", "root-"), ("finger-", "root+"), ("finger+", "finger-")):
            if vol(mv[a], mv[b]) > 0.3:
                bad.append((f"{a} at {ang:.0f}", b, round(vol(mv[a], mv[b]), 1)))
    if vol(full, rt0) > 0.3:
        bad.append(("finger", "its own root", round(vol(full, rt0), 1)))
    print(f"clashes standing: {bad if bad else 'none'}; fingers and roots checked at {n_ang} angles from stowed to open; "
          f"overlap of the two (placeholder) gear tooth forms at worst {mesh:.2f} mm3")
    # --- clashes in the pick-up pose, and how far the shin can tilt
    grip0 = dict(fixed, **{"finger+": turn(env, 0), "finger-": turn(env, 0).mirror("XZ"), "root+": root(1, 0), "root-": root(-1, 0)})
    rest = dict(coxa=cc.coxa(), knee=cc.servo_side(COXA, KZ), hip=cc.servo_hip())
    link0 = cc.link()

    def pose_clash(t):
        k, d = leg_pose(tip_d(t))
        out, link_t = [], link0.rotate((COXA, 0, KZ), (COXA, 1, KZ), A - k)
        for n, sol in grip0.items():
            m = tilted(sol, t, d)
            for b, o in list(rest.items()) + [("link", link_t)]:
                v = vol(m, o)
                if v > 0.5:
                    out.append((n, b, round(v, 1)))
        return out
    pc = pose_clash(PICK)
    print(f"clashes in the pick-up pose (shin, foot, gripper against hip bracket, knee servo, hip servo, link): {pc if pc else 'none'}")
    sweep = []
    for t in (32.5, 35.0, 37.5, 40.0, 45.0):
        c = pose_clash(t)
        sweep.append(f"{t:g} deg " + (f"hits {sorted(set(a + '/' + b for a, b, _ in c))}" if c else f"clear (foot {tip_d(t) - foot_d(t):.1f} up)"))
    print("more tilt, tips kept on the floor: " + "; ".join(sweep))
    body = [n for n, sol in grip0.items() for b in (cc.tub(), cc.deck()) if vol(cc.front_left(tilted(sol, PICK, dA), cc.SPLAY), b) > 0.5]
    print(f"pick-up pose against the chassis tub and deck (front left leg at {cc.SPLAY:.0f} deg): {body if body else 'clear'}")
    # --- the four objects
    mu = 0.5                                                              # ASSUMED friction, TPU on hard plastic or metal
    f_tip, f_mid = TORQUE / (2 * L_mid / 10), TORQUE / (2 * (L_mid + 21) / 2 / 10)
    print(f"pinch force: one servo, two fingers, 1:1 gears, so torque = 2 x force x arm. At the tips (arm {L_mid / 10:.1f} cm): {TORQUE} / (2 x {L_mid / 10:.1f}) = "
          f"{f_tip:.2f} kg ({f_tip * 9.81:.1f} N); at mid finger (arm {(L_mid + 21) / 20:.1f} cm): {f_mid:.2f} kg. Stall figure, before gear friction and the effort of bending the TPU. "
          f"Friction hold at the tips with mu {mu}: 2 x {mu} x {f_tip:.2f} = {2 * mu * f_tip * 1000:.0f} g")
    verdict = {}
    for n, o in objs.items():
        a = touch[n]
        w, h = OBJ[n][1], OBJ[n][2]
        hit = [b for b in ("g_base", "g_servo", "shin", "rail_shin", "boot") if vol(o, fixed[b]) > 0.3] + [b for b in ("root+", "root-") if vol(o, root(1 if b[-1] == "+" else -1, a)) > 0.3]
        if n == "ball":
            ar, fl = math.radians(a), on_floor("ball")
            under = [b for b in ("g_base", "g_servo", "shin", "rail_shin", "boot") if vol(fl, fixed[b]) > 0.3] + [b for b in ("root+", "root-") if vol(fl, root(1 if b[-1] == "+" else -1, OPEN)) > 0.3]
            tipv, tipw = FV * math.cos(ar) + L_mid * math.sin(ar) + PV, FV * math.sin(ar) - L_mid * math.cos(ar)   # tip of the gripping face
            below = -ZC - tipw                                            # tip below the ball's middle
            curl = tipv - math.sqrt(max(22.5 ** 2 - below ** 2, 0.0))
            why = (f"NO by rigid geometry. On the floor in the pick-up pose it runs into {under if under else 'nothing'}, so it is checked held up under the palm instead. There the straight fingers touch it at {a:.1f} deg open, "
                   f"{22.5 * math.sin(ar):.1f} mm ABOVE its middle, so squeezing pushes it out. The tips reach {below:.1f} mm below its middle but stand {2 * tipv:.0f} mm apart there; "
                   f"each would have to curl in {curl:.1f} mm, or the ball squash by as much, to get under it. Not shown to work")
        elif opening(OPEN, L_out) < w + 4:
            why = "NO: wider than the opening"
        elif hit:
            why = f"NO: on the floor under the fingers it runs into {hit}"
        elif h < 5.0:
            why = (f"NOT RELIABLY. The tips do reach it: faces {a:+.1f} deg, on the floor either side. But the grip is on a {h} mm edge with the bottom {h} mm of two soft tips "
                   f"whose sole is {SOLE} mm thick; nothing wraps. Counted as a miss")
        else:
            why = (f"YES. Faces at {a:+.1f} deg ({'tips first, toed in' if a < -3 else 'near parallel'}), the soft part of the fingers covers {min(h, L_out + LEVELS[0]):.0f} mm of its height (not a computed contact patch), clear of the foot and the base; "
                   f"weight is carried by friction ({2 * mu * f_tip * 1000:.0f} g available at the tips)")
        verdict[n] = why
        print(f"  {n:8s} {OBJ[n][0]:g} x {w:g} x {h:g} mm: {why}")
    # --- the bent finger for the picture
    from scipy.spatial import ConvexHull
    slab = objs["capsule"].intersect(box(XA + FX0, XA + FX1, -40, 40, ZP - 90, ZP + 10))
    hull = ConvexHull(verts(slab, 0.02)[:, 1:])
    def face_gap(ang):                                                    # the rigid part of the gripping face (TPU block and nylon shoe) against the outline
        c_, s_ = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        P = np.array([[FV, w] for w in np.arange(-12.0, LEVELS[0] - 0.01, -0.5)])
        G = np.column_stack([PV + P[:, 0] * c_ - P[:, 1] * s_, ZP + P[:, 0] * s_ + P[:, 1] * c_])
        return float((G @ hull.equations[:, :2].T + hull.equations[:, 2]).max(axis=1).min())
    a_block = touch["capsule"]
    while a_block > touch["capsule"] - 20 and face_gap(a_block - 0.1) > 0.3:
        a_block -= 0.1
    a_hold = max(touch["capsule"] - OVER, a_block + 1.0)                    # stop 1 deg short of that
    res = solve_bend(a_hold, hull.equations)
    if res is not None:
        nodes = fin_bent(res.x)
        F0 = fin_rest()[0]
        curl = nodes[0][-1][0] - F0[-1][0]
        print(f"closed on the capsule: first touch at {touch['capsule']:+.1f} deg; the stiff root of the finger meets the capsule at {a_block:+.1f} deg, so the picture is drawn at "
              f"{a_hold:+.1f} deg ({touch['capsule'] - a_hold:.1f} deg of squeeze). Hinge-and-spring model: front wall segments turn "
              + " ".join(f"{math.degrees(p_):+.1f}" for p_ in res.x) + f" deg from root to tip (- = pushed back, + = curled in); the tip ends {abs(curl):.1f} mm "
              f"{'further out' if curl > 0 else 'further in'} than a straight finger at the same servo angle. Force needed for this is NOT computed")
        v_hold = vol(turn(finger_plus(nodes, cells=False), a_hold), objs["capsule"])
        print(f"  bent finger against the capsule: {v_hold:.2f} mm3 overlap")
    else:
        nodes, a_hold = None, touch["capsule"]
        print("closed on the capsule: the bend model did not converge; fingers are drawn STRAIGHT at first touch")
    # --- weights and sizes
    parts = dict(base=fixed["g_base"], root_drive=root(1, 0), root_idle=root(-1, 0), finger_left=finger(1, 0), finger_right=finger(-1, 0))
    grams = {n: p.val().Volume() / 1000 * (TPU if n.startswith("finger") else NYLON) for n, p in parts.items()}
    total = sum(grams.values()) + SERVO_G + 4.0
    print("printed parts: " + ", ".join(f"{n} {g:.1f} g" for n, g in grams.items()) + f" (nylon {NYLON}, TPU {TPU} g/cm3, solid); {sum(grams.values()):.1f} g printed; "
          f"servo {SERVO_G} g; about {total:.0f} g with screws and nuts (4 g allowed)")
    fold = fixed["g_base"].union(fixed["g_servo"]).union(root(1, STOW)).union(root(-1, STOW)).union(finger(1, STOW, cells=False)).union(finger(-1, STOW, cells=False))
    bb = fold.val().BoundingBox()
    print(f"gripper folded: {bb.xlen:.0f} deep x {bb.ylen:.0f} wide x {bb.zlen:.0f} tall mm; it reaches {bb.xmax - (XA + COL):.1f} mm out from the shin's face "
          f"({bb.xmax - XA:.1f} from its axis); bottom {bb.zmin - FLOOR:.1f} and top {bb.zmax - FLOOR:.1f} mm above the floor when standing")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- files
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, sol in parts.items():
        cq.exporters.export(sol, os.path.join(HERE, "step", f"two_finger_soft_{n}.step"))
    s = dict(fixed)
    for k, a in (("stow", STOW), ("open", OPEN), ("flat", 0.0)):
        for sd, tag in ((1, "p"), (-1, "m")):
            s[f"g_root{tag}_{k}"], s[f"g_fin{tag}_{k}"] = root(sd, a), finger(sd, a)
    for sd, tag in ((1, "p"), (-1, "m")):
        s[f"g_root{tag}_hold"], s[f"g_fin{tag}_hold"] = root(sd, a_hold), finger(sd, a_hold, nodes)
    s["capsule"] = objs["capsule"]
    leg = dict(hip=cc.servo_hip(), knee=cc.servo_side(COXA, KZ), coxa=cc.coxa(), link=link0, link_pick=link0.rotate((COXA, 0, KZ), (COXA, 1, KZ), A - knee))
    leg["horn_hip"], leg["horn_knee"], leg["horn_foot"] = cc.horns()
    s.update(leg)
    xo = XA + dA[0] + 58
    s["brick"] = box(xo - 16, xo + 16, 34, 50, FLOOR, FLOOR + 9.6)
    s["quarter"] = zc(xo + 6, 8, 12.15, FLOOR, FLOOR + 1.75)
    s["ball"] = cq.Workplane("XY").sphere(22.5).translate((xo + 14, -63, FLOOR + 22.5))
    files = {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        files[name] = os.path.join(TMP, f"g2s_{name}.ply")
        lc.write_flat(files[name], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    C_ROOT, C_FIN, C_OBJ = "#6c7a89", "#e9e4d8", "#c8372d"
    COL_ = dict(cc.COLOURS, g_servo="#2f5fc0", g_base="#f2c230", capsule=C_OBJ, brick=C_OBJ, quarter=C_OBJ, ball=C_OBJ, link_pick=cc.COLOURS["link"])
    for k in ("stow", "open", "flat", "hold"):
        for tag in "pm":
            COL_[f"g_root{tag}_{k}"], COL_[f"g_fin{tag}_{k}"] = C_ROOT, C_FIN
            lc.ROUGH[f"g_fin{tag}_{k}"] = 0.45
    lc.ROUGH.update(capsule=0.18, brick=0.18, quarter=0.15, ball=0.6)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    SHIN = ["foot", "horn_foot", "shin", "rail_shin", "boot", "g_base", "g_servo"]
    grip = lambda k, M=None: [(n, M) for n in SHIN + [f"g_root{t}_{k}" for t in "pm"] + [f"g_fin{t}_{k}" for t in "pm"]]
    MP = tilt_matrix(PICK, dA)
    t = (58, 0, -2)
    p1 = lc.shot("g2s_1.png", files, [(n, None) for n in ("hip", "horn_hip", "coxa", "knee", "horn_knee", "link")] + grip("stow"),
                 cam=at(t, (0.62, 0.70, 0.26), 600), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    t = (XA + 12, -4, FLOOR + 44)
    p2 = lc.shot("g2s_2.png", files, [(n, None) for n in ("hip", "horn_hip", "coxa", "knee", "horn_knee", "link_pick", "brick", "quarter", "ball")] + grip("open", MP) + [("capsule", MP)],
                 cam=at(t, (0.84, 0.46, 0.28), 540), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    tp = MP @ np.array([XA + 44, 0, ZP - 20, 1.0])
    t = (tp[0] - 8, 0, tp[2] + 2)
    p3 = lc.shot("g2s_3.png", files, [("link_pick", None)] + grip("hold", MP) + [("capsule", MP)],
                 cam=at(t, (0.80, 0.54, 0.24), 370), target=t, fov=24, colours=COL_, floor=FLOOR, spp=spp)
    t = (XA + 52, 0, FLOOR + 40)
    apart = [(n, None) for n in ("foot", "horn_foot", "shin", "rail_shin", "boot")] + [("g_base", (28, 0, -14)), ("g_servo", (62, 0, -14)),
             ("g_rootp_flat", (98, 8, -10)), ("g_rootm_flat", (98, -8, -10)), ("g_finp_flat", (98, 8, -32)), ("g_finm_flat", (98, -8, -32))]
    p4 = lc.shot("g2s_4.png", files, apart, cam=at(t, (0.50, 0.80, 0.30), 680), target=t, fov=24, colours=COL_, floor=FLOOR - 36, spp=spp)
    bent = f"drawn bent (only {abs(curl):.1f} mm at the tip) by a hinge-and-spring model, not a stress analysis" if nodes is not None else "drawn straight"
    lc.sheet(os.path.join(HERE, "gripper_two_finger_soft.png"), "Variant: two soft fingers on the shin rail, geared together, one micro servo",
             [f"Fin-ray fingers in TPU on two 14-tooth root gears; the round foot tip stays. About {total:.0f} g. Folded it is {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm and reaches {bb.xmax - (XA + COL):.0f} mm out from the shin.",
              f"Opens to {opening(OPEN, L_out):.0f} mm. Pinch about {f_tip:.2f} kg at the tips from 2 kg.cm. Holds the brick and the capsule; not the coin (too thin) and not the 45 mm ball (fingers straddle it). Leg sizes are assumed."],
             [(p1, f"On the leg, stowed for walking\nFingers closed like a beak, {walk[0]:.0f} mm above the floor with the shin upright ({walk[10]:.0f} mm at 10 deg of tilt)."),
              (p2, f"Pick-up pose, open over the capsule\nShin tilted {PICK:.0f} deg, knee lowered {A - knee:.0f} deg: tips on the floor, foot tip {clear:.0f} mm up. Robot stands on three legs."),
              (p3, f"Closed on the capsule\nFingers {bent}."),
              (p4, "Pulled apart\nBase with rail slot, micro servo, two geared roots (one on the servo, one on an M3 pin), two TPU fingers.")],
             [("gripper base", COL_["g_base"]), ("micro servo", COL_["g_servo"]), ("geared finger roots", C_ROOT), ("soft fingers (TPU)", C_FIN),
              ("rubber foot tip", COL_["boot"]), ("foot piece", COL_["shin"]), ("sample objects", C_OBJ)], cols=2)
    print("sheet written")
