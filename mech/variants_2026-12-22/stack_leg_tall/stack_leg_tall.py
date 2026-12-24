"""Round-3 variant "stack_leg_tall" (2026-12-23): THE TALL-STAND LEG for the stacked-knee chassis. CONCEPT FOR REVIEW ONLY,
nothing is fitted or ordered.

The problem. In the stock leg (../sprawl_stacked_knee) the foot servo lies in the thigh ON the line from knee to ankle. When
the thigh drops, the foot servo's inner end lands on the hip bracket under the knee servo: stop at 36 deg below level, belly
51 mm at best.

The idea: a GOOSE-NECK thigh. The thigh's two side plates leave the knee servo's discs, rise 24 mm (VA) and only then carry
the foot servo. Seen with the thigh hanging, the plates pass OUTSIDE the hip bracket (they are 41 mm apart, the bracket is
38.6 wide) and the foot servo hangs just outboard of the knee servo's nose and of the bracket's web, upright, shaft at the
bottom. Chassis, hip servo, hip bracket, knee servo position, foot servo, shin, shin rail and rubber tip are the STOCK ones:
the thigh is the only new printed part, so a stock robot converts by swapping four thighs.

What was tried from the task's list, and why it ended like this:
  cranked thigh, plates outside the bracket   this is it.
  narrower hip bracket web                    gains nothing: the web (22 mm from the hip axis) already hides behind the knee
                                              servo's own nose (23 mm), and the nose cannot move without moving the knee axis.
  knee axis outboard or up                    up changes nothing. Outboard lets the crank shrink mm for mm, but the hump the
                                              thigh makes over the knee-ankle line hardly shrinks (`check` prints the trade),
                                              and every mm goes onto the folded footprint. The knee axis stays where it is.
So the hip bracket is the stock part, on purpose.

What does NOT work as asked: the foot SERVO and the thigh plates do hang straight down (90 deg below level), but the ankle
cannot go under the knee: the hip servo is there. The line from knee to ankle, which is what lifts the belly, reaches about
64 deg below level, not 85. Getting the line itself to 85-90 deg needs the ankle below the bracket's bottom arm: a thigh of
97 mm instead of 56 (the long-leg robot of round 2), which this concept does not draw.

Servo orientations (all Hiwonder LX-16A / HX-20L, sizes and assumptions are chassis_concept.py's):
  hip    stock: flat in the tub pocket, shaft vertical.
  knee   stock: on its side on the hip servo, shaft level and square to the leg, body pointing inward.
  foot   on its side in the thigh as in stock, but its centre line passes 24 mm (VA) from the knee axis instead of
         through it. No servo below the ankle.

Printed parts of one leg (3 pieces as stock):
  coxa   hip bracket, stock part (ssk.coxa).
  link   goose-neck thigh: two side plates on the knee servo's two discs, pads that clamp the foot servo's case, an end
         wall behind the foot servo, a bridge over its free face that closes the box and carries the THIGH TOOL RAIL
         (standard dovetail, 22 mm, same as the shin's, M3 lock screw into a captive nut pushed in from the knee end).
  shin   stock part with the stock 22 mm rail and rubber tip.
Example tools, PLACEHOLDER shapes: the baseline hook on the shin rail, a small lamp / camera pod on the thigh rail.

ASSUMED as in stock: case height HC, shaft offset OFF, disc size and EVERY screw position in a servo case; the foot servo's
case can be clamped through its two large faces and carry the thigh's bending load. Leads are NOT drawn.

Frames. Leg: x outward, y across the leg, z up, hip axis = z axis, z = 0 = underside of the hip servo.
Thigh: knee axis at the origin, u (= x) along the foot servo, v (= z) towards the foot servo's free face (the rail side).
Shin: ankle axis at the origin, stick along -z. Chassis: X forward, Y left. Pictures: Z up from the floor.
Angles. theta: hip, 0 = straight ahead for a front leg, 90 = straight out (drawn 45).
alpha: the line knee axis -> ankle axis above level. This is the stock script's alpha, so the two can be compared. The foot
servo's own axis is PHI = 25.5 deg lower than that line ("servo angle" below).
psi: shin from the foot servo's axis, 0 = straight on, 90 = square to it on the under side (stock's psi).
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python stack_leg_tall.py [spp] [check]
  -> stack_leg_tall.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee"))
import sprawl_stacked_knee as ssk    # the stock design: chassis, hip bracket, shin, helpers; importing builds nothing
from sprawl_stacked_knee import (cc, lc, box, rbox, zc, yc, xc, L, W, HC, OFF, HG, c, T, HY, RAIL_D, RAIL_F, Rz, Ry_up, Tr, mv, tf, hull_plate, disc_holes_y,
                                 vol, bb, boxed, hits, sweep, extent, XK, KZ, PW, TIB, PY0, PY1, XH, YH, XE, XO, NX, YW, ZF0, DZ1, BZ, B2Z, SPLAY, ROBOT_KG, RATED, NYLON,
                                 BODY, LEGS, STEEL)
TMP = lc.TMP
SLUG, PRE = "stack_leg_tall", "slt"

# ---- the goose-neck thigh (everything else of the leg is stock) ----
GAP = 1.0                            # running clearance between the thigh and the knee servo / hip bracket
WALL, BR = 3.2, 3.6                  # end wall behind the foot servo; bridge over its free face
VA = OFF + GAP + W / 2               # foot servo's centre line this far off the knee axis: hanging, it just clears the knee servo's nose
UB0 = W / 2 + GAP                    # the end wall starts here: with the thigh straight up it just clears the knee servo's top
U0S = UB0 + WALL + c                 # inner end of the foot servo
UA = U0S + (L - OFF)                 # ankle axis, along u
FEM = math.hypot(UA, VA)             # knee axis -> ankle axis (stock 56.0)
PHI = math.degrees(math.atan2(VA, UA))               # the knee-ankle line is this far above the foot servo's axis
UE = UA - 12.0                       # the plates stop here: the shin's rings turn beyond
RAILT = 22.0                         # thigh rail: same length as the stock shin rail, so shin tools fit
UB1 = UB0 + RAILT                    # bridge and rail end here
VTOP = VA + W / 2 + c + BR           # top of the bridge = root of the thigh rail
A0 = -33.0                           # drawn pose: knee-ankle line 33 deg below level (thigh tucked under the knee servo's top), shin vertical
PSI0 = 90.0 + A0 - PHI
ZA0 = KZ + FEM * math.sin(math.radians(A0))
XA0 = XK + FEM * math.cos(math.radians(A0))
FLOOR = ZA0 - TIB                    # drawn pose, leg frame
# ---- the stock numbers this design is compared with (BRIEF_ROUND3.md, from the stock script's own check) ----
STOCK = dict(standing=(279, 229, 102), stance=(229, 179), belly=28.1, leg_top=102.1, crouch=79.1, tall=51.3, fold=(185, 133, 128), grams=309, leg_g=48,
             hip=(-6.0, 160.0), knee=(-36.0, 112.0), ankle=(-119.0, 119.0), torque=3.0, fem=56.0)

# ---------------------------------------------------------------- frames
def M_thigh(alpha):                  # thigh frame -> leg frame; alpha = knee-ankle line above level
    return Tr(XK, 0, KZ) @ Ry_up(alpha - PHI)

def M_shin(alpha, psi):              # shin frame -> leg frame
    return M_thigh(alpha) @ Tr(UA, 0, VA) @ Ry_up(90.0 - psi)

def hump_at(xk):
    """The same goose-neck worked out for a knee axis xk outboard of the hip axis (bracket platform cut back to the web):
    how far its rail would stand above the knee-ankle line."""
    vf = ssk.XW1 + GAP - xk                                                # the foot servo's near face, hanging, clears the web
    ub = max(W / 2 + GAP, math.sqrt(max((math.hypot(OFF, W / 2) + GAP) ** 2 - vf * vf, 0.0)))       # and its inner end clears the knee servo's nose as it turns
    va, ua = vf + W / 2, ub + WALL + c + L - OFF
    return ((va + W / 2 + c + BR + RAIL_D) * ua - ub * va) / math.hypot(ua, va)

def stock_tip_z(alpha, psi):         # the stock leg's foot tip, leg frame
    M = ssk.M_shin(alpha, psi)
    return M[2, 3] - M[2, 2] * ssk.TIB

def psi_vertical(alpha):             # the ankle angle that makes the shin plumb
    return 90.0 + alpha - PHI

# ---------------------------------------------------------------- servo and discs in the thigh
def servo_foot():                    # thigh frame: on its side along u, shaft along y at the outer end
    return (box(U0S, UA + OFF, -HY, HY, VA - W / 2, VA + W / 2)
            .union(yc(UA, VA, 6.0, HY, HY + HG)).union(yc(UA, VA, 6.0, -HY - HG, -HY)))

# ---------------------------------------------------------------- printed parts
def coxa():                          # hip bracket: the stock part, unchanged (see the docstring for why)
    return ssk.coxa()

def poly_plate(pts, y0, y1):         # plate in the x-z plane with the given outline, from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def dovetail_u(u0, u1, v0, g=0.0):   # tool rail section standing on a face at v = v0, running along u (g > 0: the matching slot)
    pts = [(-RAIL_F / 2 + 2.5 - g, v0 - (0.1 if g else 0.0)), (-RAIL_F / 2 - g, v0 + RAIL_D + g), (RAIL_F / 2 + g, v0 + RAIL_D + g), (RAIL_F / 2 - 2.5 + g, v0 - (0.1 if g else 0.0))]
    return cq.Workplane("YZ").polyline(pts).close().extrude(u1 - u0).translate((u0, 0, 0))

def link():                          # goose-neck thigh, thigh frame
    um = (UB0 + UB1) / 2
    k = box(UB0, UB0 + WALL, -PY1, PY1, VA - W / 2, VTOP)                                  # end wall behind the foot servo
    k = k.union(box(UB0, UB1, -PY1, PY1, VTOP - BR, VTOP))                                 # bridge over the foot servo's free face
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(hull_plate([(UB0, VA - 7.0), (UB0 + 10.0, VA - 7.0), (UB0, VTOP)], 0, 0, 11.0, y0, y1))                 # the neck, on the knee disc
        k = k.union(poly_plate([(UB0, VA - 7.0), (UE, VA - 7.0), (UE, VA + 7.0), (UB1, VTOP), (UB0, VTOP)], y0, y1))      # side plate along the foot servo
        p0, p1 = sorted((sy * (HY + c), sy * PY0))
        k = k.union(box(U0S, UE, p0, p1, VA - 7.0, VA + 7.0))                              # pad against the foot servo's case
    k = disc_holes_y(k, 0, 0, -PY1 - 1, PY1 + 1)
    for u in (UA - 17.0, UA - 29.0):                                                       # ASSUMED: screws through plate and pad into the foot servo's case
        k = k.cut(yc(u, VA, 1.15, -PY1 - 1, -HY)).cut(yc(u, VA, 1.15, HY, PY1 + 1))
    k = k.cut(box(UB0 - 1, UB0 + WALL + 1, -6, 6, VA - W / 2 - 1, VA - W / 2 + 5.0))        # PLACEHOLDER: notch for the foot servo's lead
    k = k.cut(zc(um, 0, 1.7, VTOP - BR + 0.8, VTOP + 1))                                   # tool lock: M3 through tool and rail ...
    return k.cut(box(UB0 - 1, um + 2.9, -2.9, 2.9, VTOP - BR + 0.8, VTOP - BR + 3.5))      # ... into a nut pushed in from the knee end

def rail_thigh():                    # thigh frame; printed in one piece with the thigh
    return dovetail_u(UB0, UB1, VTOP).cut(zc((UB0 + UB1) / 2, 0, 1.7, VTOP - 1, VTOP + RAIL_D + 1))

def pod():                           # EXAMPLE of a thigh tool, PLACEHOLDER shape: lamp or camera looking down the leg at the foot
    um = (UB0 + UB1) / 2
    p = rbox(UB0, UB1, -10, 10, VTOP + 0.2, VTOP + 15.0, 1.5, "|X").cut(dovetail_u(UB0 - 1, UB1 + 1, VTOP, g=0.25))
    p = p.union(xc(0, VTOP + 9.5, 4.5, UB1, UB1 + 3.0)).cut(xc(0, VTOP + 9.5, 3.0, UB1 + 1.5, UB1 + 4.0))
    return p.cut(zc(um, 0, 1.7, VTOP, VTOP + 16.0))

# ---------------------------------------------------------------- assembly
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "rail_thigh", "foot", "horn_foot"), shin=("shin", "rail_shin", "boot"))
PRINTED = (("tub", 1), ("deck", 1), ("coxa", 4), ("link", 4), ("shin", 4))
EXTRA = dict(tub="rail_nose", link="rail_thigh", shin="rail_shin")       # rails printed in one piece with their part
COLOURS = dict(ssk.COLOURS, rail_thigh=ssk.COLOURS["rail_shin"], pod=ssk.COLOURS["hook"], bar="#b9925e")
SGROUPS = dict(coxa=("coxa", "knee", "horn_knee"), thigh=("st_link", "st_foot", "st_horn_foot"), shin=("shin", "rail_shin", "boot"))   # the stock leg, for comparison

def leg_mats(theta, alpha, psi):
    """Front left leg, group -> chassis-coordinate matrix."""
    H = Tr(XH, YH, 0)
    Mc = H @ Rz(theta)
    return dict(fixed=H @ Rz(90.0), coxa=Mc, thigh=Mc @ M_thigh(alpha), shin=Mc @ M_shin(alpha, psi))

def robot_items(theta=SPLAY, alpha=A0, psi=PSI0, dx=0.0, dy=0.0, dz=-FLOOR, tools=None, body=BODY):
    P = Tr(dx, dy, dz)
    items = [(n, P) for n in body]
    m = leg_mats(theta, alpha, psi)
    for name, sx, sy in LEGS:
        S = P @ np.diag([sx, sy, 1.0, 1.0])
        for g, names in GROUPS.items():
            items += [(n, S @ m[g]) for n in names]
        if tools == name:
            items += [("hook", S @ m["shin"]), ("pod", S @ m["thigh"])]
    return items

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=coxa(), knee=ssk.servo_knee(), horn_knee=ssk.discs_y(XK, KZ), link=link(), rail_thigh=rail_thigh(),
             foot=servo_foot(), horn_foot=ssk.discs_y(UA, VA), shin=ssk.shin(), rail_shin=ssk.rail_shin(), boot=ssk.from_cc_shin(cc.boot()),
             hook=ssk.from_cc_shin(cc.hook()), pod=pod(), tub=ssk.tub(), rail_nose=ssk.rail_nose(), deck=ssk.deck(), board=ssk.board(BZ), board2=ssk.board(B2Z),
             pillars=ssk.pillars(), st_link=ssk.link(), st_foot=ssk.servo_foot(), st_horn_foot=ssk.discs_y(ssk.FEM, 0))
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        if not name.startswith("st_"):
            files[name] = os.path.join(TMP, f"{PRE}_{name}.ply")
            lc.write_flat(files[name], V, F)
        ctr = sol.val().Center()
        info[name] = (sol.val().Volume(), V.min(0), V.max(0), np.array([ctr.x, ctr.y, ctr.z]))
        pts[name] = V[ConvexHull(V).vertices]
    return s, files, info, pts

# ---------------------------------------------------------------- clash checks (as the stock script's, on this leg's frames)
def leg_placed(s, theta, alpha, psi, groups=("fixed", "coxa", "thigh", "shin")):
    m = leg_mats(theta, alpha, psi)
    return {g: boxed({n: tf(s[n], m[g]) for n in GROUPS[g]}) for g in groups}

def pose_hits(s, body, theta, alpha, psi, others=None, only=None):
    """What the front left leg touches at this pose: its own other groups, the chassis, and `others` (placed solids)."""
    g = leg_placed(s, theta, alpha, psi)
    pairs = only or (("fixed", "coxa"), ("fixed", "thigh"), ("fixed", "shin"), ("coxa", "thigh"), ("coxa", "shin"), ("thigh", "shin"))
    out = []
    for a, b in pairs:
        out += hits(g[a], g[b])
    if only is None:
        for a in ("coxa", "thigh", "shin"):
            out += hits(g[a], body)
            if others:
                out += hits(g[a], others)
    return out

def bracket_hits(s, body, theta):    # hip bracket and knee servo alone against the hip servo and the chassis
    g = leg_placed(s, theta, A0, PSI0, groups=("fixed", "coxa"))
    return hits(g["fixed"], g["coxa"]) + hits(g["coxa"], body)

def neighbours(s, alpha, psi):       # the front right and rear left legs standing at this pose, as placed solids
    g = leg_placed(s, SPLAY, alpha, psi)
    flat = {n: v for gg in g.values() for n, v in gg.items()}
    fr = {f"front right {n}": v[0].mirror("XZ") for n, v in flat.items()}
    rl = {f"rear left {n}": v[0].mirror("YZ") for n, v in flat.items()}
    return boxed(dict(fr, **rl))

def foot_xz(alpha, psi):
    p = M_shin(alpha, psi) @ np.array([0, 0, -TIB, 1.0])
    return p[0], p[2]

def torque(alpha, psi):              # knee, static, trot: two feet share the robot
    return ROBOT_KG / 2 * abs(foot_xz(alpha, psi)[0] - XK) / 10.0

def stance_search(s, body, pts, info, krange, arange, mode):
    """mode 'crouch': smallest overall height standing on the rubber tips with 5 mm under chassis, brackets and thighs.
    mode 'tall': largest belly height with the knee torque at or under half the rating.
    Grid over the clear knee and ankle ranges (1 x 0.5 deg), best candidates verified with the solid clash check."""
    lowfix = min(min(info[n][1][2] for n in BODY), min(info[n][1][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in ("shin", "rail_shin")])
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.01, 1.0):
        zt = mv(M_thigh(al), Pt)[:, 2]
        for ps in np.arange(arange[0], arange[1] + 0.01, 0.5):
            Ms = M_shin(al, ps)
            floor = mv(Ms, pts["boot"])[:, 2].min()
            zs = mv(Ms, Ps)[:, 2]
            if min(lowfix, zt.min()) < floor + 5.0 or zs.min() < floor + 1.5:
                continue
            fx = foot_xz(al, ps)[0]
            tq = torque(al, ps)
            top = max(topfix, zt.max(), zs.max())
            r = dict(alpha=float(al), psi=float(ps), floor=float(floor), h=float(top - floor), belly=float(lowfix - floor), under=float(min(lowfix, zt.min()) - floor),
                     reach=float(fx), tq=float(tq))
            if mode == "crouch" and tq <= RATED and fx > XK:
                cands.append(((round(r["h"] * 2) / 2, round(tq, 1)), len(cands), r))
            if mode == "tall" and tq <= RATED / 2 and fx > XK:
                cands.append(((-round(r["belly"] * 2) / 2, round(tq, 1)), len(cands), r))
    cands.sort()
    for n, (_, _, r) in enumerate(cands[:40]):
        if not pose_hits(s, body, SPLAY, r["alpha"], r["psi"]):
            r["tried"] = n + 1
            return r
    return None

def fold_search(s, body, pts, krange, arange):
    """Smallest rectangle seen from above, robot resting on its belly, all four legs posed alike (mirror images), every leg
    kept inside its own quarter of the plan so legs cannot meet. Grid 5 deg hip x 5 deg knee x 4 deg ankle, then solid check.
    Returns the pose with the smallest rectangle and the LOWEST pose whose rectangle is within 3 % of that."""
    Pc = np.vstack([pts[n] for n in GROUPS["coxa"]])
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in GROUPS["shin"]])
    th = np.radians(np.arange(-30.0, 181.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    als = sorted(set(list(np.arange(math.ceil(krange[0] / 5) * 5, krange[1] + 0.01, 5.0)) + [float(krange[0]), float(krange[1])]))
    pss = sorted(set(list(np.arange(math.ceil(arange[0] / 4) * 4, arange[1] + 0.01, 4.0)) + [float(arange[0]), float(arange[1])]))
    for al in als:
        Qt = mv(M_thigh(al), Pt)
        for ps in pss:
            Q = np.vstack([Pc, Qt, mv(M_shin(al, ps), Ps)])
            if Q[:, 2].min() < ZF0:
                continue
            ztop = max(Q[:, 2].max(), DZ1)
            X = XH + ct * Q[:, 0] - st * Q[:, 1]
            Y = YH + st * Q[:, 0] + ct * Q[:, 1]
            ok = (X.min(1) >= 1.0) & (Y.min(1) >= 1.0)
            for i in np.nonzero(ok)[0]:
                xm, ym = X[i].max(), Y[i].max()
                ln, wd = max(NX + RAIL_D, xm) + max(XE, xm), 2 * max(YH + OFF, ym)
                cands.append((ln * wd, ztop - ZF0, len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(ztop - ZF0))))
    cands.sort()
    out = []
    for n, (_, _, _, r) in enumerate(cands[:80]):                          # smallest rectangle
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    near = sorted([k for k in cands if k[0] <= 1.03 * out[0]["length"] * out[0]["width"]], key=lambda k: (round(k[1]), k[0]))
    for n, (_, _, _, r) in enumerate(near[:80]):                           # lowest among the nearly-smallest
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    return out

def touch_search(s, body, krange, arange):
    """Highest point the foot tip reaches, hip at the drawn angle: grid 2 x 2 deg over the clear ranges, solid check on the winner."""
    cands = sorted(((-foot_xz(al, ps)[1], float(al), float(ps)) for al in np.arange(krange[0], krange[1] + 0.01, 2.0) for ps in np.arange(arange[0], arange[1] + 0.01, 2.0)))
    for n, (mz, al, ps) in enumerate(cands[:60]):
        if not pose_hits(s, body, SPLAY, al, ps):
            return dict(z=-mz, alpha=al, psi=ps, tried=n + 1)
    return None

def lift_search(s, body, pts, krange, arange, floor, check=pose_hits, mt=M_thigh, ms=M_shin, groups=GROUPS):
    """How high a leg can be lifted clear of the floor (lowest point of thigh, shin and tip), body held at `floor`: grid 2 x 2 deg."""
    Pt = np.vstack([pts[n] for n in groups["thigh"]])
    Ps = np.vstack([pts[n] for n in groups["shin"]])
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.01, 2.0):
        zt = mv(mt(al), Pt)[:, 2].min()
        for ps in np.arange(arange[0], arange[1] + 0.01, 2.0):
            cands.append((-(min(zt, mv(ms(al, ps), Ps)[:, 2].min()) - floor), float(al), float(ps)))
    cands.sort()
    for n, (ml, al, ps) in enumerate(cands[:60]):
        if check is None or not check(s, body, SPLAY, al, ps):
            return dict(lift=-ml, alpha=al, psi=ps, tried=n + 1)
    return None

def gripper_check(s):
    """The baseline leg gripper on this shin's rail: its parts are placed by their own script, this leg is moved under them."""
    import leg_gripper_concept as lg
    D = Tr(cc.XA - XA0, 0, cc.FLOOR - FLOOR)
    leg = {}
    for g, M in (("coxa", np.eye(4)), ("thigh", M_thigh(A0)), ("shin", M_shin(A0, PSI0))):
        for n in GROUPS[g]:
            leg[n] = tf(s[n], D @ M)
    palm, base, srv = lg.palm(), lg.base(), lg.servo()
    a_empty = lg.close_on(palm, 30, (base, leg["shin"]))
    bad = []
    mine = boxed({n: leg[n] for n in leg if n != "boot"})                  # the palm replaces the rubber tip
    for name, sol in (("base", base), ("servo", srv), ("palm", palm)):
        bad += hits(boxed({name: sol}), mine, skip=({"palm", "shin"},))
    for ang in range(int(a_empty), int(lg.STOW) + 1, 5):
        bad += [f"{h} at {ang}" for h in hits(boxed({"finger": lg.finger(ang)}), mine)]
    return a_empty, lg.STOW, bad

# ---------------------------------------------------------------- lid space
def outline(P, step=1.0):            # points 1 mm apart round the plan outline of a point cloud
    V = P[ConvexHull(P[:, :2]).vertices, :2]
    out = []
    for i in range(len(V)):
        a, b = V[i], V[(i + 1) % len(V)]
        out.append(a + (b - a) * np.linspace(0, 1, max(1, int(np.linalg.norm(b - a) / step)), endpoint=False)[:, None])
    return np.vstack(out)

def lid_space(pts, groups, mt, alphas, hip):
    """Largest centred rectangle on the lid (the deck over the board bay, 2 XO x 2 YW) that no hip bracket, knee servo or thigh
    passes over. Every part of those two groups that reaches above the lid is swept through the hip range `hip` in 1 deg steps,
    with the thigh at each knee angle in `alphas`; all four legs by symmetry. The shin is not counted: it can be pointed anywhere."""
    Q = [outline(pts[n]) for n in groups["coxa"] if pts[n][:, 2].max() > DZ1 + 0.5]
    for al in alphas:
        for n in groups["thigh"]:
            P = mv(mt(al), pts[n])
            if P[:, 2].max() > DZ1 + 0.5:
                Q.append(outline(P))
    Q = np.vstack(Q)
    th = np.radians(np.arange(hip[0], hip[1] + 0.01, 1.0))
    X = np.abs(XH + np.cos(th)[:, None] * Q[:, 0] - np.sin(th)[:, None] * Q[:, 1]).ravel()
    Y = np.abs(YH + np.sin(th)[:, None] * Q[:, 0] + np.cos(th)[:, None] * Q[:, 1]).ravel()
    best = (0.0, 0.0, 0.0)
    for a in np.arange(5.0, XO + 0.01, 0.5):
        m = X < a
        b = min(YW, float(Y[m].min()) if m.any() else YW)
        if 4 * a * b > best[0]:
            best = (4 * a * b, 2 * a, 2 * b)
    return best[1], best[2]

def own_moment(info, groups, mt, ms, alpha, psi, about_x):
    """kg.cm about a level axis at x = about_x from the leg's own thigh and shin: printed nylon, rubber tip as nylon, servo 54 g."""
    tot = 0.0
    for g, M in (("thigh", mt(alpha)), ("shin", ms(alpha, psi))):
        for n in groups[g]:
            if "horn" in n:
                continue
            kg = cc.SERVO_G / 1000 if n.endswith("foot") else info[n][0] / 1e6 * NYLON
            tot += kg * (mv(M, info[n][3][None, :])[0, 0] - about_x) / 10.0
    return tot

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in ("tub", "deck", "rail_nose", "board", "board2", "pillars")})
    a = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a), YH + XA0 * math.sin(a)
    lo, hi = extent(PTS, robot_items())
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    Mdrawn = dict(coxa=np.eye(4), thigh=M_thigh(A0), shin=M_shin(A0, PSI0))
    llo, lhi = extent(PTS, [(n, Mdrawn[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS[g]])
    legtop = lhi[2] - FLOOR
    kneetop = max(info[n][2][2] for n in GROUPS["coxa"])
    Pth = np.vstack([PTS[n] for n in GROUPS["thigh"]])
    ttop = lambda al: mv(M_thigh(al), Pth)[:, 2].max()
    tuck = max(al for al in np.arange(-60.0, 30.0, 0.5) if ttop(al) <= kneetop)
    print(f"goose-neck thigh: foot servo {VA:.2f} mm off the knee axis, its inner end {U0S:.2f} along; knee axis -> ankle axis {FEM:.1f} mm (stock {STOCK['fem']:.0f}), "
          f"that line {PHI:.1f} deg above the foot servo's axis; ankle to floor {TIB:.0f}. Knee axis {XK:.0f} mm outboard of the hip axis and {KZ:.1f} up, as stock")
    print(f"    why the knee axis did not move: the thigh's rail stands {((VTOP + RAIL_D) * UA - UB0 * VA) / FEM:.1f} mm above the knee-ankle line with the axis at {XK:.0f} mm; "
          f"at {XK + 4:.0f} mm it would be {hump_at(XK + 4):.1f}, at {XK + 8:.0f} mm {hump_at(XK + 8):.1f} (stock's straight thigh: {W / 2:.1f}), and each mm outboard adds to the folded size")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm (length x width x height, no tools; stock {STOCK['standing'][0]} x {STOCK['standing'][1]} x {STOCK['standing'][2]})")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm, the stock chassis, nothing changed")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet apart, length x width, hips at {SPLAY:.0f} deg; stock {STOCK['stance'][0]} x {STOCK['stance'][1]})")
    print(f"belly: {ZF0 - FLOOR:.1f} mm in the drawn stance (stock {STOCK['belly']}): knee-ankle line {A0:.0f} deg, shin plumb. "
          f"This is the flattest thigh that stays under the knee servo's top (limit {tuck:+.1f} deg)")
    print(f"body top: {bhi[2]:.1f} mm (deck; second board top {B2Z + 1.6 - FLOOR:.1f}, main board top {BZ + 1.6 - FLOOR:.1f})")
    print(f"leg top: {legtop:.1f} mm (top face of the knee servos; the thigh rail is {kneetop - ttop(A0):.1f} below it in the drawn stance)")
    print(f"leg height: {lhi[2] - llo[2]:.1f} mm in the drawn pose, floor to the top of the knee servo")
    # --- what standing at the stock belly height costs
    al_s = math.degrees(math.asin((ZF0 - STOCK["belly"] + TIB - KZ) / FEM))
    floor_s = ZF0 - STOCK["belly"]
    ps_b = PSI0 - math.degrees(math.acos((ZA0 - floor_s) / TIB))
    fxb = foot_xz(A0, ps_b)[0]
    print(f"    standing at stock's belly height ({STOCK['belly']} mm) instead: (a) shin plumb, line {al_s:+.1f} deg: {max(kneetop, ttop(al_s)) - floor_s:.1f} mm high, the thigh's rail stands "
          f"{ttop(al_s) - kneetop:.1f} mm above the knee servo (stock {STOCK['standing'][2]}); (b) thigh tucked as drawn, shins leaning out {PSI0 - ps_b:.0f} deg: {kneetop - floor_s:.1f} mm high "
          f"but stance {2 * (XH + fxb * math.cos(a)):.0f} x {2 * (YH + fxb * math.sin(a)):.0f} and knee torque {torque(A0, ps_b):.1f} kg.cm")
    grams, pieces, per_leg = 0.0, 0, 0.0
    for n, k in PRINTED:
        v, plo, phi = info[n][:3]
        v += info[EXTRA[n]][0] if n in EXTRA else 0.0
        grams += k * v / 1000 * NYLON
        pieces += k
        per_leg += v / 1000 * NYLON if k == 4 else 0.0
        print(f"    {n:5s} {v / 1000:6.2f} cm3 = {v / 1000 * NYLON:5.1f} g (x{k})   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm" + ("   NEW, stock thigh " + f"{info['st_link'][0] / 1000 * NYLON:.1f} g" if n == "link" else "   stock part"))
    print(f"printed: {grams:.0f} g solid nylon in {pieces} pieces, whole robot (stock {STOCK['grams']}); per leg {per_leg:.0f} g in 3 pieces (stock {STOCK['leg_g']}). 12 servos {12 * cc.SERVO_G:.0f} g")
    # --- clashes in the drawn pose: every pair in one leg, the chassis, the example tools
    g0 = leg_placed(s, SPLAY, A0, PSI0)
    flat = {n: v for g in g0.values() for n, v in g.items()}
    bad = hits(flat, flat, skip=tuple({n, n} for n in flat) + ({"shin", "rail_shin"}, {"shin", "boot"}, {"link", "rail_thigh"}))
    bad = sorted(set("/".join(sorted(h.split("/"))) for h in bad))
    bad += hits(flat, body) + hits(body, body, skip=tuple({n, n} for n in body) + ({"tub", "rail_nose"},))[::2]
    m0 = leg_mats(SPLAY, A0, PSI0)
    tools = boxed({"hook": tf(s["hook"], m0["shin"]), "pod": tf(s["pod"], m0["thigh"])})
    bad += hits(tools, {n: v for n, v in flat.items() if n not in ("rail_shin", "rail_thigh")}) + hits(tools, body)
    print("clashes in the drawn pose (one leg pair by pair, leg against chassis and boards, chassis parts, both example tools):", bad if bad else "none")
    # --- ranges, stances and the fold: slow, so a render reuses the last check of the same geometry
    key = hashlib.md5((open(os.path.abspath(__file__)).read().split("if __name__")[0] + open(ssk.__file__).read().split("if __name__")[0]).encode()).hexdigest()
    cache = os.path.join(TMP, f"{PRE}_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        R = dict(key=key)
        nb = neighbours(s, A0, PSI0)
        R["hip"] = sweep(lambda t: pose_hits(s, body, t, A0, PSI0, nb), SPLAY)
        R["hip_coxa"] = sweep(lambda t: bracket_hits(s, body, t), SPLAY)                    # the hip bracket and knee servo alone: the hip's own limits
        R["knee"] = sweep(lambda x: pose_hits(s, body, SPLAY, x, 0.0), A0)                 # shin held straight on from the foot servo
        R["knee_plumb"] = sweep(lambda x: pose_hits(s, body, SPLAY, x, psi_vertical(x)), A0)   # shin held plumb
        R["ankle"] = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        R["ankle_drawn"] = sweep(lambda x: pose_hits(s, body, SPLAY, A0, x), PSI0, span=235)
        kr, ar = R["knee"][:2], R["ankle"][:2]
        R["crouch"] = stance_search(s, body, PTS, info, kr, ar, "crouch")
        R["tall"] = stance_search(s, body, PTS, info, kr, ar, "tall")
        tl = R["tall"]
        nbt = neighbours(s, tl["alpha"], tl["psi"])
        R["hip_tall"] = sweep(lambda t: pose_hits(s, body, t, tl["alpha"], tl["psi"], nbt), SPLAY)
        R["fold"] = fold_search(s, body, PTS, kr, ar)
        R["touch"] = touch_search(s, body, kr, ar)
        R["lift"] = lift_search(s, body, PTS, kr, ar, tl["floor"])
        ga, gs, gbad = gripper_check(s)
        R["gripper"] = [float(ga), float(gs), gbad]
        json.dump(R, open(cache, "w"), default=float)
    h0, h1, hs0, hs1 = R["hip"]
    k0, k1, ks0, ks1 = R["knee"]
    p0, p1, ps0, ps1 = R["knee_plumb"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_drawn"]
    t0, t1, ts0, ts1 = R["hip_tall"]
    c0, c1 = R["hip_coxa"][:2]
    cr, tl, (fmin, fo), tc, lf = R["crouch"], R["tall"], R["fold"], R["touch"], R["lift"]
    print(f"hip swing: {SPLAY - h0:.0f} deg forward and {h1 - SPLAY:.0f} deg backward of the drawn pose for a front leg (theta {h0:+.0f} to {h1:+.0f}; the other legs stand in the drawn pose; "
          f"stock {SPLAY - STOCK['hip'][0]:.0f} / {STOCK['hip'][1] - SPLAY:.0f})")
    print(f"    stops forward on {', '.join(hs0) or 'nothing'}; backward on {', '.join(hs1) or 'nothing'}")
    print(f"    at the tallest stand, thighs hanging: {SPLAY - t0:.0f} forward and {t1 - SPLAY:.0f} backward; stops on {', '.join(ts0) or 'nothing'} and {', '.join(ts1) or 'nothing'}")
    print(f"knee range: {k0:+.0f} to {k1:+.0f} deg from level = {k1 - k0:.0f} deg, measured on the knee-ankle line as in stock (stock {STOCK['knee'][0]:+.0f} to {STOCK['knee'][1]:+.0f} = "
          f"{STOCK['knee'][1] - STOCK['knee'][0]:.0f}). The foot servo and the plates themselves swing from {k0 - PHI:+.0f} (hanging plumb) to {k1 - PHI:+.0f} (standing on end over the knee servo)")
    print(f"    stops below on {', '.join(ks0) or 'nothing'}; above on {', '.join(ks1) or 'nothing'} (shin held straight on from the foot servo; with the shin held plumb: {p0:+.0f} to {p1:+.0f}, "
          f"stops on {', '.join(ps0) or 'nothing'} and {', '.join(ps1) or 'nothing'})")
    print(f"    TARGET MISSED: 85 deg below level asked, {-k0:.0f} reached on the line that lifts the belly; the thigh's own body does hang at {-(k0 - PHI):.0f}. The ankle cannot go under the knee, the hip servo is there")
    print(f"ankle range: {j0:+.0f} to {j1:+.0f} deg from straight = {j1 - j0:.0f} deg against its own thigh (servo travel 240; stock {STOCK['ankle'][0]:+.0f} to {STOCK['ankle'][1]:+.0f})")
    print(f"    stops on {', '.join(js0) or 'nothing'} and on {', '.join(js1) or 'nothing'}; with the thigh at the drawn angle: {d0:+.0f} to {d1:+.0f}, stops on {', '.join(ds0) or 'nothing'} and {', '.join(ds1) or 'nothing'}")
    print(f"knee torque: {torque(A0, PSI0):.1f} kg.cm standing in a trot (two feet down, {ROBOT_KG} kg, foot {XA0 - XK:.0f} mm out from the knee axis) against {RATED:.0f} (stock {STOCK['torque']}); "
          f"{tl['tq']:.1f} at the tallest stand, {cr['tq']:.1f} in the lowest crouch")
    print(f"lowest crouch: {cr['h']:.1f} mm overall on its four rubber tips, 5 mm under belly, brackets and thighs (stock {STOCK['crouch']}); line {cr['alpha']:+.0f} deg, shin {cr['psi']:.1f} deg from the foot servo's axis, "
          f"feet {cr['reach']:.0f} mm out from the hip axes. Grid search 1 x 0.5 deg over the clear ranges, solid clash check on the winner (candidate {cr['tried']})")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, {tl['h']:.0f} mm overall (stock belly {STOCK['tall']}); line {tl['alpha']:+.0f} deg, shin {tl['psi']:.1f} deg, feet {tl['reach']:.0f} mm out from the hip axes "
          f"= stance {2 * (XH + tl['reach'] * math.cos(a)):.0f} x {2 * (YH + tl['reach'] * math.sin(a)):.0f}, knee torque {tl['tq']:.1f} kg.cm in a trot (limit {RATED / 2:.1f}): "
          f"the knee's clear range sets this, not the torque (candidate {tl['tried']}). Lowest point of the hanging thighs {tl['under']:.1f} above the floor")
    # --- step-over: the same rule for this leg and for stock
    MARG = 5.0
    step = min(tl["under"], lf["lift"]) - MARG
    sfloor = ssk.M_shin(STOCK["knee"][0], 90.0 + STOCK["knee"][0])[2, 3] - ssk.TIB        # stock's tallest stand: thigh at its lower stop, shin plumb
    sbelly = ZF0 - sfloor
    s_st = dict(s, link=s["st_link"], foot=s["st_foot"], horn_foot=s["st_horn_foot"])
    slf = lift_search(s_st, body, PTS, STOCK["knee"], STOCK["ankle"], sfloor, check=ssk.pose_hits, mt=ssk.M_thigh, ms=ssk.M_shin, groups=SGROUPS)
    sstep = min(sbelly, slf["lift"]) - MARG
    print(f"step over: {step:.0f} mm (stock {sstep:.0f}, worked out here by the same rule from its ranges: belly {sbelly:.1f}, lift {slf['lift']:.0f}). Rule: a bar lying across the path passes under the robot at its tallest "
          f"stand with {MARG:.0f} mm to spare, and each foot in turn is lifted over it with {MARG:.0f} mm to spare. Under-body clearance {tl['under']:.1f} sets it; a leg lifts {lf['lift']:.0f} mm clear "
          f"(line {lf['alpha']:+.0f}, shin {lf['psi']:+.0f}, solid check). Stride at that height and balance on three legs NOT checked")
    # --- reach, payload
    reach = XK + FEM + TIB
    sreach = XK + ssk.FEM + ssk.TIB
    stouch = max(stock_tip_z(al, ps) for al in np.arange(STOCK["knee"][0], STOCK["knee"][1] + 0.1, 2.0) for ps in np.arange(STOCK["ankle"][0], STOCK["ankle"][1] + 0.1, 2.0)) - ssk.FLOOR
    print(f"reach: foot tip {reach:.0f} mm from the hip axis at most (stock {sreach:.0f}); a front foot touches {tc['z'] - FLOOR:.0f} mm above the floor with the other three feet down in the drawn stance "
          f"(line {tc['alpha']:+.0f}, shin {tc['psi']:+.0f}, solid check, candidate {tc['tried']}; stock about {stouch:.0f} in its own stance, geometry only, no solid check)")
    own = own_moment(info, GROUPS, M_thigh, M_shin, 0.0, -PHI, XK)
    pay = (RATED / 2 - own) / ((FEM + TIB) / 10.0)
    sown = own_moment(info, SGROUPS, ssk.M_thigh, ssk.M_shin, 0.0, 0.0, XK)
    spay = (RATED / 2 - sown) / ((ssk.FEM + ssk.TIB) / 10.0)
    print(f"payload: {pay * 1000:.0f} g at the foot tip, leg stretched level ({FEM + TIB:.0f} mm from the knee axis), knee at half its rating ({RATED / 2:.1f} kg.cm) less {own:.2f} kg.cm for the leg's own weight. "
          f"The knee is the weakest joint (ankle arm {TIB:.0f} mm; the hip's axis is vertical). Stock by the same sum: {spay * 1000:.0f} g")
    # --- tool mounts
    print(f"tool mount: (1) shin rail, stock: standard dovetail on the shin's outer face, {ssk.RZ1 - ssk.RZ0:.0f} mm usable, tool slides on from below, one M3 into a captive nut. "
          f"(2) NEW thigh rail on the bridge over the foot servo: same dovetail, {RAILT:.0f} mm usable, tool slides on from the ankle end, one M3 into a captive nut pushed in from the knee end. "
          f"It faces up and out when standing and straight out when the thigh hangs. One leg carries 2 tools at once; a shin tool also fits the thigh rail. "
          f"A thigh tool taller than the rail takes from the shin's backward fold (see ankle range) and stands above the knee servo when the thigh is flatter than drawn")
    print(f"per leg: {per_leg:.0f} g printed in 3 pieces (stock hip bracket, new thigh, stock shin); 0 pin joints (all three joints on both discs of their servo); "
          f"24 disc screws + 8 case screws as stock, 2 M3 + nuts for the tool locks; no extra servo, no bought part beyond stock (rubber tip)")
    ga, gs, gbad = R["gripper"]
    print(f"gripper: {'yes, unchanged' if not gbad else 'no: ' + ', '.join(gbad)} (baseline base, micro servo, palm tip and finger from {ga:.0f} to {gs:.0f} deg checked against this leg in the drawn pose; the shin and its rail are stock)")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm seen from above, {fo['h']:.0f} mm high, resting on the belly; hips {fo['theta']:+.0f}, line {fo['alpha']:+.0f}, shins {fo['psi']:+.0f} deg "
          f"(stock {STOCK['fold'][0]} x {STOCK['fold'][1]}, {STOCK['fold'][2]} high; chassis alone {NX + RAIL_D + XE:.0f} x {2 * (YH + OFF):.0f}). This is the lowest pose within 3 % of the smallest rectangle, "
          f"which is {fmin['length']:.0f} x {fmin['width']:.0f} but {fmin['h']:.0f} high (hips {fmin['theta']:+.0f}, line {fmin['alpha']:+.0f}, shins {fmin['psi']:+.0f}). "
          f"Grid 5 x 5 x 4 deg, legs posed alike, each kept in its own quarter of the plan, solid clash check (candidates {fmin['tried']} and {fo['tried']})")
    # --- lid space: the same sum for this leg and for stock, both swept through the hip bracket's own limits
    sk = [float(v) for v in np.arange(STOCK["knee"][0], STOCK["knee"][1] + 0.01, 3.0)] + [STOCK["knee"][1]]
    walk = [float(v) for v in np.arange(k0, max(cr["alpha"], A0) + 0.01, 3.0)] + [float(max(cr["alpha"], A0))]
    full = [float(v) for v in np.arange(k0, k1 + 0.01, 3.0)] + [float(k1)]
    lw, lfull, sl = lid_space(PTS, GROUPS, M_thigh, walk, (c0, c1)), lid_space(PTS, GROUPS, M_thigh, full, (c0, c1)), lid_space(PTS, SGROUPS, ssk.M_thigh, sk, (c0, c1))
    al_lim = k0
    while al_lim < k1 and lid_space(PTS, GROUPS, M_thigh, [float(al_lim + 1)], (c0, c1)) == lw:
        al_lim += 1
    print(f"lid space: {lw[0]:.0f} x {lw[1]:.0f} mm clear rectangle on the lid in every stance from the tallest stand to the lowest crouch, and {legtop - (DZ1 - FLOOR):.1f} mm of height above the lid before a payload "
          f"passes the leg top in the drawn stance. Stock by the same sum: {sl[0]:.0f} x {sl[1]:.0f} mm and {STOCK['leg_top'] - (DZ1 - ssk.FLOOR):.1f} mm. "
          f"SAME as stock while the knee-ankle line is at or below {al_lim:+.0f} deg (the knee servo's cradle sets it, and that is the stock part). WORSE above that: with the knee anywhere in its range the clear "
          f"rectangle shrinks to {lfull[0]:.0f} x {lfull[1]:.0f} mm, because the goose-neck thigh, raised past upright, comes in over the lid; stock's thigh never does. Only the fold and a high reach raise it that far. "
          f"Lid = the deck over the board bay, {2 * XO:.0f} x {2 * YW:.0f} mm; hip bracket, knee servo and thigh swept through the bracket's own limits, theta {c0:+.0f} to {c1:+.0f} deg, in 1 deg steps; the shin is not counted")
    # --- against stock
    better = [f"knee range {k1 - k0:.0f} deg against {STOCK['knee'][1] - STOCK['knee'][0]:.0f}; the thigh line drops to {k0:+.0f} against {STOCK['knee'][0]:+.0f}",
              f"tallest stand belly {tl['belly']:.1f} against {STOCK['tall']}", f"step over {step:.0f} against {sstep:.0f}",
              f"tool mounts per leg 2 against 1"]
    worse = [f"printed {grams:.0f} g against {STOCK['grams']}; per leg {per_leg:.0f} against {STOCK['leg_g']}",
             f"standing height at stock's belly, shin plumb: {max(kneetop, ttop(al_s)) - floor_s:.0f} against {STOCK['standing'][2]} (or {kneetop - floor_s:.0f} with the shins leaning out and knee torque {torque(A0, ps_b):.1f} against {STOCK['torque']})",
             f"lid space with the knee raised past {al_lim:+.0f} deg: {lfull[0]:.0f} x {lfull[1]:.0f} against {sl[0]:.0f} x {sl[1]:.0f}"]
    for lab, mine, st, up in (("lowest crouch", cr["h"], STOCK["crouch"], False), ("folded plan area cm2", fo["length"] * fo["width"] / 100, STOCK["fold"][0] * STOCK["fold"][1] / 100, False),
                              ("folded height", fo["h"], STOCK["fold"][2], False), ("hip swing total", h1 - h0, STOCK["hip"][1] - STOCK["hip"][0], True),
                              ("ankle range", j1 - j0, STOCK["ankle"][1] - STOCK["ankle"][0], True), ("knee torque standing as drawn", torque(A0, PSI0), STOCK["torque"], False),
                              ("payload g", pay * 1000, spay * 1000, True), ("highest touch", tc["z"] - FLOOR, stouch, True), ("drawn standing height", hi[2], STOCK["standing"][2], False),
                              ("drawn belly", ZF0 - FLOOR, STOCK["belly"], True)):
        if abs(mine - st) < 0.6:
            continue
        ((better if (mine > st) == up else worse)).append(f"{lab} {mine:.1f} against {st:.1f}" if abs(mine) < 30 else f"{lab} {mine:.0f} against {st:.0f}")
    print("against stock:")
    for b in better:
        print("    better: " + b)
    for w in worse:
        print("    worse:  " + w)
    if "check" in sys.argv:
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        cq.exporters.export(s[n].union(s[EXTRA[n]]) if n in EXTRA else s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    cq.exporters.export(s["pod"], os.path.join(HERE, "step", f"{SLUG}_example_pod.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    from PIL import Image
    barsol = rbox(-9.0, 9.0, -170.0, 170.0, 0.0, step, 2.0, "|Y")          # the bar the robot can step over, at its limit height
    vs, ts = barsol.val().tessellate(0.05, 0.2)
    files["bar"] = os.path.join(TMP, f"{PRE}_bar.ply")
    lc.write_flat(files["bar"], np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts))
    # 1: the whole robot
    t = (5, 0, 52)
    r1 = lc.shot(f"{PRE}_r1.png", files, robot_items(tools="front left"), cam=at(t, (0.74, 0.50, 0.46), 1100), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side: standing and tallest stand over the bar; below, lowest crouch and folded
    DS, DC = -165.0, 150.0
    two = robot_items(dx=DS) + robot_items(alpha=tl["alpha"], psi=tl["psi"], dx=DC, dz=-tl["floor"]) + [("bar", Tr(DC, 0, 0))]
    t = (0, 0, 60)
    pa = lc.shot(f"{PRE}_r2a.png", files, two, cam=at(t, (0.0, -1.0, 0.16), 1620), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(1040, 390))
    t = (0, 0, 36)
    pb = lc.shot(f"{PRE}_r2b.png", files, robot_items(alpha=cr["alpha"], psi=cr["psi"], dz=-cr["floor"]), cam=at(t, (0.0, -1.0, 0.30), 900), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    fold = robot_items(theta=fo["theta"], alpha=fo["alpha"], psi=fo["psi"], dz=-ZF0)
    t = (0, 0, 55)
    pc = lc.shot(f"{PRE}_r2c.png", files, fold, cam=at(t, (0.0, -1.0, 0.30), 800), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    im = Image.new("RGB", (1040, 780))
    im.paste(Image.open(pa).convert("RGB").resize((1040, 390)), (0, 0))
    im.paste(Image.open(pb).convert("RGB").resize((520, 390)), (0, 390))
    im.paste(Image.open(pc).convert("RGB").resize((520, 390)), (520, 390))
    r2 = os.path.join(TMP, f"{PRE}_r2.png")
    im.save(r2)
    # 3: one leg, standing as drawn with both example tools (right) and hanging at the tallest stand (left)
    Mtall = dict(coxa=np.eye(4), thigh=M_thigh(tl["alpha"]), shin=M_shin(tl["alpha"], tl["psi"]))
    P1, P2 = Tr(0, 0, -FLOOR), Tr(-128, 0, -tl["floor"])
    leg = [(n, P1 @ Mdrawn.get(g, np.eye(4))) for g in GROUPS for n in GROUPS[g]] + [("hook", P1 @ Mdrawn["shin"]), ("pod", P1 @ Mdrawn["thigh"])]
    leg += [(n, P2 @ Mtall.get(g, np.eye(4))) for g in GROUPS for n in GROUPS[g]]
    t = (-40, 0, 62)
    r3 = lc.shot(f"{PRE}_r3.png", files, leg, cam=at(t, (0.30, -0.88, 0.30), 760), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 4: chassis and the front right leg pulled apart (that leg spreads square to the view)
    m = leg_mats(SPLAY, A0, PSI0)
    P = Tr(0, 0, -FLOOR)
    out = lambda g, dx, dz: P @ np.diag([1.0, -1.0, 1.0, 1.0]) @ m["coxa"] @ Tr(dx, 0, dz) @ Mdrawn[g]
    apart = [("tub", P), ("rail_nose", P), ("board", P @ Tr(0, 0, 42)), ("pillars", P @ Tr(0, 0, 42)), ("board2", P @ Tr(0, 0, 62)), ("deck", P @ Tr(0, 0, 96))]
    for name, sx, sy in LEGS:
        apart += [(n, P @ np.diag([sx, sy, 1.0, 1.0]) @ m["fixed"]) for n in GROUPS["fixed"]]
    apart += [("coxa", out("coxa", 44, 0)), ("knee", out("coxa", 44, 42)), ("horn_knee", out("coxa", 44, 42)), ("link", out("thigh", 92, 46)), ("rail_thigh", out("thigh", 92, 46)),
              ("pod", out("thigh", 104, 64)), ("foot", out("thigh", 128, 22)), ("horn_foot", out("thigh", 128, 22)), ("shin", out("shin", 172, 8)), ("rail_shin", out("shin", 172, 8)),
              ("hook", out("shin", 194, 8)), ("boot", out("shin", 172, -14))]
    t = (86, -76, 70)
    r4 = lc.shot(f"{PRE}_r4.png", files, apart, cam=at(t, (0.50, 0.66, 0.50), 1330), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 3: the tall-stand leg. A goose-neck thigh hangs plumb past the stock hip bracket",
             [f"Knee {k0:+.0f} to {k1:+.0f} deg on the knee-ankle line (stock {STOCK['knee'][0]:+.0f} to {STOCK['knee'][1]:+.0f}; 85 below level was asked, the hip servo is in the way). Tallest stand: belly {tl['belly']:.0f} mm "
              f"(stock {STOCK['tall']:.0f}), steps over {step:.0f} mm (stock {sstep:.0f}). Lowest crouch {cr['h']:.0f}.",
              f"Cost: standing {hi[2]:.0f} mm high as drawn (belly {ZF0 - FLOOR:.0f}), {per_leg - STOCK['leg_g']:+.0f} g a leg, folded {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} high (stock {STOCK['fold'][0]} x {STOCK['fold'][1]} x {STOCK['fold'][2]}). "
              f"Printed {grams:.0f} g in {pieces} pieces. Servo hole positions are assumed, leads not drawn, tools are placeholders."],
             [(r1, f"Whole robot, review colours, standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm\nHips turned out {SPLAY:.0f} deg. Front left leg: hook on the shin rail, lamp / camera pod on the new thigh rail."),
              (r2, f"From the side: standing, belly {ZF0 - FLOOR:.0f} mm (left); tallest stand, belly {tl['belly']:.0f}, over a {step:.0f} mm bar (right)\nBelow: lowest crouch {cr['h']:.0f} mm high (left); folded on the belly, {fo['length']:.0f} x {fo['width']:.0f} mm from above, {fo['h']:.0f} high (right)."),
              (r3, "One leg: hanging at the tallest stand (left), standing with both tools (right)\nHip: flat, shaft vertical. Knee: on its side on the hip. Foot: on its side in the thigh."),
              (r4, "Chassis and one leg pulled apart\nStock bracket and knee servo; new thigh, rail and pod; foot servo; stock shin, hook, tip.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket (stock)", COLOURS["coxa"]), ("goose-neck thigh (new)", COLOURS["link"]),
              ("shin (stock)", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tools", COLOURS["hook"]), ("servos", COLOURS["hip"]),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]), ("bar to step over", COLOURS["bar"])], cols=2)
    print("sheet written")
