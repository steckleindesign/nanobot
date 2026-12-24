"""Variant "inline and low" (2026-12-22): a chassis + leg layout CONCEPT. FOR REVIEW ONLY, nothing is fitted or ordered.

The one idea: the four hip servos lie ALONG the body (long axis fore-aft, shaft still vertical, shaft at the outer
end) in two side rails, and the boards sit LOW in a bay between the rails instead of on posts above everything.
Then nothing of the body is higher than the hip brackets, even with the second board fitted.

Printed parts (5 different, 14 pieces):
  pan     chassis lower half: belly plate, a walled bay for the boards, two side rails. In each rail two hip servos
          lie end to end, back to back, with a lead pocket between them. Screws go through the rail's OUTER wall
          into the servo case (positions ASSUMED). Nose with the standard tool rail at the front.
  frame   chassis top: one flat ring. Caps both rails (clamps the four hip servos from above, hides the lead
          pockets) and ties the rail tops together. Five M3 into captive nuts. Both boards drop through its window.
  coxa    hip-to-knee bracket, REWORKED from the baseline: the back wall is 22 mm wide instead of 28 and the side
          lips start 9 mm further out, so the bracket can turn further round a servo that now lies along the body.
  link, shin   knee-to-foot bracket and foot piece: the BASELINE parts, unchanged (imported from chassis_concept).

Hip angle "theta" of a leg: 0 = pointing straight along the body away from the middle (front legs: straight
ahead), 90 = straight out sideways. Drawn at 45. The servo body now lies behind the shaft, so the clear range is
centred on straight ahead, not on straight out as in the baseline.

Frames: leg frame as in chassis_concept (x outward along the leg, z up, hip axis = z axis, z = 0 = underside of the
hip servo). Chassis solids: X forward, Y left, z as in the leg frame. Pictures: Z up from the floor.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python chassis_inline_low.py [spp] [check]
  -> chassis_inline_low.png, step/*.step"""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "chassis_concept"))
import chassis_concept as cc         # baseline constants, helpers and leg parts; importing builds nothing
from chassis_concept import box, rbox, zc, yc, xc, L, W, HC, OFF, c, COXA, FEM, TIB, A, ZT0, ZT1, ZB0, ZB1, XW0, XW1, KZ, HY, XA, ZA, FLOOR, RAIL_D, RAIL_F
lc = cc.lc
TMP = lc.TMP

# ---- layout (everything about the servo itself comes from chassis_concept and is ASSUMED there) ----
WALL = 3.0                           # pan walls and belly plate
XH = 40.0                            # hip axes at +-XH: two servos back to back leave a 2 * (XH - 34.2) = 11.6 mm lead pocket
YB = 30.5                            # half width of the board bay (board 60 wide + 0.5 each side)
YH = YB + WALL + c + W / 2           # hip axes from the centre line: 46.15
YI = YB + WALL                       # outer face of the bay wall = inner wall of a rail
YO0 = YH + W / 2 + c                 # outer rail wall
YO1 = YO0 + WALL
XB = 50.5                            # half length of the board bay
XE = XB + WALL                       # front and back faces of the pan
RX = XH - 12.5                       # rail floor, outer wall and cap stop here: the 10 mm servo discs turn beyond it
RC = 8.0                             # the rail's outer corners are rounded this much so the bracket wall can pass
NX = XE + 7.0                        # front face of the nose
TAILX = XE + 4.0                     # back face of the small block that takes the frame's rear screw
BZ = 10.0                            # underside of the main board: 10 mm of lead space under it
PILLAR = 22.0                        # second board this far above the main one (gap between the boards)
B2Z = BZ + 1.6 + PILLAR              # underside of the second board
FZ0, FZ1 = HC, HC + 3.0              # frame
SPLAY = 45.0                         # drawn hip angle
WH = 11.0                            # half width of the reworked bracket wall (baseline 14)
LIP0 = 27.0                          # the reworked bracket's side lips start here (baseline 18)
POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]      # board holes, 92 x 52 mm
TOPSCREWS = [(NX - 3.5, 10.0), (NX - 3.5, -10.0), (0.0, YH + 8.5), (0.0, -YH - 8.5), (-XE - 0.5, 0.0)]   # frame M3
HIPSCREWS = [(dx, z) for dx in (22.0, 30.0) for z in (8.0, 24.0)]         # ASSUMED: behind the hip axis, above the servo underside
NUT_AF, NUT_T = 5.8, 2.7             # M3 nut slot
EXTRA_G = 150.0                      # ASSUMED: boards, leads and screws, for the torque estimate only

# ---------------------------------------------------------------- hip-to-knee bracket, reworked
def coxa():
    top = zc(0, 0, 12.0, ZT0, ZT1).union(box(0, XW1, -WH, WH, ZT0, ZT1))
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW0, -WH, WH, ZB0, ZB1))
    xs = COXA + W / 2 + c
    shelf = rbox(XW0 - 4, xs + 3.0, -19.5, 19.5, ZB0, ZB1, 3.0)
    wall = box(XW0, XW1, -WH, WH, ZB0, ZT1)
    lips = (box(LIP0, xs + 3.0, HY + c, 19.5, ZB1, ZB1 + 9).union(box(LIP0, xs + 3.0, -19.5, -HY - c, ZB1, ZB1 + 9))
            .union(box(xs, xs + 3.0, -19.5, 19.5, ZB1, ZB1 + 9)))
    p = top.union(bot).union(shelf).union(wall).union(lips)
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):                # shaft access and four disc screws, top and bottom
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            p = p.cut(zc(7 * math.cos(a), 7 * math.sin(a), 1.15, z0, z1))
    for y in (-8.0, 8.0):                                                  # ASSUMED: screws into the knee servo's case
        for z in (KZ - 10.0, KZ - 26.0):
            p = p.cut(xc(y, z, 1.15, XW0 - 1, XW1 + 1))
    return p

# ---------------------------------------------------------------- chassis
def ring(z0, z1):
    return rbox(-XE, XE, -YI, YI, z0, z1, 4.0).cut(box(-XB, XB, -YB, YB, z0 - 1, z1 + 1))

def reliefs(z0, z1):
    """What is cut off the four outer rail corners (floor, wall and cap alike) to round them by RC."""
    out = None
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            cx, cy = sx * (RX - RC), sy * (YO1 - RC)
            x0, x1 = sorted((cx, sx * (RX + 1)))
            y0, y1 = sorted((cy, sy * (YO1 + 1)))
            k = box(x0, x1, y0, y1, z0, z1).cut(zc(cx, cy, RC, z0 - 1, z1 + 1))
            out = k if out is None else out.union(k)
    return out

def nut_slot(x, y, z, open_to):
    """M3 nut slot at height z for a vertical screw at (x, y); open_to = (dx, dy), which side the nut slides in from."""
    h = NUT_AF / 2
    x0, x1 = sorted((x - h if open_to[0] >= 0 else x + h, x + h + open_to[0] if open_to[0] > 0 else x - h + open_to[0] if open_to[0] < 0 else x + h))
    y0, y1 = sorted((y - h if open_to[1] >= 0 else y + h, y + h + open_to[1] if open_to[1] > 0 else y - h + open_to[1] if open_to[1] < 0 else y + h))
    return box(x0, x1, y0, y1, z, z + NUT_T)

def pan():
    p = rbox(-XE, XE, -YI, YI, -WALL, 0.0, 4.0).union(ring(-0.5, HC))                        # belly plate and bay walls
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YI - 0.5), sy * YO1))
        p = p.union(box(-RX, RX, y0, y1, -WALL, 0.0))                                        # rail floor
        y0, y1 = sorted((sy * YO0, sy * YO1))
        p = p.union(box(-RX, RX, y0, y1, -0.5, HC))                                          # rail outer wall
        y0, y1 = sorted((sy * (YH + 4.35), sy * (YO0 + 0.5)))
        p = p.union(box(-4.0, 4.0, y0, y1, -0.5, HC))                                        # column in the lead pocket (frame screw)
    p = p.union(rbox(XE - 1, NX, -15, 15, -WALL, HC, 2.0))                                   # nose
    p = p.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -WALL, 0.5))                   # stop under the nose rail
    p = p.union(box(-TAILX, -XE + 0.5, -8, 8, -WALL, HC))                                    # tail block (frame screw)
    for x, y in POSTS:
        p = p.union(zc(x, y, 3.5, -0.5, BZ))                                                 # board posts
    p = p.cut(reliefs(-WALL - 1, HC + 1))
    for x, y in POSTS:                                                                       # board screw from above, nut pocket under the belly
        p = p.cut(zc(x, y, 1.7, -WALL - 1, BZ + 1))
        p = p.cut(cq.Workplane("XY").polygon(6, 6.6).extrude(2.4).translate((x, y, -WALL - 0.01)))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YB - 1), sy * (YI + 1)))
        p = p.cut(box(-4.5, 4.5, y0, y1, 1.0, 8.0))                                          # leads: pocket -> under the board
        y0, y1 = sorted((sy * 10.0, sy * 24.0))
        p = p.cut(box(-XE - 1, -XB + 1, y0, y1, 13.0, 28.0))                                 # PLACEHOLDER: cable windows in the back wall
        y0, y1 = sorted((sy * (YO0 - 1), sy * (YO1 + 1)))
        for sx in (1.0, -1.0):
            for dx, z in HIPSCREWS:                                                          # ASSUMED: screws into the hip servo's case
                p = p.cut(yc(sx * (XH - dx), z, 1.15, y0, y1))
                y2, y3 = sorted((sy * (YO1 - 1.3), sy * (YO1 + 1)))                              # heads sunk flush: the leg passes close by
                p = p.cut(yc(sx * (XH - dx), z, 2.1, y2, y3))
    zl = HC / 2 + 1                                                                          # nose rail lock: M3 from the front, nut slot from above
    p = p.cut(xc(0, zl, 1.7, XE + 0.5, NX + 1)).cut(box(NX - 4.7, NX - 2.0, -2.9, 2.9, zl - 2.9, HC + 1))
    for (x, y), op in zip(TOPSCREWS, ((0, 6), (0, -6), (0, -6), (0, 6), (0, 9))):           # frame screws: clearance hole + nut slot
        p = p.cut(zc(x, y, 1.7, 18.0, HC + 1)).cut(nut_slot(x, y, 24.0, op))
    return p

def frame():
    f = ring(FZ0, FZ1)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YI - 0.5), sy * YO1))
        f = f.union(box(-RX, RX, y0, y1, FZ0, FZ1))                                          # rail caps
    f = f.union(rbox(XE - 1, NX, -15, 15, FZ0, FZ1, 2.0)).union(box(-TAILX, -XE + 0.5, -8, 8, FZ0, FZ1))
    f = f.cut(reliefs(FZ0 - 1, FZ1 + 1))
    for x, y in TOPSCREWS:
        f = f.cut(zc(x, y, 1.7, FZ0 - 1, FZ1 + 1))
    return f

def board(z):
    return cc.board().translate((0, 0, z - cc.BZ))

def pillars():
    p = None
    for x, y in POSTS:
        k = cq.Workplane("XY").polygon(6, 6.0).extrude(PILLAR).translate((x, y, BZ + 1.6))
        p = k if p is None else p.union(k)
    return p

def screws_hip(sy):                  # eight screws through one rail's outer wall, drawn seated, heads flush (M2-size, ASSUMED)
    p = None
    for sx in (1.0, -1.0):
        for dx, z in HIPSCREWS:
            k = yc(sx * (XH - dx), z, 1.0, YO1 - 8.0, YO1 - 1.0).union(yc(sx * (XH - dx), z, 1.9, YO1 - 1.2, YO1))
            p = k if p is None else p.union(k)
    return p if sy > 0 else p.mirror("XZ")

def screws_top():                    # five M3 that hold the frame
    p = None
    for x, y in TOPSCREWS:
        k = zc(x, y, 1.5, FZ1 - 11.0, FZ1).union(zc(x, y, 2.75, FZ1, FZ1 + 1.8))
        p = k if p is None else p.union(k)
    return p

# ---------------------------------------------------------------- assembly
LEG_FIXED = ("hip", "horn_hip")
G_COXA, G_LINK, G_FOOT = ("coxa", "knee", "horn_knee"), ("link",), ("foot", "horn_foot", "shin", "rail_shin", "boot")
LEG_MOVING = G_COXA + G_LINK + G_FOOT
BODY = ("pan", "rail_nose", "frame", "board", "board2", "pillars", "screws_l", "screws_r", "screws_top")
PRINTED = (("pan", 1), ("frame", 1), ("coxa", 4), ("link", 4), ("shin", 4))
STEEL = "#8d9095"
COLOURS = dict(cc.COLOURS, pan=cc.COLOURS["tub"], frame=cc.COLOURS["deck"], board2="#3f7d58", pillars=STEEL, screws_l=STEEL, screws_r=STEEL, screws_top=STEEL)
lc.ROUGH.update(screws_l=0.12, screws_r=0.12, screws_top=0.12, pillars=0.15, board2=0.3)

def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])

def Tr(x, y, z):
    M = np.eye(4)
    M[:3, 3] = (x, y, z)
    return M

def raise_about(px, pz, deg):
    """Leg frame: turn about the y-parallel line through (px, pz) so that points further out (+x) go UP by deg."""
    a = math.radians(-deg)
    R = np.array([[math.cos(a), 0, math.sin(a), 0], [0, 1, 0, 0], [-math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])
    return Tr(px, 0, pz) @ R @ Tr(-px, 0, -pz)

def pose(alpha, beta):
    """Leg-frame matrices (link group, foot group) for: link alpha deg above level, shin leaning beta deg outward from vertical.
    The parts are drawn at alpha = A (15), beta = 0."""
    K = raise_about(COXA, KZ, alpha - A)
    ax, _, az, _ = K @ np.array([XA, 0, ZA, 1.0])
    return K, raise_about(ax, az, beta - (alpha - A)) @ K

def leg_frames(theta=SPLAY, dz=-FLOOR, dx=0.0):
    """(name, leg -> robot matrix for the hip servo, same for the parts that turn with the hip)"""
    out = []
    for sx, fr in ((1.0, "front"), (-1.0, "rear")):
        for sy, side in ((1.0, "left"), (-1.0, "right")):
            M = Tr(dx + sx * XH, sy * YH, dz) @ np.diag([sx, sy, 1.0, 1.0])
            out.append((f"{fr} {side}", M, M @ Rz(theta)))
    return out

def leg_items(extra_on=None, theta=SPLAY, alpha=A, beta=0.0, dz=-FLOOR, dx=0.0):
    K, FB = pose(alpha, beta)
    items = []
    for name, M, MR in leg_frames(theta, dz, dx):
        items += [(n, M) for n in LEG_FIXED] + [(n, MR) for n in G_COXA] + [(n, MR @ K) for n in G_LINK] + [(n, MR @ FB) for n in G_FOOT]
        if extra_on and name == extra_on[0]:
            items.append((extra_on[1], MR @ FB))
    return items

def build():
    hh, hk, hf = cc.horns()
    dxn = (NX - cc.NX, 0, 0)                                              # the baseline nose rail and example gripper, moved to this nose
    s = dict(hip=cc.servo_hip(), knee=cc.servo_side(COXA, KZ), foot=cc.servo_side(XA, ZA), horn_hip=hh, horn_knee=hk, horn_foot=hf, coxa=coxa(),
             link=cc.link(), shin=cc.shin(), rail_shin=cc.rail_shin(), boot=cc.boot(), hook=cc.hook(), pan=pan(), frame=frame(),
             rail_nose=cc.rail_nose().translate(dxn), board=board(BZ), board2=board(B2Z), pillars=pillars(), screws_l=screws_hip(1), screws_r=screws_hip(-1),
             screws_top=screws_top(), gripper=cc.gripper().translate(dxn), gripper_servo=cc.gripper_servo().translate(dxn))
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[name] = os.path.join(TMP, f"cil_{name}.ply")
        lc.write_flat(files[name], V, F)
        info[name] = (sol.val().Volume(), V.min(0), V.max(0))
        pts[name] = V[ConvexHull(V).vertices]                              # enough for any extreme of the part after a rigid move
    return s, files, info, pts

def mv(M, P):
    return P @ M[:3, :3].T + M[:3, 3]

# ---------------------------------------------------------------- checks
def vol(a, b):
    try:
        return a.intersect(b).val().Volume()
    except Exception:
        return 0.0

def bb(sol):
    b = sol.val().BoundingBox()
    return np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])

def place(sol, theta, sx=1.0, sy=1.0):
    """A leg-frame solid placed on the chassis (z = 0 at the hip servo's underside) as the leg (sx, sy) at hip angle theta."""
    p = sol.rotate((0, 0, 0), (0, 0, 1), theta).translate((XH, YH, 0))
    if sy < 0:
        p = p.mirror("XZ")
    if sx < 0:
        p = p.mirror("YZ")
    return p

def posed(s, alpha, beta):
    """The leg's solids with the knee and ankle turned to (alpha, beta), same convention as pose()."""
    d = alpha - A
    K, _ = pose(alpha, beta)
    ax, _, az, _ = K @ np.array([XA, 0, ZA, 1.0])
    kn = lambda w: w.rotate((COXA, 0, KZ), (COXA, 1, KZ), -d)
    out = dict(s)
    for n in G_LINK:
        out[n] = kn(s[n])
    for n in G_FOOT + ("hook",):
        out[n] = kn(s[n]).rotate((ax, 0, az), (ax, 1, az), -(beta - d))
    return out

def leg_clashes(s, with_hook=True):
    bad = []
    leg = LEG_FIXED + LEG_MOVING + (("hook",) if with_hook else ())
    for i, a in enumerate(leg):
        for b in leg[i + 1:]:
            if {a, b} in ({"shin", "rail_shin"}, {"shin", "boot"}):
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    return bad

def body_clashes(s):
    bad = []
    body = BODY + ("gripper", "gripper_servo")
    ok = ({"pan", "rail_nose"},)
    for i, a in enumerate(body):
        for b in body[i + 1:]:
            if {a, b} in ok:
                continue
            v = vol(s[a], s[b])
            if v > 0.5:
                bad.append((a, b, round(v, 1)))
    for sx in (1.0, -1.0):                                                 # the four hip servos in their pockets
        for sy in (1.0, -1.0):
            for n in LEG_FIXED:
                h = place(s[n], 0.0, sx, sy)
                for b in ("pan", "frame", "board", "board2", "screws_top"):
                    v = vol(h, s[b])
                    if v > 0.5:
                        bad.append((f"{n} {sx:+.0f}{sy:+.0f}", b, round(v, 1)))
    return bad

def swing_hits(s, static, theta, sl=None):
    """Front left leg at hip angle theta (leg solids `sl`, default the drawn pose): what it touches."""
    sl = sl or s
    hits = []
    for a in LEG_MOVING:
        m = place(sl[a], theta)
        lo, hi = bb(m)
        for b, (sol, blo, bhi) in static.items():
            if np.all(lo < bhi) and np.all(blo < hi) and vol(m, sol) > 0.5:
                hits.append(f"{a}/{b}")
    return hits

def swing_range(s, names, extra=None):
    """Clear range of the front left hip about the drawn angle, 1 degree resolution, against the named chassis solids
    (+ its own hip servo). Returns (lowest clear angle, highest clear angle, what stops it at each end)."""
    static = {n: (s[n],) + bb(s[n]) for n in names}
    own = place(s["hip"], 0.0)
    static["own hip servo"] = (own,) + bb(own)
    for k, sol in (extra or {}).items():
        static[k] = (sol,) + bb(sol)
    assert not swing_hits(s, static, SPLAY), swing_hits(s, static, SPLAY)
    ends = []
    for step in (-1, 1):
        th, stop = SPLAY, []
        while abs(th - SPLAY) < 170:
            stop = swing_hits(s, static, th + 5 * step)
            if stop:
                break
            th += 5 * step
        if stop:
            for k in range(1, 5):                                          # refine to 1 degree inside the last 5
                h = swing_hits(s, static, th + step)
                if h:
                    stop = h
                    break
                th += step
        ends.append((th, stop))
    return ends[0][0], ends[1][0], ends[0][1], ends[1][1]

def crosses(s, plane, lo, hi):
    """First hip angle (scanning from the drawn angle towards lo or hi) at which the front left leg reaches the robot's
    centre plane: axis 1 (Y = 0) = it would meet the other front leg if both swing in alike; axis 0 (X = 0) = the rear leg."""
    P = np.vstack([PTS[n] for n in LEG_MOVING])
    step = -1 if lo < SPLAY and plane == 1 else 1
    th = SPLAY
    while (lo if step < 0 else SPLAY) <= th <= (SPLAY if step < 0 else hi):
        Q = mv(Tr(XH, YH, 0) @ Rz(th), P)
        if Q[:, plane].min() < 0:
            return th
        th += step
    return None

def crouch(pts, info, clear_body, clear_shin, body_top=None):
    """Lowest overall height over all knee and ankle angles (1 degree grid), tools off.
    clear_body None: the robot may rest on anything (belly or brackets on the floor).
    otherwise: it stands on its four rubber tips with everything else of the body, brackets and links at least
    clear_body above the floor and the foot piece (other than the tip) at least clear_shin above it.
    body_top: use this leg-frame height for the top of the chassis and boards instead of this variant's (to compare the baseline)."""
    still = BODY + LEG_FIXED + G_COXA
    z0 = min(info[n][1][2] for n in still)
    z1 = max(info[n][2][2] for n in still)
    if body_top is not None:
        z1 = max(body_top, max(info[n][2][2] for n in LEG_FIXED + G_COXA))
    link = np.vstack([pts[n] for n in G_LINK])
    foot = np.vstack([pts[n] for n in G_FOOT if n != "boot"])
    best = None
    for al in range(-70, 61):
        for be in range(-30, 101):
            K, FB = pose(al, be)
            zl, zf, zb = mv(K, link)[:, 2], mv(FB, foot)[:, 2], mv(FB, pts["boot"])[:, 2]
            if clear_body is None:
                floor = min(z0, zl.min(), zf.min(), zb.min())
            else:
                floor = zb.min()
                if min(z0, zl.min()) < floor + clear_body or zf.min() < floor + clear_shin:
                    continue
            top = max(z1, zl.max(), zf.max(), zb.max())
            key = (round(top - floor, 1), abs(be))                         # among equal heights take the least sprawled
            if best is None or key < best[0]:
                reach = mv(FB, np.array([[XA, 0.0, FLOOR]]))[0, 0]
                best = (key, dict(h=top - floor, alpha=al, beta=be, floor=floor, top=top, reach=reach, belly=min(z0, zl.min()) - floor,
                                  legtop=max(zl.max(), zf.max(), zb.max()) - floor))
    return best[1]

def extent(pts, items):
    P = np.vstack([mv(M if np.ndim(M) == 2 else Tr(*M), pts[n]) for n, M in items])
    return P.min(0), P.max(0)

if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    a = math.radians(SPLAY)
    fx, fy = XH + XA * math.cos(a), YH + XA * math.sin(a)
    Z = (0.0, 0.0, -FLOOR)
    body_items = [(n, Z) for n in BODY]
    lo, hi = extent(PTS, body_items + leg_items())
    lo_t, hi_t = extent(PTS, body_items + leg_items(("front left", "hook")) + [("gripper", Z), ("gripper_servo", Z)])
    belly, under = -WALL - FLOOR, ZB0 - FLOOR
    top1, top2, topline = BZ + 1.6 - FLOOR, B2Z + 1.6 - FLOOR, ZT1 - FLOOR
    body_top = max(info[n][2][2] for n in ("pan", "frame", "board2", "screws_top")) - FLOOR
    base_top = cc.BZ + 1.6 - cc.FLOOR
    print(f"knee axis z {KZ:.1f}; ankle ({XA:.1f}, {ZA:.1f}); floor {-FLOOR:.1f} below the hip servo's underside (leg pose as the baseline)")
    print(f"hip axes at X +-{XH:.1f}, Y +-{YH:.2f}; chassis {2 * XE:.0f} long (+{NX + RAIL_D - XE:.0f} nose, +{TAILX - XE:.0f} tail block) x {2 * YO1:.0f} wide over the rails "
          f"(baseline {2 * cc.XE:.0f} x {2 * (cc.YH + OFF):.0f}); chassis alone {info['frame'][2][2] + WALL:.0f} high")
    print(f"feet at X +-{fx:.0f}, Y +-{fy:.0f}: stance {2 * fx:.0f} long x {2 * fy:.0f} wide at hip angle {SPLAY:.0f}")
    print(f"overall, drawn pose, no tools: {hi[0] - lo[0]:.0f} long x {hi[1] - lo[1]:.0f} wide x {hi[2]:.0f} high (the links are the highest point); "
          f"with the example gripper and hook {hi_t[0] - lo_t[0]:.0f} x {hi_t[1] - lo_t[1]:.0f} x {hi_t[2]:.0f}")
    print(f"belly plate {belly:.0f} above the floor; lowest point between the feet (hip bracket shelves) {under:.0f}")
    print(f"top of the main board {top1:.1f} above the floor (baseline {base_top:.1f}); top of the second board {top2:.1f}; "
          f"chassis top (frame screw heads) {body_top:.1f}; top line = top of the hip brackets {topline:.1f}; knee servo tops {KZ + OFF - FLOOR:.1f}")
    print(f"second board: top face {ZT1 - (B2Z + 1.6):.1f} below the top line, {ZT0 - (B2Z + 1.6):.1f} under the sweep of the hip brackets' top arms; "
          f"baseline with the same second board would top out at {base_top + PILLAR + 1.6:.1f}")
    grams, pieces = 0.0, 0
    for n, k in PRINTED:
        v, plo, phi = info[n]
        extra = info["rail_nose"][0] if n == "pan" else info["rail_shin"][0] if n == "shin" else 0.0
        grams += k * (v + extra) / 1000 * 1.01
        pieces += k
        print(f"  {n:5s} {(v + extra) / 1000:6.2f} cm3 = {(v + extra) / 1000 * 1.01:5.1f} g nylon (x{k})   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm")
    print(f"  printed parts {grams:.0f} g solid nylon incl. tool rails ({pieces} pieces, {len(PRINTED)} different); 12 servos {12 * cc.SERVO_G:.0f} g")
    rest = crouch(PTS, info, None, None)
    walk = crouch(PTS, info, 6.0, 1.5)
    for label, r in (("resting on the floor", rest), ("standing on the tips, 6 mm under everything else", walk)):
        cx, cy = XH + r["reach"] * math.cos(a), YH + r["reach"] * math.sin(a)
        print(f"crouch, {label}: {r['h']:.1f} mm overall at link {r['alpha']:+d} deg from level, shin {r['beta']:+d} deg out from vertical; "
              f"chassis and brackets top out at {max(info[n][2][2] for n in BODY + LEG_FIXED + G_COXA) - r['floor']:.1f}, legs at {r['legtop']:.1f}; "
              f"feet {r['reach']:.0f} mm from the hip axis = {2 * cx:.0f} x {2 * cy:.0f} mm apart; ground clearance {r['belly']:.1f}")
    b1 = crouch(PTS, info, 6.0, 1.5, body_top=cc.BZ + 1.6)
    b2 = crouch(PTS, info, 6.0, 1.5, body_top=cc.BZ + 1.6 + PILLAR + 1.6)
    print(f"   same standing crouch with the BASELINE board heights on these legs: {b1['h']:.1f} mm with the main board only, {b2['h']:.1f} mm with the second board "
          f"(bare boards, no components counted in either design)")
    mass = grams + 12 * cc.SERVO_G + EXTRA_G
    for label, al, be in (("drawn pose", A, 0.0), ("standing crouch", walk["alpha"], walk["beta"])):
        K, FB = pose(al, be)
        arm = mv(FB, np.array([[XA, 0.0, FLOOR]]))[0, 0] - COXA
        print(f"   knee torque, {label}: foot {arm:.0f} mm out from the knee axis -> {mass / 4000 * arm / 10:.1f} kg.cm on four legs, {mass / 3000 * arm / 10:.1f} on three "
              f"(servo 17 at 6 V; {mass:.0f} g assumed = prints + servos + {EXTRA_G:.0f} g for boards, leads, screws; no battery)")
    bad = leg_clashes(s) + body_clashes(s)
    print("clashes in the drawn pose:", bad if bad else "none")
    if "check" in sys.argv:
        body = ("pan", "frame", "board", "board2", "pillars", "rail_nose", "screws_top", "screws_l")
        t0, t1, w0, w1 = swing_range(s, body)
        print(f"front left hip, no tools: clear from {t0:+.0f} to {t1:+.0f} deg (0 = straight ahead, 90 = straight out, drawn {SPLAY:.0f}): "
              f"{SPLAY - t0:.0f} forward and {t1 - SPLAY:.0f} backward of the drawn pose")
        print(f"   stops forward on {', '.join(w0) or 'nothing'}; backward on {', '.join(w1) or 'nothing'}")
        g0, g1, v0, v1 = swing_range(s, body + ("gripper", "gripper_servo"))
        print(f"   with the example nose gripper fitted: {g0:+.0f} to {g1:+.0f} deg; stops forward on {', '.join(v0) or 'nothing'}")
        print(f"   reaches the centre plane Y = 0 (other front leg, if both swing in alike) at {crosses(s, 1, -90, SPLAY)} deg; "
              f"reaches X = 0 (rear leg, if both swing together alike) at {crosses(s, 0, SPLAY, 180)} deg")
        print("   baseline for comparison (its own check, 15 deg steps, not tested beyond straight ahead): clear from 0 to 150 deg in the same terms = 45 forward, 105 backward")
        for label, r in (("resting", rest), ("standing", walk)):
            sl = posed(s, r["alpha"], r["beta"])
            cb = leg_clashes(sl, with_hook=False)
            static = {n: (s[n],) + bb(s[n]) for n in body}
            own = place(s["hip"], 0.0)
            static["own hip servo"] = (own,) + bb(own)
            cb += swing_hits(s, static, SPLAY, sl)
            print(f"clashes in the {label} crouch pose (one leg at the drawn hip angle, against itself and the chassis): {cb if cb else 'none'}")
        raise SystemExit
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n, _ in PRINTED:
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "pan" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"inline_low_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    TOOLS = [(n, Z) for n in ("gripper", "gripper_servo")]
    # 1: the whole robot
    t = (10, 0, 42)
    r1 = lc.shot("cil_r1.png", files, body_items + TOOLS + leg_items(("front left", "hook")), cam=at(t, (0.74, 0.50, 0.44), 900), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp)
    # 2: from the side, standing (left) and in the standing crouch (right)
    DS, DC = -185.0, 165.0
    zc_ = -walk["floor"]
    two = ([(n, (DS, 0.0, -FLOOR)) for n in BODY + ("gripper", "gripper_servo")] + leg_items(("front right", "hook"), dx=DS)
           + [(n, (DC, 0.0, zc_)) for n in BODY] + leg_items(alpha=walk["alpha"], beta=walk["beta"], dz=zc_, dx=DC))
    t = (13, 0, 30)
    r2 = lc.shot("cil_r2.png", files, two, cam=at(t, (0.0, -1.0, 0.21), 1680), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 3: chassis pulled apart. Near rail: servos seated, screws backed out. Far rail: servos lifted out.
    frames = leg_frames()
    near = [(n, M) for name, M, _ in frames if "left" in name for n in LEG_FIXED]
    far = [(n, Tr(0, 0, 46) @ M) for name, M, _ in frames if "right" in name for n in LEG_FIXED]
    lift = lambda n, dz, dy=0.0: (n, (0.0, dy, -FLOOR + dz))
    t = (0, 0, 88)
    r3 = lc.shot("cil_r3.png", files, [lift("pan", 0), lift("rail_nose", 0), lift("board", 0), lift("screws_l", 0, 20), lift("screws_r", 0, -20), lift("pillars", 40),
                                       lift("board2", 40), lift("frame", 78), lift("screws_top", 100)] + near + far,
                 cam=at(t, (0.60, 0.60, 0.53), 780), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 4: one leg
    t = (45, 0, 2)
    r4 = lc.shot("cil_r4.png", files, [(n, None) for n in LEG_FIXED + LEG_MOVING], cam=at(t, (0.30, -0.86, 0.36), 560), target=t, fov=24, colours=COLOURS,
                 floor=FLOOR, spp=spp)
    lc.sheet(os.path.join(HERE, "chassis_inline_low.png"), "Variant: inline and low. Hip servos lie along the body in two side rails, the boards sit between them",
             [f"Chassis {2 * XE:.0f} x {2 * YO1:.0f} mm and {info['frame'][2][2] + WALL:.0f} mm high (baseline {2 * cc.XE:.0f} x {2 * (cc.YH + OFF):.0f}). Top of the main board {top1:.0f} mm above the floor (baseline {base_top:.0f}); "
              f"the second board fits {ZT1 - (B2Z + 1.6):.0f} mm under the top of the hip brackets.",
              f"Feet {2 * fx:.0f} x {2 * fy:.0f} mm apart, belly {belly:.0f} mm. Legs as the baseline except a narrower hip bracket. Servo hole positions are assumed. Tools are placeholders."],
             [(r1, "Whole robot, review colours\nThe light green second board is level with the frame; nothing of the body is above the orange hip brackets."),
              (r2, f"From the side: standing {hi[2]:.0f} mm, crouched {walk['h']:.0f} mm\nLeft: drawn pose, main board top at {top1:.0f} mm. Right: lowest stance on its feet, {walk['belly']:.0f} mm under the brackets."),
              (r3, "Chassis pulled apart\nNear rail: servos seated, screws backed out of the outer wall. Far rail: servos lifted out."),
              (r4, "One leg\nBaseline leg; the hip servo now lies along the body, so the bracket swings about straight ahead.")],
             [("pan", COLOURS["pan"]), ("frame", COLOURS["frame"]), ("hip-to-knee bracket", COLOURS["coxa"]), ("knee-to-foot bracket", COLOURS["link"]),
              ("foot piece", COLOURS["shin"]), ("tool rails", COLOURS["rail_nose"]), ("example tools", COLOURS["gripper"]), ("servos", COLOURS["hip"]),
              ("main board", COLOURS["board"]), ("second board", COLOURS["board2"]), ("screws, pillars", STEEL)], cols=2)
    print("sheet written")
