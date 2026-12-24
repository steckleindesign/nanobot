"""The 2026-12-24 tool set for the boards_on_edge print sets (the same file is copied into each of the three sets' folders).

Six tools and no others: gripper_leg (the front claws, drawn by the set), basket (drawn by the set), and here
  gripper_chassis   nose rail: body with a micro servo (MG92B size) standing shaft DOWN, a fixed jaw and a jaw on the servo's horn
  scoop             nose rail: dustpan tray, lip near the floor
  mop_chassis       nose rail: plate for a hook-and-loop microfibre pad on the floor
  duster            claw-held (the set's wedge handle and dock taper): a slotted tongue for a strip of microfibre, reaching beyond the foot
  mop_leg           claw-held: a small pad plate under the claw
Nose tools are drawn in the chassis frame (X forward, Y left) from a parameter object `g`:
  NX        x of the face the rail stands on            RZ0, RZ1  underside and top of a tool's saddle on the rail
  ZL        height of the M3 lock                       FLOOR     z of the floor in the drawn stance
  HEADX     (optional) where the lock screw's head seats, ahead of NX (8.5)
  slot(z0, z1)  the rail's slot as a solid to cut       RAIL_D    depth of the rail (4)
Leg tools are drawn in the shin frame of the front left leg, added to the set's own `tool_base()` (handle, arm, taper), from `t`:
  X0, X1, Y0, Y1  the arm beside the claw               ZA0, ZA1  its underside and top          YC  taper axis y
  ZT        lowest level a tool may reach (the docking path is checked to this)       XR  how far out (+x) a tool may reach
Soft bought parts (cloth, pads) are drawn as placeholder solids so that they are in the clash checks and the pictures.
Importing this file builds nothing."""
import math
import numpy as np
import cadquery as cq

mL, mW, mH = 22.5, 12.0, 25.0        # micro servo, MG92B as measured by the owner: case
mEO, mET, mED = 4.25, 2.0, 2.5       # ears: overhang each end, thickness, below the case top
mOFF, mHOLE = 5.0, 28.0              # shaft from the nearer end; ear holes apart
mTOW, mSPL = 4.0, 0.3                # tower above the case top, spline end above that (as the bases draw it; horn face 4.3 above the case)
M2, M3 = 1.2, 1.7
SAD, SW = 11.5, 11.0                 # saddle: reaches this far ahead of the rail's face, half width
# gripper_chassis: heights above the floor
G_F0, G_F1 = 1.0, 10.0               # jaws
G_HUB = 11.0                         # top of the moving jaw's hub = horn face
G_CASE = G_HUB + mTOW + mSPL         # servo's case top (faces down)
G_EAR1 = G_CASE + mED + mET          # upper face of the ears = underside of the mount plate
G_PLT = 3.0
G_TOP = G_CASE + mH                  # servo's far end (up)
G_LEN = 40.0                         # jaw length from the shaft
G_GAP = 16.3                         # between the jaws when parallel (a 2x4 brick is 15.8 wide: the jaw turns 0.7 deg past parallel and holds it by its tip)
G_FIX = 22.5                         # fixed jaw's face below the shaft (0.75 mm outside the servo's ear)
G_IN = G_FIX - G_GAP                 # moving jaw's face below the shaft
G_YS = 6.25                          # shaft y: the servo's case is then centred on the rail
SOFT_D, SOFT_P = 4.0, 4.0            # ASSUMED thickness of the duster's cloth and of a pad with its hook-and-loop


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def rbox(x0, x1, y0, y1, z0, z1, r, sel="|Z"):
    return box(x0, x1, y0, y1, z0, z1).edges(sel).fillet(r)


def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def xc(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))


def xz(pts, y0, y1):                 # polygon in the x-z plane, from y0 to y1
    return cq.Workplane("XZ").polyline(pts).close().extrude(-(y1 - y0)).translate((0, y0, 0))


def xy(pts, z0, z1):
    return cq.Workplane("XY").polyline(pts).close().extrude(z1 - z0).translate((0, 0, z0))


def trap(x0, x1, w0, w1, z0, z1, r=0.0):   # plan trapezoid: half width w0 at x0, w1 at x1
    k = xy([(x0, -w0), (x1, -w1), (x1, w1), (x0, w0)], z0, z1)
    return k.edges("|Z").fillet(r) if r else k


# ================================================================= nose tools
def saddle(g):
    return rbox(g.NX + 0.2, g.NX + SAD, -SW, SW, g.RZ0, g.RZ1, 2.0)


def finish(k, g):                    # rail slot, lock hole and the driver's way to it, cut last
    k = k.cut(g.slot(g.RZ0 - 1.0, g.RZ1 + 1.0))
    return k.cut(xc(0, g.ZL, M3, g.NX, g.NX + SAD + 1.5)).cut(xc(0, g.ZL, 3.2, g.NX + getattr(g, "HEADX", 8.5), g.NX + 160.0))


def spine(g, z0, wide=SW):           # from the saddle down to a tool near the floor: a 3 mm plate under the saddle's front edge and a rib
    if z0 >= g.RZ0:
        return None
    return box(g.NX + SAD - 3.0, g.NX + SAD, -wide, wide, z0, g.RZ0 + 0.1).union(box(g.NX + g.RAIL_D + 0.5, g.NX + SAD, -1.5, 1.5, z0, g.RZ0 + 0.1))


def _join(k, q):
    return k if q is None else k.union(q)


def scoop(g):
    """Dustpan: floor 2 mm, underside g.SC_UP above the floor in the drawn stance; front edge 0.6 mm high, then a 45 deg ramp."""
    f0 = g.FLOOR + g.SC_UP
    x0, x1 = g.NX + SAD - 3.0, g.NX + SAD - 3.0 + g.SC_L
    wb, wf, hw = g.SC_WB, g.SC_WF, g.SC_H
    ta = (wf - wb) / (x1 - x0)
    ty = 2.0 * math.sqrt(1 + ta * ta)
    k = trap(x0, x1, wb, wf, f0, f0 + hw)
    k = k.cut(xy([(x0 + 2.0, -(wb + 2.0 * ta - ty)), (x1 + 1.0, -(wf + ta - ty)), (x1 + 1.0, wf + ta - ty), (x0 + 2.0, wb + 2.0 * ta - ty)], f0 + 2.0, f0 + hw + 1.0))
    k = k.cut(xz([(x1 - 24.0, f0 + hw), (x1 + 1.0, f0 + 3.0 - (hw - 3.0) / 24.0), (x1 + 1.0, f0 + hw + 1.0), (x1 - 24.0, f0 + hw + 1.0)], -wf - 1, wf + 1))   # side walls run down to 3 mm at the mouth
    k = k.cut(xz([(x1 - 1.4, f0 + 2.01), (x1 + 0.01, f0 + 0.6), (x1 + 0.01, f0 + 2.01)], -(wf - ty - 1.4 * ta - 0.02), wf - ty - 1.4 * ta - 0.02))                               # lip
    k = _join(saddle(g).union(k), spine(g, f0 + 0.1, min(SW, wb)))
    return finish(k, g)


def mop_chassis(g):
    """Pad plate on the floor ahead of the nose; the pad (bought, hook-and-loop) is SOFT_P thick under it."""
    f0 = g.FLOOR + SOFT_P
    x0, x1 = g.NX + SAD - 3.0, g.NX + SAD - 3.0 + g.MP_L
    k = trap(x0, x1, g.MP_WB, g.MP_WF, f0, f0 + 2.4, 5.0)
    n = int((x1 - x0 - 12.0) // 9.0)
    for i in range(n):                                                                        # lightening slots
        x = x0 + 7.0 + i * 9.0
        w = g.MP_WB + (g.MP_WF - g.MP_WB) * (x - x0) / (x1 - x0) - 7.0
        for sy in (1, -1):
            a, e = sorted((sy * 5.0, sy * w))
            k = k.cut(rbox(x, x + 4.0, a, e, f0 - 1, f0 + 4, 1.9))
    k = _join(saddle(g).union(k), spine(g, f0 + 0.1))
    return finish(k, g)


def mop_chassis_pad(g):
    x0 = g.NX + SAD - 3.0
    return trap(x0, x0 + g.MP_L, g.MP_WB, g.MP_WF, g.FLOOR + 0.02, g.FLOOR + SOFT_P - 0.02, 5.0)


def grip_xy(g):                      # shaft axis of the chassis gripper
    return g.NX + SAD + 1.0 + mW / 2 + 0.3, G_YS


def gripper_body(g):
    """Saddle, mount plate over the servo's ears (servo goes UP into the window, 2 x M2 from above with washers, loose nuts under the ears),
    web and fixed jaw. Lead clip: a slit in the saddle's -y side."""
    F = g.FLOOR
    XS, YS = grip_xy(g)
    YC = YS - mL / 2 + mOFF                                                                   # case centre
    p0, p1 = F + G_EAR1, F + G_EAR1 + G_PLT
    low = p0 < g.RZ0                                                                          # plate below the saddle: a column under the saddle carries it
    xp0 = g.NX + g.RAIL_D + 0.5 if low else g.NX + SAD - 0.5
    k = rbox(xp0, XS + 9.3, YS - G_FIX - 3.5, YC + mL / 2 + mEO + 3.0, p0, p1, 2.0)
    if low:
        k = k.union(box(xp0, g.NX + SAD, -SW, SW, p0, g.RZ0 + 0.1))
    k = k.union(box(XS - 9.3, XS + 9.3, YS - G_FIX - 3.5, YS - G_FIX, F + G_F0, p0 + 0.1))            # web
    k = k.union(rbox(XS - 9.3, XS + G_LEN, YS - G_FIX - 3.5, YS - G_FIX, F + G_F0, F + G_F1, 1.5, "|Y"))   # fixed jaw
    k = k.cut(box(XS - mW / 2 - 0.3, XS + mW / 2 + 0.3, YC - mL / 2 - 0.3, YC + mL / 2 + 0.3, p0 - 1, p1 + 1))        # window for the case
    k = k.cut(box(XS - M2, XS + M2, YC - mHOLE / 2 - M2, YC + mHOLE / 2 + M2, p0 - 1, p1 + 1))                           # ear screws: slots open to the window (1.25 mm would be left otherwise)
    k = saddle(g).union(k)
    zs1 = g.RZ1 - 3.0 if g.RZ1 - g.ZL > 9.9 else g.ZL - 5.0                                  # lead clip clear of the lock's bore
    k = k.cut(box(g.NX + 6.0, g.NX + SAD + 1.0, -SW - 1.0, -6.0, zs1 - 2.0, zs1))
    return finish(k, g)


def gripper_lead(g):
    """Keep-out for the servo's lead: out of the case end (up, on the -y end), back beside the saddle, through the clip."""
    F = g.FLOOR
    XS, YS = grip_xy(g)
    YC = YS - mL / 2 + mOFF
    zs1 = g.RZ1 - 3.0 if g.RZ1 - g.ZL > 9.9 else g.ZL - 5.0
    a = box(XS - 2.0, XS + 2.0, YC - mL / 2 - 3.0, YC - mL / 2 - 0.05, F + G_TOP - 5.0, F + G_TOP)
    c = box(g.NX + 6.2, g.NX + SAD - 0.05, -SW - 3.0, -6.2, zs1 - 1.9, zs1 - 0.1)
    bz0, bz1 = min(F + G_TOP - 5.0, zs1 - 1.9), max(F + G_TOP, zs1 - 0.1)
    return a.union(box(g.NX + SAD + 0.05, XS + 2.0, YC - mL / 2 - 3.0, YC - mL / 2 - 0.4, bz0, bz1)).union(c).union(box(g.NX + 6.2, g.NX + SAD + 0.1, -SW - 3.0, -SW - 0.05, bz0, bz1))


def gripper_finger(g):
    """Moving jaw, drawn shut. ASSUMED horn fit as the claws': single-arm horn in a recess 1.8 deep, centre screw from below."""
    F = g.FLOOR
    XS, YS = grip_xy(g)
    k = zc(XS, YS, 6.5, F + G_F0, F + G_HUB).union(box(XS, XS + 16.0, YS - G_IN, YS + 4.3, F + G_F0, F + G_HUB))
    k = k.union(rbox(XS, XS + G_LEN, YS - G_IN, YS - G_IN + 3.5, F + G_F0, F + G_F1, 1.5, "|Y"))
    k = k.cut(zc(XS, YS, 2.1, F, F + G_HUB + 1)).cut(zc(XS, YS, 3.7, F + G_HUB - 1.8, F + G_HUB + 0.1))
    return k.cut(box(XS, XS + 14.0, YS - 2.6, YS + 2.6, F + G_HUB - 1.8, F + G_HUB + 0.1))


def gripper_servo(g):
    F = g.FLOOR
    XS, YS = grip_xy(g)
    YC = YS - mL / 2 + mOFF
    s = box(XS - mW / 2, XS + mW / 2, YC - mL / 2, YC + mL / 2, F + G_CASE, F + G_TOP)
    s = s.union(box(XS - mW / 2, XS + mW / 2, YC - mL / 2 - mEO, YC + mL / 2 + mEO, F + G_CASE + mED, F + G_EAR1))
    return s.union(zc(XS, YS, 5.9, F + G_HUB + mSPL, F + G_CASE)).union(zc(XS, YS, 2.4, F + G_HUB + 0.02, F + G_HUB + mSPL))


def M_grip(g, phi):                  # moving jaw opened by phi degrees (towards +y)
    XS, YS = grip_xy(g)
    a = math.radians(phi)
    M = np.eye(4)
    M[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    M[:2, 3] = (XS - math.cos(a) * XS + math.sin(a) * YS, YS - math.sin(a) * XS - math.cos(a) * YS)
    return M


def grip_gap(phi):                   # between the jaws at their tips
    return G_GAP + G_LEN * math.sin(math.radians(phi))


def grip_brick_xy(g):                # where a 2x4 brick (31.8 x 15.8, long side along X) lies when the jaws shut on it
    XS, YS = grip_xy(g)
    return XS + 8.0 + 15.9, YS - G_FIX + 7.9 + 0.02


def grip_phi_brick():                # jaw angle on a 15.8 mm brick: the tip end of the jaw touches the brick's far corner
    return math.degrees(math.asin((15.8 + 0.04 - G_GAP) / 39.8))


# ================================================================= claw-held tools (shin frame, hand L)
def duster(base, t):
    """Tongue 2.4 mm thick beside the claw, three slots to thread a strip of microfibre through."""
    z0 = t.ZT + SOFT_D
    k = rbox(t.X0, t.XR, t.YC - 1.2, t.YC + 1.2, z0, t.ZA1, 3.0, "|Y")
    zm = (z0 + t.ZA1) / 2
    x = t.X1 + 5.0
    while x + 9.0 < t.XR - 4.0:
        k = k.cut(rbox(x, x + 9.0, t.YC - 2, t.YC + 2, zm - 1.5, zm + 1.5, 1.4, "|Y"))
        x += 13.0
    return base.union(k)


def duster_soft(t):                  # PLACEHOLDER for the cloth: wraps the tongue's sides, tip and underside
    z0 = t.ZT + SOFT_D
    k = rbox(t.X1 + 2.0, t.XR + SOFT_D, t.YC - 1.2 - SOFT_D, t.YC + 1.2 + SOFT_D, t.ZT, t.ZA1, 3.0, "|Y")
    return k.cut(box(t.X1 + 1.0, t.XR + 0.05, t.YC - 1.25, t.YC + 1.25, z0 - 0.05, t.ZA1 + 1))


def mop_leg(base, t):
    """Pad plate 2.4 mm thick under the arm and out beside the claw."""
    z0 = t.ZT + SOFT_P
    k = rbox(t.X0, t.XP, t.Y0, t.Y1, z0, z0 + 2.4, 3.0)
    if z0 + 2.4 < t.ZA0:
        k = k.union(box(t.X0, t.X1, t.Y0, t.Y1, z0 + 2.3, t.ZA0 + 0.1))
    return base.union(k)


def mop_leg_pad(t):
    return rbox(t.X0, t.XP, t.Y0, t.Y1, t.ZT + 0.02, t.ZT + SOFT_P - 0.02, 3.0)


# ================================================================= labels on a rendered panel
def annotate(path, cam, target, fov, labels, font):
    """labels: (text, world point, (dx, dy) of the text from the point in pixels). Camera as leg_concept.shot (fov across the width)."""
    from PIL import Image, ImageDraw
    im = Image.open(path).convert("RGB")
    W, H = im.size
    c = np.asarray(cam, float)
    f = np.asarray(target, float) - c
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    tn = math.tan(math.radians(fov) / 2)
    d = ImageDraw.Draw(im)
    for text, p, (ox, oy) in labels:
        q = np.asarray(p, float) - c
        px, py = W / 2 * (1 + (q @ r) / ((q @ f) * tn)), H / 2 - W / 2 * (q @ u) / ((q @ f) * tn)
        hw = d.textlength(text, font=font) / 2 + 10
        tx, ty = min(max(px + ox, hw), W - hw), min(max(py + oy, 18), H - 18)
        d.line((px, py, tx, ty), fill="#111111", width=2)
        d.ellipse((px - 4, py - 4, px + 4, py + 4), fill="#ffffff", outline="#111111", width=2)
        x0, y0, x1, y1 = d.textbbox((tx, ty), text, font=font, anchor="mm")
        d.rounded_rectangle((x0 - 6, y0 - 4, x1 + 6, y1 + 4), radius=5, fill="#fff8d6", outline="#111111", width=2)
        d.text((tx, ty), text, fill="#111111", font=font, anchor="mm")
    im.save(path)
    return path


def annotate_rows(path, cam, target, fov, labels, font):
    """For a crowded panel: labels (text, world point) are set in two rows, along the top and the bottom edge, in the order of their points
    from left to right, each with a leader to its point."""
    from PIL import Image, ImageDraw
    im = Image.open(path).convert("RGB")
    W, H = im.size
    c = np.asarray(cam, float)
    f = np.asarray(target, float) - c
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    tn = math.tan(math.radians(fov) / 2)
    P = []
    for text, p in labels:
        q = np.asarray(p, float) - c
        P.append((W / 2 * (1 + (q @ r) / ((q @ f) * tn)), H / 2 - W / 2 * (q @ u) / ((q @ f) * tn), text))
    ym = float(np.median([p[1] for p in P]))
    rows = {0: sorted([p for p in P if p[1] <= ym]), 1: sorted([p for p in P if p[1] > ym])}
    d = ImageDraw.Draw(im)
    for k, row in rows.items():
        for i, (px, py, text) in enumerate(row):
            hw = d.textlength(text, font=font) / 2 + 10
            tx = min(max(W * (i + 0.5) / len(row), hw), W - hw)
            ty = (26 + 44 * (i % 2)) if k == 0 else (H - 26 - 44 * (i % 2))
            d.line((px, py, tx, ty), fill="#111111", width=2)
            d.ellipse((px - 4, py - 4, px + 4, py + 4), fill="#ffffff", outline="#111111", width=2)
            x0, y0, x1, y1 = d.textbbox((tx, ty), text, font=font, anchor="mm")
            d.rounded_rectangle((x0 - 6, y0 - 4, x1 + 6, y1 + 4), radius=5, fill="#fff8d6", outline="#111111", width=2)
            d.text((tx, ty), text, fill="#111111", font=font, anchor="mm")
    im.save(path)
    return path


# ================================================================= thin walls (copy of lxkit.wall_probe)
def wall_probe(sol, n=2500, seed=1, tol=0.08):
    """Thickness seen from n random points on the surface, straight in along the normal, to where the ray leaves the solid.
    A reading counts as a WALL when the face it leaves by is within 35 deg of parallel to the one it entered; the others are
    wedges near an outside edge (dovetail flanks, chamfers). Returns dict(wall = thinnest wall, at = where, under16 / under12 =
    share of the surface whose wall reads under 1.58 / 1.18, wedge = share of readings under 1.2 that are wedges)."""
    vs, ts = sol.val().tessellate(tol, 0.25)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    N = np.cross(B - A, C - A)
    area = np.linalg.norm(N, axis=1)
    ok = area > 1e-9
    A, B, C, N, area = A[ok], B[ok], C[ok], N[ok], area[ok]
    N = N / area[:, None]
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(A), n, p=area / area.sum())
    r1, r2 = np.sqrt(rng.random(n))[:, None], rng.random(n)[:, None]
    P = (1 - r1) * A[idx] + r1 * (1 - r2) * B[idx] + r1 * r2 * C[idx]
    D = -N[idx]
    O = P + D * 1e-4
    E1, E2 = B - A, C - A
    best, par = np.full(n, np.inf), np.zeros(n, bool)
    for i0 in range(0, n, 200):
        o, dd = O[i0:i0 + 200, None, :], D[i0:i0 + 200, None, :]
        h = np.cross(dd, E2[None])
        a = (E1[None] * h).sum(2)
        a = np.where(np.abs(a) < 1e-12, 1e-12, a)
        f = 1.0 / a
        s = o - A[None]
        u = f * (s * h).sum(2)
        q = np.cross(s, E1[None])
        v = f * (dd * q).sum(2)
        t = f * (E2[None] * q).sum(2)
        hit = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6) & (t > 1e-3)
        tt = np.where(hit, t, np.inf)
        j = tt.argmin(1)
        best[i0:i0 + 200] = tt[np.arange(len(j)), j]
        par[i0:i0 + 200] = (N[j] * D[i0:i0 + 200]).sum(1) > math.cos(math.radians(35))
    best = np.where(np.isfinite(best), best, 99.0)
    w = np.where(par, best, 99.0)
    i = int(np.argmin(w))
    return dict(wall=float(w[i]), at=P[i].round(1).tolist(), under16=float((w < 1.58).mean()), under12=float((w < 1.18).mean()), wedge=float(((best < 1.2) & ~par).mean()))
