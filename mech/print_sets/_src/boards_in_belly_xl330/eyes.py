"""Electronics of 2026-12-24 for boards_in_belly_xl330: ONE main board, TWO Raspberry Pi Zero 2 W, TWO Raspberry Pi AI Cameras (no second board).
Bought parts are drawn as keep-out solids; printed: `pi_frame`, `pi_spacer` (x2), `cam_mast`.

SOURCES (official Raspberry Pi product briefs, read 2026-12-24):
  Pi Zero 2 W product brief, "Physical specification": 65 x 30 mm; four mounting holes 3.5 mm in from each edge (58 x 23 mm apart); along the connector edge,
    from the SD-card end: mini HDMI centre 12.4, micro-USB centres 41.4 and 54.0; 40-pin header footprint between the two holes of the other long edge.
    NOT in the brief, ASSUMED: board 1.0 mm thick, hole 2.75 mm, parts up to 3.5 mm on top and nothing below, connector body sizes, CSI connector centred on the short edge.
  AI Camera product brief: 25 x 24 x 11.9 mm; drawing: board 25 x 23.862, four 2.2 mm holes 21 apart across and 12.5 apart in height, 2.0 from the side edges,
    lens on the lower hole row and 14.5 below the top edge; connector block 5.71 high at the bottom edge on the back; horizontal field of view 66.3 +-3 deg,
    vertical 52.3 +-3 deg; focus 20 cm to infinity; ribbon 200 mm, 22-way 0.5 mm pitch FPC at the Pi Zero end. ASSUMED: ribbon 11.5 mm wide, minimum bend radius 4.5 mm.
Frames: Pi = board centre, underside z = 0, SD-card end at -x, CSI at +x, header edge at +y. Camera = lens centre on the board's front face, lens axis +x, top +z."""
import math
import numpy as np
import cadquery as cq

M2, M25, M3 = 1.2, 1.45, 1.7
PI_L, PI_W, PI_T, PI_UP = 65.0, 30.0, 1.0, 3.5
PI_HX, PI_HY = 29.0, 11.5
CAM_HY, CAM_HZ, CAM_BOT, CAM_TOP, CAM_TIP, CAM_BACK = 10.5, 12.5, -9.362, 14.5, 8.15, -3.75
HFOV, VFOV = 66.3, 52.3
RIB_W, RIB_T, RIB_R, RIB_LEN = 11.5, 0.6, 4.5, 200.0
FR_T, BOSS, SPACER = 2.5, 1.2, 4.5          # Pi frame thickness; its bosses stand this proud; spacer between the two Pis
NUT25, NUT2 = 5.2, 4.2                      # hex pockets across flats: M2.5 nut (5.0), M2 nut (4.0)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def zc(x, y, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))

def xcyl(y, z, r, x0, x1):
    return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))

def hexz(x, y, af, z0, z1):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

def hexx(y, z, af, x0, x1):                 # two flats face +-y
    return cq.Workplane("YZ").polygon(6, af / math.cos(math.pi / 6)).extrude(x1 - x0).rotate((0, 0, 0), (1, 0, 0), 30).translate((x0, y, z))

def ext_xz(pts, y0, y1):
    return cq.Workplane("XZ").polyline(pts).close().extrude(y1 - y0).translate((0, y1, 0))

def pitch(sol, deg, at):                    # lens axis turned DOWN by deg, then the camera frame's origin moved to `at`
    return sol.rotate((0, 0, 0), (0, 1, 0), deg).translate(tuple(at))

# ---------------------------------------------------------------- bought
def pi():
    k = box(-PI_L / 2, PI_L / 2, -PI_W / 2, PI_W / 2, 0, PI_T).edges("|Z").fillet(3.0)
    for sx in (1, -1):
        for sy in (1, -1):
            k = k.cut(zc(sx * PI_HX, sy * PI_HY, 1.375, -1, 2))
    x0 = -PI_L / 2
    k = k.union(box(x0 + 1.5, x0 + 13.5, -6.5, 5.5, PI_T, PI_T + 1.5))                       # microSD socket (card goes in from the -x end)
    k = k.union(box(x0 + 12.4 - 5.6, x0 + 12.4 + 5.6, -PI_W / 2 - 0.5, -PI_W / 2 + 7.0, PI_T, PI_T + 3.2))   # mini HDMI
    for cx in (41.4, 54.0):
        k = k.union(box(x0 + cx - 3.8, x0 + cx + 3.8, -PI_W / 2 - 0.3, -PI_W / 2 + 5.0, PI_T, PI_T + 2.6))   # micro USB
    k = k.union(box(-9.0, 3.0, -5.0, 7.0, PI_T, PI_T + 1.4))                                # processor
    return k.union(box(PI_L / 2 - 4.0, PI_L / 2 + 0.5, -7.5, 7.5, PI_T, PI_T + 1.3))         # 22-way camera connector

def pi_access():                            # ASSUMED plug and card sizes: what must be free to plug a Pi IN PLACE
    x0 = -PI_L / 2
    k = box(x0 + 12.4 - 6.5, x0 + 12.4 + 6.5, -PI_W / 2 - 22.0, -PI_W / 2 - 0.6, PI_T - 2.0, PI_T + 6.0)     # mini HDMI plug, 22 long
    for cx in (41.4, 54.0):
        k = k.union(box(x0 + cx - 5.5, x0 + cx + 5.5, -PI_W / 2 - 25.0, -PI_W / 2 - 0.4, PI_T - 2.0, PI_T + 5.0))   # micro USB plug, 25 long
    return k.union(box(x0 - 13.0, x0 + 1.4, -6.0, 5.0, PI_T + 0.3, PI_T + 1.3))              # microSD card pulled out 13 mm

def camera():
    k = box(-1.0, 0.0, -12.5, 12.5, CAM_BOT, CAM_TOP)
    for sy in (1, -1):
        for z in (0.0, CAM_HZ):
            k = k.cut(xcyl(sy * CAM_HY, z, 1.1, -2, 1))
    k = k.union(box(0.0, 3.9, -6.4, 6.4, -6.4, 6.4)).union(xcyl(0, 0, 3.6, 3.8, CAM_TIP))    # sensor block and lens
    return k.union(box(CAM_BACK, -0.9, -9.8, 9.8, CAM_BOT, CAM_BOT + 5.71))                  # ribbon connector on the back, at the bottom edge

def cam_holes():
    return [(sy * CAM_HY, z) for sy in (1, -1) for z in (0.0, CAM_HZ)]

# ---------------------------------------------------------------- printed
def pi_frame(posts, z0):
    """Stands on the four standoffs over the main board (M3 from above); two rails carry the Pi stack: bosses with M2.5 nut pockets underneath."""
    k = None
    for sx in (1, -1):
        bar = box(sx * 46.0 - 4.0, sx * 46.0 + 4.0, -30.0, 30.0, z0, z0 + FR_T)
        k = bar if k is None else k.union(bar)
    for sy in (1, -1):
        k = k.union(box(-50.0, 50.0, sy * PI_HY - 5.0, sy * PI_HY + 5.0, z0, z0 + FR_T))
        for sx in (1, -1):
            k = k.union(zc(sx * PI_HX, sy * PI_HY, 3.5, z0 + FR_T - 0.1, z0 + FR_T + BOSS))
    for sx in (1, -1):
        for sy in (1, -1):
            k = k.cut(zc(sx * PI_HX, sy * PI_HY, M25, z0 - 1, z0 + FR_T + BOSS + 1)).cut(hexz(sx * PI_HX, sy * PI_HY, NUT25, z0 - 1, z0 + 2.0))
    for x, y in posts:
        k = k.cut(zc(x, y, M3, z0 - 1, z0 + FR_T + 1))
    return k

def pi_spacer(z0):                          # one END piece (two are printed): two sleeves and a bar across the Pi, clear of the lower Pi's parts
    k = zc(PI_HX, PI_HY, 3.25, z0, z0 + SPACER).union(zc(PI_HX, -PI_HY, 3.25, z0, z0 + SPACER))
    k = k.union(box(PI_HX - 1.5, PI_HX + 1.5, -PI_HY, PI_HY, z0 + 2.0, z0 + SPACER))
    return k.cut(zc(PI_HX, PI_HY, M25, z0 - 1, z0 + SPACER + 1)).cut(zc(PI_HX, -PI_HY, M25, z0 - 1, z0 + SPACER + 1))

class Mast:
    """Camera mast on the nose: base under the deck's front screw (now M3 x 14 pan head), a tongue in the top of the nose's lock-nut slot against turning,
    an upright with the NAVIGATION camera (level, looking ahead) and an inclined plate with the TOOLING camera (lens axis TILT below level)."""
    def __init__(s, xs, nx, z0, tilt=55.0, zn=46.0, ct=(80.0, 72.0)):
        s.xs, s.nx, s.z0, s.tilt, s.zn = xs, nx, z0, tilt, zn                        # deck screw x; nose face x; top of deck and nose
        s.ux0, s.ux1, s.hw = 75.4, 79.0, 14.7                                        # upright (3.6 thick: 1.6 + nut pocket), half width
        s.cn = np.array([s.ux1 + 3.2 + 1.0, 0.0, zn])                                # navigation camera: lens centre on its board's front face
        s.ct = np.array([ct[0], 0.0, ct[1]])                                         # tooling camera
        t = math.radians(tilt)
        s.a, s.u = np.array([math.cos(t), 0.0, -math.sin(t)]), np.array([math.sin(t), 0.0, math.cos(t)])
        s.zb = z0 + 0.1
        s.slot = (s.zb + 3.0 + 1.4, s.zb + 3.0 + 4.9)                                # ribbon slot through the upright, above the screw's head
    def P(s, xc, zc_):                      # tooling camera frame -> (x, z)
        p = s.ct + xc * s.a + zc_ * s.u
        return (float(p[0]), float(p[2]))
    def part(s):
        zb, hw = s.zb, s.hw
        k = box(66.0, 93.0, -10.0, 10.0, zb, zb + 3.0).edges("|Z").fillet(2.0)
        k = k.union(box(s.nx - 4.6, s.nx - 2.1, -2.7, 2.7, zb - 3.6, zb + 0.1))                              # tongue
        ztop = s.zn + CAM_HZ + 4.0
        k = k.union(box(s.ux0, s.ux1, -hw, hw, zb + 2.9, ztop))                                              # upright
        for y, z in cam_holes():
            k = k.union(xcyl(y, s.zn + z, 2.8, s.ux1 - 0.1, s.ux1 + 3.2))
        plate = box(-7.8, -4.2, -hw, hw, CAM_BOT - 1.0, CAM_TOP + 1.0)
        for y, z in cam_holes():
            plate = plate.union(xcyl(y, z, 2.8, -4.3, -1.0))
        for y, z in cam_holes():
            plate = plate.cut(xcyl(y, z, M2, -9, 0)).cut(hexx(y, z, NUT2, -7.9, -5.8))
        k = k.union(pitch(plate, s.tilt, s.ct))
        for sy in (1, -1):                                                                                   # two cheeks, outside the camera's width
            y0, y1 = sorted((sy * 12.9, sy * hw))
            k = k.union(ext_xz([(s.ux0, s.zn - 6.0), (s.ux1, s.zn - 6.0), (s.ux1, ztop), s.P(-7.7, CAM_TOP + 1.0), s.P(-7.7, CAM_BOT - 1.0)], y0, y1))
        for y, z in cam_holes():
            k = k.cut(xcyl(y, s.zn + z, M2, s.ux0 - 1, s.ux1 + 4)).cut(hexx(y, s.zn + z, NUT2, s.ux0 - 0.1, s.ux0 + 2.0))
        for sy in (1, -1):                                                                                   # below the hip brackets' tops the upright is only +-12.5 wide: a front hip bracket (knee servo on it) sweeps 25.0 mm round its hip axis
            y0, y1 = sorted((sy * 12.5, sy * 20.0))                                                          # up to z = 52.7; the lower pair of nut pockets is open at the side there
            k = k.cut(box(60.0, s.ux0 + 2.0, y0, y1, zb + 2.8, 54.0))
            y0, y1 = sorted((sy * 13.3, sy * 20.0))                                                          # the 1.6 mm front skin keeps 1.6 beside the lower screw holes
            k = k.cut(box(s.ux0 + 1.9, s.ux1, y0, y1, zb + 2.8, 54.0))
        k = k.cut(box(s.ux0 - 1, s.ux1 + 1, -7.0, 7.0, s.slot[0], s.slot[1]))                                  # the navigation camera's ribbon passes here
        return k.cut(zc(s.xs, 0, M3, zb - 1, zb + 4))
    def cam_nav(s):
        return camera().translate(tuple(s.cn))
    def cam_tool(s):
        return pitch(camera(), s.tilt, s.ct)
    def frames(s):                          # name -> (lens point, axis, up)
        return dict(nav=(s.cn + np.array([CAM_TIP, 0, 0]), np.array([1.0, 0, 0]), np.array([0, 0, 1.0])), tool=(s.ct + CAM_TIP * s.a, s.a, s.u))

def strip(pts, w=RIB_W, t=RIB_T, r=RIB_R):
    """A ribbon in the plane y = 0 along the (x, z) points, bends of radius r. -> (solid, length)"""
    P = [np.array(p, float) for p in pts]
    edges, L, cur = [], 0.0, P[0]
    for i in range(1, len(P) - 1):
        d0, d1 = P[i] - P[i - 1], P[i + 1] - P[i]
        d0, d1 = d0 / np.linalg.norm(d0), d1 / np.linalg.norm(d1)
        ang = math.acos(max(-1.0, min(1.0, float(d0 @ d1))))
        tl = r * math.tan(ang / 2)
        a, e = P[i] - d0 * tl, P[i] + d1 * tl
        bis = d1 - d0
        m = P[i] + bis / np.linalg.norm(bis) * (r / math.cos(ang / 2) - r)
        edges.append(cq.Edge.makeLine(cq.Vector(cur[0], 0, cur[1]), cq.Vector(a[0], 0, a[1])))
        edges.append(cq.Edge.makeThreePointArc(cq.Vector(a[0], 0, a[1]), cq.Vector(m[0], 0, m[1]), cq.Vector(e[0], 0, e[1])))
        L += float(np.linalg.norm(a - cur)) + r * ang
        cur = e
    edges.append(cq.Edge.makeLine(cq.Vector(cur[0], 0, cur[1]), cq.Vector(P[-1][0], 0, P[-1][1])))
    L += float(np.linalg.norm(P[-1] - cur))
    path = cq.Wire.assembleEdges(edges)
    d0 = P[1] - P[0]
    d0 /= np.linalg.norm(d0)
    prof = cq.Workplane(cq.Plane(origin=(P[0][0], 0, P[0][1]), xDir=(0, 1, 0), normal=(d0[0], 0, d0[1]))).rect(w, t)
    return prof.sweep(cq.Workplane("XY").add(path), transition="round"), L

def lead(pts, r=1.5):                       # a round lead along 3D points
    k = None
    for p, q in zip(pts[:-1], pts[1:]):
        v = np.subtract(q, p)
        seg = cq.Workplane("XY").add(cq.Solid.makeCylinder(r, float(np.linalg.norm(v)), cq.Vector(*map(float, p)), cq.Vector(*map(float, v)))).union(cq.Workplane("XY").sphere(r).translate(tuple(map(float, q))))
        k = seg if k is None else k.union(seg)
    return k

# ---------------------------------------------------------------- what a camera sees (rays against the solids' triangles)
def tris(solids, tol=0.4):
    out = []
    for sol in solids:
        v, f = sol.val().tessellate(tol)
        V = np.array([[p.x, p.y, p.z] for p in v])
        out.append(V[np.array(f)])
    return np.concatenate(out)

def blocked(O, T, TR, t1=0.985):
    """Is the segment from O to T cut by a triangle (between 2 mm from O and t1 of the way)?"""
    d = T - O
    e1, e2 = TR[:, 1] - TR[:, 0], TR[:, 2] - TR[:, 0]
    p = np.cross(d, e2)
    det = np.einsum("ij,ij->i", e1, p)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s_ = O - TR[:, 0]
    u = np.einsum("ij,ij->i", s_, p) * inv
    q = np.cross(s_, e1)
    v = (q @ d) * inv
    t = np.einsum("ij,ij->i", e2, q) * inv
    hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 2.0 / np.linalg.norm(d)) & (t < t1)
    return bool(hit.any())

def in_view(fr, T):
    O, a, u = fr
    r = np.cross(u, a)
    d = np.asarray(T, float) - O
    x = d @ a
    return x > 0 and abs(math.degrees(math.atan2(d @ r, x))) <= HFOV / 2 and abs(math.degrees(math.atan2(d @ u, x))) <= VFOV / 2

def share(fr, pts, TR):
    """Of the target points: share inside the field of view, share inside it AND not hidden."""
    inv = [p for p in pts if in_view(fr, p)]
    free = [p for p in inv if not blocked(fr[0], np.asarray(p, float), TR)]
    return len(inv) / len(pts), len(free) / len(pts)

def view_blocked(fr, TR, rng=600.0, n=(25, 19)):
    """Share of the field of view (an n grid of rays) that ends on the robot within rng."""
    O, a, u = fr
    r = np.cross(u, a)
    k = 0
    for h in np.linspace(-HFOV / 2, HFOV / 2, n[0]):
        for v in np.linspace(-VFOV / 2, VFOV / 2, n[1]):
            d = a + r * math.tan(math.radians(h)) + u * math.tan(math.radians(v))
            k += blocked(O, O + d / np.linalg.norm(d) * rng, TR, t1=1.0)
    return k / (n[0] * n[1])

def cone(fr, zfloor, r=0.9):
    """The field of view's four edges down to the floor and its outline on the floor, as rods (for the picture). -> (solid, floor corners)"""
    O, a, u = fr
    rt = np.cross(u, a)
    C = []
    for h, v in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        d = a + rt * math.tan(math.radians(h * HFOV / 2)) + u * math.tan(math.radians(v * VFOV / 2))
        C.append(O + d * (zfloor + 0.8 - O[2]) / d[2])
    k = None
    for p, q in [(O, c) for c in C] + list(zip(C, C[1:] + C[:1])):
        seg = lead([p, q], r)
        k = seg if k is None else k.union(seg)
    return k, C
