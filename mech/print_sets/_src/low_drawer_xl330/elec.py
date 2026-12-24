"""Bought electronics as keep-out solids, ribbon strips and camera view tests for low_drawer_xl330 (ELECTRONICS CHANGE 2026-12-24).
Taken over from ../boards_on_edge_xl330/elec.py (same numbers and sources); only the helper imports differ.

Electronics of the XL330 boards-on-edge set after the ELECTRONICS CHANGE of 2026-12-24: one main board, two Raspberry Pi Zero 2 W,
two Raspberry Pi AI Cameras (navigation, tooling). Bought parts are drawn as keep-out solids; the printed camera mount is drawn here.

Where each number comes from:
  Pi Zero 2 W, "Raspberry Pi Zero 2 W mechanical drawing" (datasheets.raspberrypi.com/rpizero2/raspberry-pi-zero-2-w-mechanical-drawing.pdf):
      65 x 30 mm; four holes 3.5 mm from the edges (58 x 23 mm); 40-pin header centred 29 mm from the left holes on the top hole line;
      mini HDMI, USB and PWR IN centred 12.4, 41.4 and 54 mm from the left edge on the lower long edge; camera connector on the right
      short edge, SD card on the left one (shown, not dimensioned).
      ASSUMED (not on the drawing): board 1.0 mm thick, parts up to 4.0 mm above it (overall 5 mm as usually quoted), nothing to speak
      of under it, hole 2.75 mm for M2.5, camera connector centred on its edge, connector sizes, 10 g.
  AI Camera, "Raspberry Pi AI Camera" product brief, September 2024 (datasheets.raspberrypi.com/camera/ai-camera-product-brief.pdf):
      board 25 x 23.862 x 1 mm; four 2.2 mm holes, 21 mm apart across, 2.0 and 14.5 mm from the top edge; lens 12.5 mm from each side and
      14.4 mm from the top edge; lens module 12.8 mm wide; depths 3.875 and 6.98 mm ahead of the board, 2.75 mm behind it, 11.9 mm overall;
      a 19.61 mm wide part on the back at the cable edge (taken as the cable connector); field of view 66.3 deg horizontal (along the
      25 mm side), 52.3 deg vertical, +-3 deg; focus from 20 cm; cable 200 mm, "15 x 1 mm FPC or 22 x 0.5 mm FPC".
      ASSUMED: lens module 14 mm tall, barrel 7.5 mm across, lens front 8.15 mm ahead of the board (11.9 - 1 - 2.75), nothing taller
      than 1.5 mm on the board's front within the strips the mount's bars cover, 6 g.
  Ribbons: ASSUMED a 22-way 0.5 mm pitch cable 11.5 mm wide over its whole length, the 200 mm one the camera comes with, minimum
      bend radius 3 mm; drawn 0.6 mm thick. A flat 45 deg fold turns a ribbon through 90 deg in its own plane.
Importing builds nothing."""
import math
import numpy as np
import cadquery as cq
from OCP.gp import gp_Trsf
import os, sys
_M = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path.insert(0, os.path.join(_M, "chassis_concept"))
from chassis_concept import box, zc, yc, xc
def tf(sol, M):
    t = gp_Trsf(); t.SetValues(*[float(v) for v in np.asarray(M)[:3].ravel()])
    return cq.Workplane("XY").newObject([sol.val().moved(cq.Location(t))])
def vol(a, b_):
    try: return a.intersect(b_).val().Volume()
    except Exception: return 0.0
class b:                                     # stand-in for the other set's base module
    M3 = 1.7
    vol = staticmethod(vol)

# ---- Pi Zero 2 W, own frame: X along the 65 mm edge (camera connector at X = 65), Y across (header at the top), Z up from the top face
PI_L, PI_W, PI_T, PI_UP = 65.0, 30.0, 1.0, 4.0
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 26.5), (61.5, 26.5)]
PI_G, CAM_G, RIB_G = 10.0, 6.0, 2.0
M25, M25_AF, M25_NUT = 1.45, 5.0, 2.0        # M2.5: clearance radius, nut across flats, nut thickness
# ---- AI Camera, own frame: x = optical axis (forward), y across (the 25 mm side), z up the board away from the cable edge; origin on the board's front, on the axis
C_W, C_UP, C_DN, C_T = 25.0, 14.4, 9.462, 1.0
C_LENS = 8.15
C_HOLES = [(sy * 10.5, z) for sy in (1, -1) for z in (-0.1, 12.4)]
FOV_H, FOV_V = 66.3, 52.3
M2 = 1.2
BAR, BAR_Y0, BAR_Y1 = 5.2, 6.7, 13.3         # the mount's bars on the front of a camera board: thickness, inner and outer edge
RIB_W, RIB_T, RIB_R = 11.5, 0.6, 3.0


def pi_solid():
    """Own frame. Board, the envelope of its parts, the three plugs' sockets on the lower edge, SD socket with a card pushed in, camera connector."""
    k = box(0, PI_L, 0, PI_W, -PI_T, 0).edges("|Z").fillet(3.0)
    for x, y in PI_HOLES:
        k = k.cut(zc(x, y, M25 - 0.075, -PI_T - 1, 1))
    k = k.union(box(8.0, 57.0, 5.0, 22.0, 0, 2.0))                                            # chips and can (ASSUMED envelope)
    k = k.union(box(12.4 - 5.6, 12.4 + 5.6, -0.5, 7.0, 0, 3.3))                               # mini HDMI
    for x in (41.4, 54.0):
        k = k.union(box(x - 4.0, x + 4.0, -1.0, 5.0, 0, 2.9))                                 # micro USB (data), micro USB (power)
    k = k.union(box(-2.3, 11.5, 10.9, 22.9, 0, 1.5))                                          # SD socket, card standing 2.3 mm out
    return k.union(box(60.5, 65.5, 6.5, 23.5, 0, 1.3))                                        # camera connector


def pi_access():
    """Own frame, name -> solid: the room a micro USB and a mini HDMI plug and a card being pulled need. For the record only: in the pod
    there is none; they are reached with the Pi cover in the hand."""
    d = {"mini HDMI plug": box(12.4 - 6.5, 12.4 + 6.5, -22.0, -0.5, -1.5, 5.5)}
    for n, x in (("USB plug", 41.4), ("PWR plug", 54.0)):
        d[n] = box(x - 5.5, x + 5.5, -21.0, -1.0, -1.5, 5.0)
    d["SD card pulled"] = box(-15.5, -2.3, 10.9, 22.9, 0.2, 1.4)
    return d


def cam_solid():
    k = box(-C_T, 0, -C_W / 2, C_W / 2, -C_DN, C_UP)
    for y, z in C_HOLES:
        k = k.cut(xc(y, z, 1.1, -C_T - 1, 1))
    k = k.union(box(0, 3.875, -6.4, 6.4, -7.0, 7.0)).union(xc(0, 0, 3.75, 3.8, C_LENS))
    return k.union(box(-C_T - 2.75, -C_T + 0.01, -9.8, 9.8, -C_DN, -C_DN + 5.5))              # cable connector on the back


def M_cam(origin, pitch):
    """Camera frame -> chassis: looking forward and `pitch` degrees below level."""
    p = math.radians(pitch)
    M = np.eye(4)
    M[:3, 0] = (math.cos(p), 0, -math.sin(p))
    M[:3, 2] = (math.sin(p), 0, math.cos(p))
    M[:3, 3] = origin
    return M


def bars(z0, z1):
    """Camera frame: the two bars a camera board is screwed to, on its FRONT face either side of the lens module. M2 x 8 from behind
    through the board; the nut slides into a slot from the outer side. The bar touches the board only round the holes."""
    k = None
    for sy in (1, -1):
        y0, y1 = sorted((sy * BAR_Y0, sy * BAR_Y1))
        q = box(0, BAR, y0, y1, z0, z1)
        for lo, hi in ((z0 - 1, -3.0), (2.8, 9.5)):
            if hi > max(lo, z0):
                q = q.cut(box(-1, 1.5, y0 - 1, y1 + 1, max(lo, z0 - 1), min(hi, z1 + 1)))
        k = q if k is None else k.union(q)
    return k


def bar_cuts(k, M):
    for y, z in C_HOLES:
        sy = 1 if y > 0 else -1
        ya, yb = sorted((sy * 8.4, sy * (BAR_Y1 + 1.0)))
        k = k.cut(tf(xc(y, z, M2, -1, BAR + 1).union(box(1.7, 3.5, ya, yb, z - 2.05, z + 2.05)), M))
    return k


def mount(E):
    """Printed camera mount, chassis frame. A plate on the front hip cap and the nose top, held by the cap's rear M3 (countersunk, now
    M3 x 12) and a tongue in the top of the nose's nut slot; a sill, two uprights in front of the navigation camera's board and two
    arms sloping forward from them under the tooling camera's board."""
    Mn, Mt = E.M_NAV, E.M_TOOL
    zt = E.DZ1
    k = box(E.PL_X0, E.NX - 0.3, -4.8, 4.8, zt, zt + E.PL_T)
    k = k.union(box(E.NX - 4.5, E.NX - 2.2, -2.7, 2.7, zt - 4.0, zt + 0.1))                   # tongue
    k = k.union(box(E.XN, E.XN + BAR, -BAR_Y1, BAR_Y1, zt + E.PL_T, zt + E.PL_T + 3.0))       # sill, above the nose tools' lead ways
    k = k.union(tf(bars(zt + E.PL_T + 2.9 - Mn[2, 3], E.UP_TOP - Mn[2, 3]), Mn))              # uprights
    k = k.cut(tf(box(-60, 0, -40, 40, -60, 60), Mt))                                          # ... end under the tooling camera's board
    k = k.union(tf(bars(E.ARM_Z0, C_UP + 1.0), Mt))                                                 # arms
    for M in (Mn, Mt):
        k = bar_cuts(k, M)
        k = k.cut(tf(box(-0.1, C_LENS + 3.0, -6.6, 6.6, -7.3, 7.3), M))                       # room for the lens modules
    x = E.CAP_X
    k = k.cut(zc(x, 0, b.M3, zt - 1, zt + E.PL_T + 1))
    return k.cut(cq.Workplane("XY").circle(3.2).workplane(offset=-1.6).circle(b.M3).loft().translate((x, 0, zt + E.PL_T + 0.01)))


# ---- ribbons: a strip drawn piece by piece from the camera to the Pi
class Strip:
    """p: point on the centre line, h: heading, n: normal of the strip's face (all unit, chassis frame). Width lies along h x n."""
    def __init__(self, p, h, n, w=RIB_W, t=RIB_T):
        self.p, self.h, self.n = (np.asarray(v, float) for v in (p, h, n))
        self.w, self.t, self.sol, self.len = w, t, None, 0.0

    def _add(self, local):
        M = np.eye(4)
        M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = self.h, np.cross(self.n, self.h), self.n, self.p
        q = tf(local, M)
        self.sol = q if self.sol is None else self.sol.union(q)

    def go(self, L):
        self._add(box(-0.05, L + 0.05, -self.w / 2, self.w / 2, -self.t / 2, self.t / 2))
        self.p = self.p + L * self.h
        self.len += L
        return self

    def to(self, axis, value):                 # straight on until the coordinate `axis` reaches `value`
        L = (value - self.p[axis]) / self.h[axis]
        assert L > -1e-6, (axis, value, self.p, self.h)
        return self.go(L)

    def bend(self, towards, r=RIB_R, deg=90.0):
        """Turn about the width axis towards the unit vector `towards` (+n or -n side), centre-line radius r."""
        s = 1.0 if np.dot(towards, self.n) > 0 else -1.0
        a = np.radians(np.linspace(0, deg, 13))
        ro, ri = r + self.t / 2, r - self.t / 2
        pts = [(ro * math.sin(x), s * (r - ro * math.cos(x))) for x in a] + [(ri * math.sin(x), s * (r - ri * math.cos(x))) for x in a[::-1]]
        prof = cq.Workplane("XZ").polyline(pts).close().extrude(self.w).translate((0, self.w / 2, 0))
        self._add(prof)
        e = math.radians(deg)
        p = self.p + r * math.sin(e) * self.h + s * r * (1 - math.cos(e)) * self.n
        h = math.cos(e) * self.h + s * math.sin(e) * self.n
        n = math.cos(e) * self.n - s * math.sin(e) * self.h
        self.p, self.h, self.n = p, h, n
        self.len += r * e
        return self

    def fold(self, towards):
        """Flat 45 deg fold: the strip leaves at right angles, towards the unit vector `towards` (along the width), face turned over."""
        wdir = np.cross(self.n, self.h)
        s = 1.0 if np.dot(towards, wdir) > 0 else -1.0
        self._add(box(-self.w / 2, self.w / 2, -self.w / 2, self.w / 2, -self.t / 2, self.t / 2))
        self.h, self.n = s * wdir, -self.n
        self.len += self.w
        return self


# ---- what a camera sees
def in_view(M, P):
    """P (n x 3, chassis) inside the camera's field of view?"""
    eye = M[:3, 3] + C_LENS * M[:3, 0]
    v = P - eye
    d = v @ M[:3, 0]
    return (d > 1.0) & (np.abs(v @ M[:3, 1]) <= d * math.tan(math.radians(FOV_H / 2))) & (np.abs(v @ M[:3, 2]) <= d * math.tan(math.radians(FOV_V / 2)))


def eye_of(M):
    return M[:3, 3] + (C_LENS + 0.6) * M[:3, 0]


def ray_grid(M, nh=13, nv=9):
    """Unit directions spread evenly over the field of view."""
    out = []
    for i in range(nv):
        for j in range(nh):
            th = math.tan(math.radians(FOV_H / 2)) * (2 * (j + 0.5) / nh - 1)
            tv = math.tan(math.radians(FOV_V / 2)) * (2 * (i + 0.5) / nv - 1)
            d = M[:3, 0] + th * M[:3, 1] + tv * M[:3, 2]
            out.append(d / np.linalg.norm(d))
    return np.array(out)


def _seg_box(p, q, lo, hi):                  # does the segment p-q pass through the box? (slab test)
    d = q - p
    t0, t1 = 0.0, 1.0
    for k in range(3):
        if abs(d[k]) < 1e-12:
            if p[k] < lo[k] or p[k] > hi[k]:
                return False
        else:
            a, c = (lo[k] - p[k]) / d[k], (hi[k] - p[k]) / d[k]
            t0, t1 = max(t0, min(a, c)), min(t1, max(a, c))
            if t0 > t1:
                return False
    return True


def blocker(p, q, B, r=0.35):
    """First solid of B (boxed dict) that a thin rod from p to q passes through, or None."""
    d = q - p
    L = float(np.linalg.norm(d))
    rod = None
    for n, (sol, lo, hi) in B.items():
        if not _seg_box(p, q, lo - r, hi + r):
            continue
        if rod is None:
            rod = cq.Workplane(obj=cq.Solid.makeCylinder(r, L, cq.Vector(*p), cq.Vector(*(d / L))))
        if b.vol(rod, sol) > 0.02:
            return n
    return None


def frustum_wire(M, floor_z, far=330.0, r=0.5):
    """The view's four corner rays down to the floor (or `far` mm out) and the outline of what they enclose there, as thin rods: for the picture."""
    eye = eye_of(M)
    th, tv = math.tan(math.radians(FOV_H / 2)), math.tan(math.radians(FOV_V / 2))
    ends = []
    for sv, sh in ((-1, -1), (-1, 1), (1, 1), (1, -1)):
        d = M[:3, 0] + sh * th * M[:3, 1] + sv * tv * M[:3, 2]
        d = d / np.linalg.norm(d)
        t = (floor_z + 0.6 - eye[2]) / d[2] if d[2] < -1e-6 else far
        ends.append(eye + min(t, far) * d)
    k = None
    def rod(p, q):
        v = q - p
        L = float(np.linalg.norm(v))
        return cq.Workplane(obj=cq.Solid.makeCylinder(r, L, cq.Vector(*p), cq.Vector(*(v / L))))
    for i, e in enumerate(ends):
        for q in (rod(eye, e), rod(e, ends[(i + 1) % 4])):
            k = q if k is None else k.union(q)
    return k, ends
