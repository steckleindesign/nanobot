"""Wedge-handled tools for the base_mg92b claw (2026-12-24). Imported by the design script; importing builds nothing.
A copy of this file lives in each MG92B set's script folder that uses it, so the sets do not depend on each other.

Everything here is in the claw SHIN frame of base_mg92b (ankle axis at the origin, stick along -z, x outward, finger on -x,
finger pivot at (PX, PZ), thumb pad face at x = XM, jaws -JW .. +JW in y, finger's root plate on +y).

The handle is the space between the thumb pad and the finger pad with the finger held open at PHG degrees:
  wedge   between the two pad faces (thicker towards the toe);
  horn    the part of a 14.3 mm disc round the finger pivot that lies over the finger's top edge. That edge is an arc of
          15.5 mm round the same pivot, so the finger can turn under the horn freely, and a pull DOWN on the tool is taken
          by the finger's edge as a load through its pivot (no torque on the claw servo);
  top     1.0 mm under the claw servo's head: takes a push UP;
  lip     over the top of the thumb's rubber pad;
  tab     beside the thumb on the -y side: the tool cannot go through the jaws towards +y. Towards -y only the grip holds.
The arm leaves the jaws on the -y side (the side without the finger's root plate)."""
import math
import cadquery as cq
import base_mg92b as bm
from base_mg92b import box, zc, ext

PHG = 20.0                           # finger opening that holds a handle
RH = 14.3                            # horn radius (finger's top edge is RA = 15.5; 1.2 clear so the claw can swing off sideways about the hip)
ZT_H, ZB_H = bm.HZ0 - 1.0, -62.0    # handle top (under the head) and bottom
Y0_H, Y1_H = -12.5, 4.0            # handle from .. to in y
ARM_T = 6.0                          # arm thickness; the arm is the handle's lowest 6 mm continued sideways
ZARM = ZB_H + ARM_T                  # arm's top face
CONE, TAN, SLK, CT = 8.0, math.tan(math.radians(10.0)), 0.15, 7.0   # taper height, half angle 10 deg, seated clearance a side, half width at the mouth
MAG_R, MAG_T = 3.0, 2.0              # 6 x 2 mm disc magnet; pockets 6.2 x 2.3
ZSTRIP = -67.3                       # underside of the working strip: 0.7 above the sole plane

def fline(z):
    """x of the finger's pad face at height z with the finger open PHG."""
    a, dx0 = math.radians(PHG), bm.XM - bm.PX
    p0x, p0z = bm.PX + dx0 * math.cos(a), bm.PZ - dx0 * math.sin(a)
    return p0x - (p0z - z) / math.cos(a) * math.sin(a)

def handle(y0=Y0_H, y1=Y1_H, zb=ZB_H, tab=-1, horn=True, zt=ZT_H):
    """horn=False and zt=-44 give the low handle (wedge only, no horn, no lip): needed where the claw crosses the handle sideways with its finger's
    root plate leading (the side holsters); that plate sweeps everything above z = -42.6.
    tab = -1: stop tab beside the thumb's -y face (y0 must be below -JW - 0.4); +1: beside its +y face (y1 above JW + 0.4); 0: none."""
    w = ext([(bm.XM, zt), (bm.XM, zb), (fline(zb), zb), (fline(zt), zt)], y0, y1)
    a0 = -math.degrees(math.acos((bm.XM - bm.PX) / RH))
    hp = [(bm.XM, ZT_H)] + bm.arcpts(bm.PX, bm.PZ, RH, a0, -112.0, 14)
    hp.append((hp[-1][0], ZT_H))
    h = w.union(ext(hp, y0, y1)) if horn else w
    if zt > bm.ZPT + 1.0:
        h = h.union(box(bm.XM - 0.1, bm.XFJ - 0.3, y0, y1, bm.ZPT + 0.4, zt))
    if tab < 0:
        h = h.union(box(bm.XM - 0.1, 2.0, y0, -bm.JW - 0.4, zb, min(-40.0, zt)))
    if tab > 0:
        h = h.union(box(bm.XM - 0.1, 2.0, bm.JW + 0.4, y1, zb, min(-40.0, zt)))
    return h

def frust(h0, h1, z0, z1, x, y):     # square frustum, half widths h0 at z0, h1 at z1
    return cq.Workplane("XY").workplane(offset=z0).rect(2 * h0, 2 * h0).workplane(offset=z1 - z0).rect(2 * h1, 2 * h1).loft().translate((x, y, 0))

def taper(x, y, z0=ZARM):            # on the arm's top face, magnet pocket in its tip
    return frust(CT, CT - CONE * TAN, z0, z0 + CONE, x, y).cut(zc(x, y, MAG_R + 0.1, z0 + CONE - MAG_T - 0.3, z0 + CONE + 1))

def socket_cut(x, y, z0=ZARM):       # what a dock loses: the taper with clearance and lead-in, and a magnet pocket above it
    return frust(CT + SLK + TAN, CT + SLK - (CONE + 0.5) * TAN, z0 - 1.0, z0 + CONE + 0.5, x, y).union(zc(x, y, MAG_R + 0.1, z0 + CONE, z0 + CONE + 0.5 + MAG_T + 0.4))

SOCK_H = CONE + 0.5 + MAG_T + 0.4 + 1.6   # height of a socket block above its mouth
SOCK_W = CT + SLK + TAN + 2.4             # its half width

def hexy(x, z, af, y0, y1):          # hexagonal prism along y, two flats facing +-z
    r = af / math.sqrt(3.0)
    return ext([(x + r * math.cos(math.radians(60 * k)), z + r * math.sin(math.radians(60 * k))) for k in range(6)], y0, y1)

def plate(pts, z0, z1):
    return cq.Workplane("XY").polyline([tuple(map(float, p)) for p in pts]).close().extrude(z1 - z0).translate((0, 0, z0))
