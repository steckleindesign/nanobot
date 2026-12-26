"""Simple X330 walker (2026-12-25): rev F main board + Pi Zero 2 W + Camera Module 3 in a plain box, four 3-servo legs built from
ROBOTIS frames: FPX330-S101 holds each hip servo flat against the FRONT or REAR wall (2026-12-26: moved there from the side walls, the robot was 154 mm wide), FPX330-H101 is the hip hinge, FPX330-S102 carries the knee
servo on the hinge. Thigh, shin and foot tip are the rev F rear-leg prints (link, shin, tpu_boot), unchanged. No tray, drawer or claws.
Printed here: pan and lid.   Body frame as rev F: +x front, +y left, z = 0 the underside; the board sits where it sits in rev F, moved 3.4 mm to the right so the rear opening is centred between the rear hip servos.
Run: python simple_x330.py   -> ../../simple_x330/pan.step, lid.step"""
import cadquery as cq, pathlib, math
OUT = pathlib.Path(__file__).resolve().parents[2] / "simple_x330"
def box(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def zc(x, y, r, z0, z1): return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))
def xc(y, z, r, x0, x1): return cq.Workplane("YZ").circle(r).extrude(x1 - x0).translate((x0, y, z))
def yc(x, z, r, y0, y1): return cq.Workplane("XZ").circle(r).extrude(-(y1 - y0)).translate((x, y0, z))
def two(f): return f.union(f.mirror("XZ"))
# ---- rev F board (hardware/rev_f): board point (u, v) -> x = -5.5 - v, y = 36 - u; top at z 7.6 on 4 mm posts ----
SHIFT = -3.4                                         # the board's shift in y against rev F
BC, BH = (-33.5, SHIFT), (24.5, 32.5)                # board centre, hole half spacing
SLOT = (-21.0 + SHIFT, 27.8 + SHIFT, 4.6, 13.8)      # rear opening y0, y1, z0, z1: XT30, USB-C power, legs switch, USB-C MCU (rev F's, shifted): -24.4..24.4
PLUGX = (-17.25, -48.85)                             # leg plugs J11/J12 and J13/J14 leave the board's side edges (y = SHIFT +- 36.5) at these x
# ---- body ----
XR, XF = -66.0, 4.9                                  # rear and front outer faces (inner: -63.6, 2.5; the rear S101 screw heads end 0.5 mm behind the board)
WALL, SIDE, FLT = 2.4, 2.0, 2.0                      # end walls (they carry the hip servos), side walls, floor
YA = 50.0                                            # hip axes at y = +-YA: the rear servos' tails end 1.1 mm outside the rear opening
BYO = YA + 9.5; BYI = BYO - SIDE                     # outer half width = the servos' shaft ends (flush with the body's sides); inner
ZP, LID = 32.0, 2.0                                  # pan height, lid thickness
XC = (XR + XF) / 2
# ---- legs (bought parts) ----
ZS = 17.5                                            # centre height of the hip servos = hinge centre = knee axis
XA = (XF + 3.0 + 10.0, XR - 3.0 - 10.0)              # hip axes: front, rear: wall + S101 plate (3) + half the servo's width
S101_Y = YA - 7.5                                    # |y| of the S101 plates' centres (the servo's middle); each servo lies across the body, shaft end outside
S101_HOLES = [(a, b) for a in (-10.5, 10.5) for b in (-9.0, 9.0)] + [(a, b) for a in (-7.5, 7.5) for b in (-6.0, 6.0)]   # (along the servo = across the body, up): 2.05 mm holes of the plate
L1 = 17.0 + 3.0 + 24.5                               # hip axis -> knee axis: hinge (14 + 3) + S102 plate + servo tail to shaft
# ---- camera: Camera Module 3, 25 x 24 board, holes 21 x 12.5, mounted connector edge UP on the front wall ----
CAM_Z, CAM_STAND = 22.0, 4.0                         # lens centre height; standoff length (connector on the back is 2.75)
CAM_HOLES = [(sy * 10.5, CAM_Z - dz) for sy in (1, -1) for dz in (0.1, 12.6)]
LIDX = ((XF - WALL - 3.5, 20.6), (XR + WALL + 3.5, 20.6))   # lid screws: front pair, rear pair (x, |y|)

def nutboss(x, y, sgn, z0):                          # M3 from above into a nut that slides in from the body's inside (sgn = direction towards the inside, along x)
    b = box(x - 3.5, x + 3.5, y - 4.6, y + 4.6, z0, ZP)
    b = b.cut(zc(x, y, 1.7, ZP - 12.0, ZP + 1))
    x0, x1 = sorted((x - sgn * 3.2, x + sgn * 4.0))
    return b.cut(box(x0, x1, y - 2.9, y + 2.9, ZP - 7.4, ZP - 4.6))

def pan():
    p = box(XR, XF, -BYO, BYO, 0, ZP).edges("|Z").fillet(3.0).cut(box(XR + WALL, XF - WALL, -BYI, BYI, FLT, ZP + 1))
    for sx in (1, -1):                               # board posts, M2.5 from below, nut on the board
        for sy in (1, -1):
            x, y = BC[0] + sx * BH[0], BC[1] + sy * BH[1]
            p = p.union(zc(x, y, 3.5, FLT - 0.1, 6.0)).cut(zc(x, y, 1.45, -1, 7.0)).cut(zc(x, y, 2.7, -0.01, FLT - 0.4 + 0.4))
    for (x, y), sgn, z0 in ((LIDX[0], -1, FLT - 0.1), (LIDX[1], 1, 20.0)):
        for sy in (1, -1):
            p = p.union(nutboss(x, sy * y, sgn, z0))
    for x0, x1 in ((XF - WALL - 1, XF + 1), (XR - 1, XR + WALL + 1)):   # hip servo plates on the end walls: M2 x 6 from inside, nut in the plate's pocket
        for a, b in S101_HOLES:
            p = p.cut(two(xc(S101_Y + a, ZS + b, 1.2, x0, x1)))
    for y, z in CAM_HOLES:                           # camera: standoffs outside, M2 x 10 from the front, nut inside
        p = p.union(xc(y, z, 2.8, XF - 0.1, XF + CAM_STAND)).cut(xc(y, z, 1.2, XF - WALL - 1, XF + CAM_STAND + 1))
    p = p.cut(box(XF - WALL - 1, XF + 1, -9.0, 9.0, ZP - 1.6, ZP + 1))                       # camera ribbon passes over the front wall, under the lid
    return p.cut(box(XR - 1, XR + WALL + 1, *SLOT).edges("|X").fillet(2.0))

def lid():
    f = box(XR, XF, -BYO, BYO, ZP, ZP + LID).edges("|Z").fillet(3.0)
    lip = box(XR + WALL + 0.25, XF - WALL - 0.25, -BYI + 0.25, BYI - 0.25, ZP - 2.5, ZP + 0.1).cut(box(XR + WALL + 2.05, XF - WALL - 2.05, -BYI + 2.05, BYI - 2.05, ZP - 3, ZP + 1))
    for (x, y) in LIDX:                              # lip gives way at the screw bosses and at the ribbon
        lip = lip.cut(two(box(x - 4.0, x + 4.0, y - 5.1, y + 5.1, ZP - 3, ZP + 1)))
    lip = lip.cut(box(XF - WALL - 3, XF, -9.5, 9.5, ZP - 3, ZP + 1))
    f = f.union(lip)
    for (x, y) in LIDX: f = f.cut(two(zc(x, y, 1.7, ZP - 1, ZP + LID + 1)))
    for x0, x1 in ((XF - WALL - 8.5, XF - WALL - 2.5), (XR + WALL + 2.5, XR + WALL + 8.5)):
        f = f.cut(two(box(x0, x1, YA - 15.5, YA - 2.5, ZP - 3, ZP + LID + 1).edges("|Z").fillet(1.5)))                  # each leg's lead comes up here, beside its hip servo's sockets
    for k in range(5): f = f.cut(box(-34.0, -9.0, SHIFT - 21.5 + 10 * k, SHIFT - 18.5 + 10 * k, ZP - 1, ZP + LID + 1).edges("|Z").fillet(1.4))   # air over the Pi
    return f

if __name__ == "__main__":
    for n, s in (("pan", pan()), ("lid", lid())):
        cq.exporters.export(s, str(OUT / (n + ".step"))); b = s.val().BoundingBox()
        print(n, "solids", s.solids().size(), "valid", s.val().isValid(), [round(v, 1) for v in (b.xlen, b.ylen, b.zlen)], "%.1f cm3, %.1f g nylon" % (s.val().Volume() / 1000, s.val().Volume() / 1000 * 1.01))
