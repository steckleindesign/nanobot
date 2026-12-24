"""Print set "side_holsters_lx16a" (2026-12-23): every printed part of the tool-belt robot for the Hiwonder LX-16A.
Geometry only; the checks, the export and the picture are in side_holsters_lx16a.py.

Built on the concept scripts (read-only): r4_side_holsters -> stack_leg_toolfoot -> sprawl_stacked_knee -> chassis_concept.
Kinematics, the curved plug, the tool head and the basket are taken from them unchanged. Everything else is redrawn here.

ASSUMED, as in every concept (named parameters, change them when a servo is on the desk):
  LX-16A case height HC, shaft offset OFF, disc gap / thickness / radius HG, HT, HR (chassis_concept.py), and below:
  DISC_PCD_R, CASE_* (every screw hole in a servo case or disc), SOCKET_END (where the lead sockets are).
Frames as the concepts. Leg: x outward, y across, z up, hip axis = z axis, z = 0 = underside of the hip servo.
Shin (= tool) frame: ankle axis at the origin, shin along -z, x outward in the drawn pose. Chassis: X forward, Y left."""
import sys, os, math
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
VAR = os.path.join(HERE, "..", "..", "..", "variants_2026-12-22")
sys.path.insert(0, os.path.join(VAR, "r4_side_holsters"))
import r4_side_holsters as rsh       # the concept; importing builds nothing
tf3, sk, cc, lc, lg, r4 = rsh.tf3, rsh.sk, rsh.cc, rsh.lc, rsh.lg, rsh.r4
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, dovetail_x, Rz, Tr, M_thigh, M_shin, mv, tf, vol, bb, boxed, hits, hull_plate,
                                 XK, KZ, FEM, PY0, PY1, NECK, BAR0, BAR1, TAPER, COL, XH, YH, XE, XO, XI, NX, YW, YB, YG, YIN, ZF0, FLR, DZ0, DZ1,
                                 BZ, B2Z, PILLAR, SPLAY, POSTS, TOPSCREWS, TAILX, PW, ZW, XW0, XW1, WEB, U0, UE,
                                 HC, OFF, L, W, HY, HG, HR, c, T, ARM0, ZT0, ZT1, ZB0, ZB1, RAIL_D, RAIL_F)
from r4_side_holsters import (MZ, LE, PLUG, CL, SQ, PTOP, STACK, NK, TIB, G0, G1, GAP, FLOOR, A0, PSI0, TH_D, LOOPS, TIP, relief, curved, head, seat,
                              dock_pose, revolve_leg, in_plane, basket, basket_ml, slab, WALL, BZ0, BZR)
wedge_y, prism_z = tf3.wedge_y, tf3.prism_z
RZ0, RZ1, RISER, POGO0, POGO1, SLV1, GROOVE = tf3.RZ0, tf3.RZ1, tf3.RISER, tf3.POGO0, tf3.POGO1, tf3.SLV1, tf3.GROOVE

# ---- fasteners (house rules: clearance holes and captive nuts, nothing threads into plastic) ----
M2, M25, M3 = 1.2, 1.45, 1.7         # clearance hole RADII: 2.4 / 2.9 / 3.4 mm holes
M2_NUT_AF, M2_NUT_T = 4.3, 1.7       # hex pocket for an M2 nut (4.0 across flats, 1.6 thick)
M3_NUT_W, M3_NUT_H = 5.8, 2.7        # slot for an M3 nut (5.5 across flats, 2.4 thick)
M2_HEAD_R, M2_HEAD_H = 1.9, 1.6      # pan head
# ---- ASSUMED servo details (LX-16A; nothing here is measured) ----
DISC_PCD_R = 7.0                     # ASSUMED: four screws per disc on a 14 mm circle
CASE_KNEE = (XK - 18.0, XK - 30.0)   # ASSUMED: case screws of the knee servo, through the cradle walls (leg x)
CASE_FOOT = (FEM - 17.0, FEM - 29.0) # ASSUMED: case screws of the foot servo, through the thigh plates (thigh u)
CASE_HIP_WALL = (8.0, 24.0)          # ASSUMED: case screws of the hip servo through the tub's END wall (heights), at y = YIN + 12
CASE_HIP_FLOOR = (YIN + 8.0, YIN + 18.0)   # ASSUMED: case screws of the hip servo from under the pocket floor (chassis y)
# ---- the latch that releases: a pivoted hook (rocker) in the socket's inner wall ----
WX = -12.0                           # outer face of the thickened inner wall of the socket (was -SQ = -8.5)
WZ1 = 16.0                           # the thick wall ends this far above the mouth
CX = -(PLUG / 2 + CL)                # cavity face of that wall
PX, PZ = -8.3, MZ + 5.5              # pivot: an M2 x 12 screw across the wall
RY = 2.5                             # rocker half width; the window is 0.3 wider each side
RH = 2.85                            # hub radius (keeps 0.3 off the plug at every angle)
XIN = CX - 0.3                       # inner face of the hook arm: relieved, so a side load on the plug bears on the wall
TIPX, TIPZ = -3.9, MZ + 11.8         # tooth tip, top corner
LOCK = 28.0                          # catch face, degrees from square to the plug axis (a face at 35 would be neutral)
PROUD = 1.75                         # pad proud of the wall face. Was 1.5 (2026-12-24): the hook then opened 18 deg at home and no longer released with the
                                     # socket 0.8 mm off the cam. 1.75 opens it about 21 deg at home, which is as far as it can go before it touches the seated plug
BOSSX = WX - 0.9                     # band boss on the hook arm
BAND_Z = (MZ + 10.5, MZ + 12.7)      # groove for the closing band (O-ring 18 x 2)
TH_MAX = 26.0                        # the window lets the rocker open this far
GAPZ = 0.3                           # tool hard up in the socket: catch face to notch ceiling
XREC = -7.3                          # floor of the recess behind the pad
CAMX = WX - 0.15                     # holster cam face in the docked socket's frame
RAMPH = 1.85                         # depth of the cam's lead ramp (pad proud + 0.1; the pad's side edges are chamfered 0.7)
BUMP = 1.0                           # detent bump on the outer rail: rails spread BUMP - 2 * GAP as the neck passes
XI0, XI1, XO1 = -14.4, -10.8, 13.6   # inner rail body, its face to the tool; outer rail's far face
BP0, BP1 = 9.9, 13.4                 # holster back plate (docked leg's y)
# ---- gripper (micro servo MG92B, measured by the owner; ASSUMED: horn arm 7.0 above the case top) ----
GX, GZ = 25.0, -TIB + 30.0           # finger pivot = servo shaft, shin frame
SX0 = 19.0                           # servo face nearest the shin
HORN = dict(hub_r=3.5, root=6.0, tip=3.5, length=16.5, arm_t=2.0, hub_t=5.0, proud=0.5, c=0.2)   # owner's measurements, femur_plate rev D fit
ARM_Y0 = lg.mH / 2 + 7.0             # horn arm's near face (ASSUMED 7.0 above the case top)
CLIP_Y = (ARM_Y0 - 0.15 - 2.0, ARM_Y0 - 0.15)        # clamp plate behind the horn arm
FING_Y = (ARM_Y0 - 0.15, ARM_Y0 - 0.15 + 4.05)       # finger plate: 2.15 pocket for the arm, 1.9 over it
FSCREW = ((5.6, -9.0), (-5.6, -9.0)) # two M2 that clamp finger and clip round the horn arm (from the pivot)
# ---- holster mount ----
WSCREW = (-33.0, -9.0)               # two M3 per side, from above into nuts in the tub's bosses
WIN_R = (-27.0, -15.0)               # rear connector window between the bosses (the hook hangs in it)
SLOT_X = (58.5, 69.5)                # lead slot in the deck over each hip pair

def hexp_y(x, z, af, y0, y1):        # hex pocket along y
    return cq.Workplane("XZ").polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0)).translate((x, y0, z))

def hexp_z(x, y, af, z0, z1):
    return cq.Workplane("XY").polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).translate((x, y, z0))

def csk_z(x, y, ztop, r=M3, rh=3.2, d=1.6):          # countersink from a top face
    return cq.Workplane("XY").circle(rh).workplane(offset=-d).circle(r).loft().translate((x, y, ztop + 0.01))

def disc_holes_y(p, x, z, y0, y1):   # shaft access and four disc screws, along y
    p = p.cut(yc(x, z, 4.0, y0, y1))
    for j in range(4):
        a = math.radians(45 + 90 * j)
        p = p.cut(yc(x + DISC_PCD_R * math.cos(a), z + DISC_PCD_R * math.sin(a), M2, y0, y1))
    return p

def disc_xy():
    return [(DISC_PCD_R * math.cos(math.radians(45 + 90 * j)), DISC_PCD_R * math.sin(math.radians(45 + 90 * j))) for j in range(4)]

# ================================================================ leg: hip bracket, thigh (stock shapes, real holes)
def coxa():                          # leg frame
    plat = rbox(TAILX, XK + OFF, -PW, PW, ZT0, ZT1, 3.0)
    bot = zc(0, 0, 12.0, ZB0, ZB1).union(box(0, XW1, -WEB, WEB, ZB0, ZB1))
    web = box(XW0, XW1, -WEB, WEB, ZB0, ZT0)
    p = plat.union(bot).union(web)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (HY + c), sy * PW))
        p = p.union(box(TAILX, XK - 11.0, y0, y1, ZT1, ZW))
    p = p.union(box(TAILX, TAILX + 3.0, -PW, PW, ZT1, ZW))
    p = p.cut(box(TAILX - 1, TAILX + 4, -6, 6, KZ - 3.0, ZW + 1))          # lead slot: knee servo's two leads leave here
    for z0, z1 in ((ZT0 - 1, ZT1 + 1), (ZB0 - 1, ZB1 + 1)):
        p = p.cut(zc(0, 0, 4.0, z0, z1))
        for x, y in disc_xy():
            p = p.cut(zc(x, y, M2, z0, z1))
    for x, y in disc_xy():                                                 # top disc screws: flat heads, flush under the knee servo
        p = p.cut(csk_z(x, y, ZT1, M2, 2.1, 1.0))
    for x in CASE_KNEE:
        p = p.cut(yc(x, KZ, M2, -PW - 1, PW + 1))
    return p

def link():                          # thigh frame
    k = box(U0, U0 + 3.2, -PY1, PY1, -3.0, W / 2)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        k = k.union(hull_plate([(UE, -7.0), (UE, 7.0)], 0, 0, 11.0, y0, y1))
        p0, p1 = sorted((sy * (HY + c), sy * PY0))
        k = k.union(box(U0, UE, p0, p1, -7.0, 7.0))
    k = disc_holes_y(k, 0, 0, -PY1 - 1, PY1 + 1)
    for u in CASE_FOOT:
        k = k.cut(yc(u, 0, M2, -PY1 - 1, -HY)).cut(yc(u, 0, M2, HY, PY1 + 1))
    k = k.cut(box(U0 - 1, U0 + 4.2, -3.5, 3.5, W / 2 - 4.5, W / 2 + 1))      # lead saddle in the cross bar
    for sy in (1.0, -1.0):                                                 # two slots for a cable tie over the saddle
        y0, y1 = sorted((sy * 5.0, sy * 6.6))
        k = k.cut(box(U0 - 1, U0 + 4.2, y0, y1, 5.5, 8.5))
    return k

# ================================================================ shin with the socket and the rocker window
def shin():                          # shin frame
    s = box(-NECK, NECK, -PY1, PY1, -BAR1, -BAR0)
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, 11.0, y0, y1)).union(box(-NECK, NECK, y0, y1, -BAR1, 0))
    cz1 = -BAR1 - TAPER
    vee = cq.Workplane("XY").workplane(offset=cz1).rect(2 * COL, 2 * COL).workplane(offset=-BAR1 - cz1).rect(2 * NECK, 2 * PY1).loft()
    win = cq.Workplane("YZ").polyline([(-15.0, -BAR1 - 1.0), (15.0, -BAR1 - 1.0), (0.0, -29.0)]).close().extrude(2 * COL + 4).translate((-COL - 2, 0, 0))
    s = s.union(vee.cut(win)).union(box(-COL, COL, -COL, COL, SLV1 + 2.0, cz1))
    taper = cq.Workplane("XY").workplane(offset=SLV1).rect(2 * SQ, 2 * SQ).workplane(offset=3.5).rect(2 * COL, 2 * COL).loft()
    s = s.union(taper).union(rbox(-SQ, SQ, -SQ, SQ, MZ, SLV1, 1.5))
    thick = box(WX, -SQ + 1.6, -SQ, SQ, MZ, MZ + WZ1)                      # thickened inner wall: carries the pivot
    thick = thick.cut(wedge_y([(WX - 0.1, MZ + WZ1 - 3.5), (-SQ, MZ + WZ1 + 0.1), (WX - 0.1, MZ + WZ1 + 0.1)], -SQ - 1, SQ + 1))   # 45 deg top
    for sy in (1.0, -1.0):
        thick = thick.cut(prism_z([(WX - 0.1, sy * (SQ - 1.2)), (WX + 1.2, sy * (SQ + 0.1)), (WX - 0.1, sy * (SQ + 0.1))], MZ - 1, MZ + WZ1 + 1))
    s = s.union(thick)
    s = s.union(box(COL - 1.5, RISER, -7.0, 7.0, RZ0, RZ1))                # riser under the rail
    s = disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)
    zl = (RZ0 + RZ1) / 2                                                   # rail lock: M3 through the rail, nut slot open to the side
    s = s.cut(xc(0, zl, M3, -2, RISER + 1)).cut(box(1.5, 1.5 + M3_NUT_H, -M3_NUT_W / 2, 13.0, zl - M3_NUT_W / 2, zl + M3_NUT_W / 2))
    s = s.cut(prism_z(tf3.plug_outline(CL), MZ - 1, MZ + LE))              # the socket ...
    fill = prism_z(tf3.plug_outline(CL + 0.05), MZ, MZ + LE - 0.01).intersect(box(0, 9, -9, 9, MZ, MZ + LE)).cut(curved(CL, MZ + LE))
    s = s.union(fill)                                                      # ... its outer wall curved on the thigh's radius (concept)
    s = s.cut(box(-1.95, 1.95, -4.7, 4.7, POGO0 - 0.1, POGO1))             # pogo connector pocket
    gx, gw = GROOVE
    s = s.cut(box(-SQ - 1, gx, -gw, gw, POGO0 + 2.0, -29.0))               # lead groove in the inner face
    s = s.cut(box(gx - 0.2, -1.9, -gw, gw, POGO0 + 2.0, POGO1 - 0.5))
    m = cq.Workplane("XY").workplane(offset=MZ - 0.01).rect(12.3, 12.3).workplane(offset=1.0).rect(10.3, 10.3).loft()       # 1 mm chamfer round the mouth
    s = s.cut(m)
    # --- rocker window, pivot, stops, band groove
    w = RY + 0.3
    s = s.cut(box(WX - 1, CX + 0.2, -w, w, MZ + 2.3, MZ + 14.0))           # through window: hub and hook arm
    s = s.cut(box(WX - 1, XREC, -w, w, MZ - 1, MZ + 2.4))                  # recess behind the pad (2.15 mm of wall left)
    s = s.cut(box(WX - 1, -8.8, -4.4, 4.4, MZ + 8.6, MZ + 14.0))          # pockets for the stop ears: their floor is the shut stop
    s = s.cut(yc(PX, PZ, M2, -SQ - 1, SQ + 1))                             # pivot screw M2 x 12: head recess one side, nut pocket the other
    s = s.cut(yc(PX, PZ, 2.1, -SQ - 1, -5.6)).cut(hexp_y(PX, PZ, M2_NUT_AF, 4.9, SQ + 1))
    ring = box(WX - 2, SQ + 1, -SQ - 1, SQ + 1, *BAND_Z).cut(box(WX + 0.6, SQ - 1.4, -SQ + 1.4, SQ - 1.4, BAND_Z[0] - 1, BAND_Z[1] + 1))
    return s.cut(ring)

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return dovetail_x(RISER, 0, RZ0, RZ1).cut(xc(0, zl, M3, RISER - 1, RISER + RAIL_D + 1))

TOOTH = [(XIN - 0.05, MZ + 9.0), (TIPX, MZ + 10.9), (TIPX, TIPZ), (XIN - 0.05, TIPZ + (TIPX - XIN) * math.tan(math.radians(LOCK)))]
PAD = [(-9.6, MZ + 0.4), (WX - 0.2, MZ + 0.4), (WX - PROUD, MZ + 1.3), (WX - PROUD, MZ + 2.0), (WX + 0.3, MZ + 4.4), (WX + 0.3, PZ), (-9.6, PZ)]

def rocker(theta=0.0):
    """The latch hook, shin frame. theta = degrees open (hook arm swung outward, pad pressed in). One print, same for all legs."""
    r = yc(PX, PZ, RH, -RY, RY).union(box(-9.0, XIN, -RY, RY, PZ, MZ + 12.9)).union(wedge_y(TOOTH, -RY, RY))
    r = r.union(box(BOSSX, -8.9, -RY, RY, MZ + 10.3, MZ + 12.9))            # band boss
    r = r.union(box(-10.2, -8.9, -4.0, 4.0, MZ + 10.6, MZ + 12.9))          # stop ears
    r = r.union(wedge_y(PAD, -RY, RY))
    for sy in (1.0, -1.0):                                                 # the pad's side edges ride up the cam's ramp
        r = r.cut(prism_z([(WX - PROUD - 0.1, sy * (RY + 0.1)), (WX - PROUD - 0.1, sy * (RY - 0.7)), (WX - PROUD + 0.7, sy * (RY + 0.1))], MZ, MZ + 3.0))
    r = r.cut(box(BOSSX - 0.1, BOSSX + 0.5, -RY - 1, RY + 1, BAND_Z[0] + 0.05, BAND_Z[1] - 0.05))    # the band sits in this notch
    r = r.cut(yc(PX, PZ, M2, -RY - 1, RY + 1))
    return r.rotate((PX, 0, PZ), (PX, 1, PZ), -theta) if theta else r

def tip_clear(theta, dx=0.0):        # tooth tip to the plug's face at this opening (positive = out of the plug)
    a = math.radians(theta)
    x = PX + (TIPX - PX) * math.cos(a) - (TIPZ - PZ) * math.sin(a)
    return -PLUG / 2 - x + dx

def pin():                           # bought: M2 x 12 pan head + nut, the rocker's pivot
    return yc(PX, PZ, 1.0, -5.6, 6.4).union(yc(PX, PZ, M2_HEAD_R, -5.6 - M2_HEAD_H, -5.6)).union(hexp_y(PX, PZ, 4.0, 4.9, 6.5))

def band():                          # bought: O-ring 18 x 2 round the socket, closes the hook. Drawn square.
    z0, z1 = BAND_Z[0] + 0.1, BAND_Z[1] - 0.1
    return box(BOSSX - 1.5, SQ + 0.6, -SQ - 0.6, SQ + 0.6, z0, z1).cut(box(BOSSX + 0.5, SQ - 1.4, -SQ + 1.4, SQ - 1.4, z0 - 1, z1 + 1))

def pogo():
    return tf3.pogo()

# ================================================================ plug and tools
def notch_z(x):                      # ceiling of the plug's notch: parallel to the catch face, GAPZ above it
    return TIPZ + (TIPX - x) * math.tan(math.radians(LOCK)) + GAPZ

def plug(powered=False):
    p = curved(0.0, PTOP)
    t, ch, k = PTOP, 1.2, 3.0
    for y0, y1 in ((-6.0, -3.2), (3.2, 6.0)):                              # lead-in on the latch side, but not over the notch
        p = p.cut(wedge_y([(-5.1, t - k), (-5 + ch, t + 0.01), (-5.1, t + 0.01)], y0, y1))
    xt = 5 - relief(LE)
    p = p.cut(wedge_y([(xt + 0.6, t - k), (xt - 0.8, t + 0.01), (xt + 0.6, t + 0.01)], -6, 6))
    for s_ in (1, -1):
        p = p.cut(cq.Workplane("YZ").polyline([(s_ * 5.1, t - k), (s_ * (5 - ch), t + 0.01), (s_ * 5.1, t + 0.01)]).close().extrude(14).translate((-7, 0, 0)))
    p = p.cut(wedge_y([(-5.1, MZ + 8.3), (-3.45, MZ + 8.3), (-3.45, notch_z(-3.45)), (-5.1, notch_z(-5.1))], -2.9, 2.9))
    if powered:
        p = p.cut(box(-1.7, 1.7, -3.4, 3.4, PTOP - 1.2, PTOP + 1)).cut(box(-0.9, 0.9, -2.2, 2.2, G1 + 0.8, PTOP))
    return p

tf3.plug, tf3.collar = plug, head    # the round-3 walking tip now builds on this plug

def t_walk():
    return tf3.t_walk()

# ---- the two swapped leg tools of the 2026-12-24 tool set (both are their own mirror image, so either front leg can carry them) ----
MPADT, MPT = 4.0, 2.5                # leg mop: pad (bought, ASSUMED 4 mm pressed) and plate; the pad's underside is where the walking tip's is
MPX, MPY = 16.0, 15.0                # ... half size of the plate
DREACH, DPT, DPW = 20.0, 3.0, 8.0    # duster: reaches this far beyond the walking tip; paddle thickness and half width (the holster's back plate is 9.9 from the plug's centre)

def t_mop():                         # mop_leg: plug and head, a peg, a pad plate. The leg stands on it like on a foot
    z0 = -TIB + MPADT
    return plug().union(head()).union(zc(0, 0, 5.5, z0 + MPT - 0.1, MZ - STACK + 0.1)).union(rbox(-MPX, MPX, -MPY, MPY, z0, z0 + MPT, 3.0))

def mpad():                          # bought, soft: microfibre pad on hook-and-loop
    return box(-MPX, MPX, -MPY, MPY, -TIB, -TIB + MPADT - 0.05)

def t_duster():                      # duster: plug and head, a paddle with two slots that a strip of microfibre cloth is threaded through
    z0 = -TIB - DREACH
    h = plug().union(head()).union(box(-DPT / 2, DPT / 2, -DPW, DPW, z0, MZ - STACK + 0.1)).union(rbox(-5.0, 5.0, -DPW, DPW, MZ - STACK - 6.0, MZ - STACK + 0.1, 1.5))
    for z in (z0 + 4.0, z0 + 11.0):
        h = h.cut(box(-DPT, DPT, -5.0, 5.0, z, z + 2.5))
    return h

def cloth():                         # bought, soft: the cloth strip wrapped round the paddle's end (2 mm each side)
    z0 = -TIB - DREACH
    return box(-DPT / 2 - 2.0, DPT / 2 + 2.0, -DPW - 1.5, DPW + 1.5, z0 - 2.0, z0 + 18.0).cut(box(-DPT / 2 - 0.05, DPT / 2 + 0.05, -DPW - 0.05, DPW + 0.05, z0 - 0.05, z0 + 19.0))

# ================================================================ gripper: body, finger, clamp plate (left hand; right = mirror in y)
def t_grip():
    zp = GZ
    ye = lg.mH / 2 - lg.mED - lg.mET - 0.3
    g = plug(True).union(head()).union(box(9.0, SX0 - 0.3, -SQ, ye, G1, MZ))                      # arm at collar height: the holster's outer rail passes under it
    for y0, y1 in ((-SQ, -6.0), (ye - 2.5, ye)):
        g = g.union(wedge_y([(10.6, MZ - 0.1), (SX0 - 0.4, MZ - 0.1), (SX0 - 0.4, MZ + 7.0)], y0, y1))
    g = g.union(zc(0, 0, 5.5, -TIB + 6.0, MZ - STACK + 0.1))
    ztop, zlow = zp + lg.mL - lg.mOFF + lg.mEO + 1.0, zp - lg.mOFF - lg.mEO - 1.0
    g = g.union(box(16.2, SX0 - 0.3, -SQ, ye, zlow, ztop))                                         # spine against the servo's side
    zm = zp - lg.mOFF + lg.mL / 2
    for z0, z1, zh in ((zlow, zp - lg.mOFF - 0.3, zm - lg.mHOLE / 2), (zp + lg.mL - lg.mOFF + 0.3, ztop, zm + lg.mHOLE / 2)):
        g = g.union(box(16.2, SX0 + lg.mW, 2.5, ye, z0, z1))                                       # ear tab: M2 from the ear side, nut pocket behind
        g = g.cut(yc(GX, zh, M2, 1.5, ye + 1)).cut(hexp_y(GX, zh, M2_NUT_AF, 2.49, 2.5 + M2_NUT_T))
    g = g.cut(box(-0.9, 0.9, -2.2, 2.2, G1 + 0.8, MZ + 0.01)).cut(box(0, 16.3, -1.7, 1.7, G1 + 0.8, MZ + 0.01))                                        # lead channel: plug pads -> collar -> arm -> spine
    g = g.cut(box(16.2 - 0.01, SX0, -1.7, 1.7, MZ - 3.0, MZ + 0.01).intersect(box(16.2, SX0, -9, 9, G1 + 0.8, MZ + 1)))
    hk = box(13.4, 16.25, -SQ, -6.9, zp + 3.0, zp + 13.0).union(box(13.4, 14.6, -SQ, -3.4, zp + 3.0, zp + 13.0))   # lead hook on the spine
    return g.union(hk)

def horn_outline(cl):                # owner's single-arm horn, arm pointing down from the pivot; x, z offsets
    h = HORN
    r2 = h["tip"] / 2 + cl
    P = [(-h["root"] / 2 - cl, 1.5), (h["root"] / 2 + cl, 1.5)]
    P += [(r2 * math.cos(t), -(h["length"] + cl - r2) + r2 * math.sin(t)) for t in np.linspace(math.pi, 2 * math.pi, 24)]
    P = np.array(P)
    return [tuple(map(float, P[i])) for i in ConvexHull(P).vertices]

def _xz(pts, y0, y1):
    return cq.Workplane("XZ").polyline([(GX + x, GZ + z) for x, z in pts]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def finger(ang=0.0):
    """Finger: a plate that takes the horn's arm in a pocket, and the blade. Angle 0 = blade straight down, + = outward."""
    y0, y1 = FING_Y
    f = _xz([(-8.4, 5.5), (8.4, 5.5), (8.4, -12.5), (3.6, -19.5), (-3.6, -19.5), (-8.4, -12.5)], y0, y1)   # plate, tapered to the blade
    f = f.union(rbox(GX - 2, GX + 2, lg.BY0, lg.BY1, GZ - lg.R_TIP, GZ - lg.R_IN, 1.5, "|Y"))     # blade, as the baseline
    f = f.cut(yc(GX, GZ, HORN["hub_r"] + HORN["c"], y0 - 1, y1 + 1))                               # hub and its screw stay reachable
    f = f.cut(_xz(horn_outline(HORN["c"]), y0 - 0.01, y0 + HORN["arm_t"] + 0.15))                  # arm pocket (rev D femur fit)
    for x, z in FSCREW:
        f = f.cut(yc(GX + x, GZ + z, M2, y0 - 1, y1 + 1)).cut(hexp_y(GX + x, GZ + z, M2_NUT_AF, y1 - M2_NUT_T, y1 + 0.01))
    return f.rotate((GX, 0, GZ), (GX, 1, GZ), -ang) if ang else f

def clip(ang=0.0):                   # clamp plate behind the horn arm: two M2 x 6 into the finger's nuts
    y0, y1 = CLIP_Y
    k = rbox(GX - 8.4, GX + 8.4, y0, y1, GZ - 14.0, GZ + 5.5, 2.0, "|Y").cut(yc(GX, GZ, HORN["hub_r"] + HORN["c"], y0 - 1, y1 + 1))
    for x, z in FSCREW:
        k = k.cut(yc(GX + x, GZ + z, M2, y0 - 1, y1 + 1))
    return k.rotate((GX, 0, GZ), (GX, 1, GZ), -ang) if ang else k

def horn(ang=0.0):                   # bought: the servo's own single-arm horn, with the two clamp screws
    h = HORN
    k = yc(GX, GZ, h["hub_r"], ARM_Y0 + h["arm_t"] + h["proud"] - h["hub_t"], ARM_Y0 + h["arm_t"] + h["proud"])
    k = k.union(_xz(horn_outline(0.0), ARM_Y0, ARM_Y0 + h["arm_t"])).cut(yc(GX, GZ, 2.5, 0, ARM_Y0 + h["arm_t"]))
    for x, z in FSCREW:
        k = k.union(yc(GX + x, GZ + z, 1.0, CLIP_Y[0], FING_Y[1])).union(yc(GX + x, GZ + z, M2_HEAD_R, CLIP_Y[0] - M2_HEAD_H, CLIP_Y[0]))
    return k.rotate((GX, 0, GZ), (GX, 1, GZ), -ang) if ang else k

def fpad(ang=0.0):                   # bought: 1 mm rubber sheet glued to the blade
    return tf3.g_fpad(ang)

def g_servo():
    return tf3.g_servo()

def g_palm():                        # tpu: push-on tip with a flat face (baseline)
    return tf3.g_palm()

def ear_screws():                    # bought: 2 x M2 x 12 through the servo's ears
    zm = GZ - lg.mOFF + lg.mL / 2
    ytop = lg.mH / 2 - lg.mED
    k = None
    for zh in (zm - lg.mHOLE / 2, zm + lg.mHOLE / 2):
        q = yc(GX, zh, 1.0, ytop - 12.0, ytop).union(yc(GX, zh, M2_HEAD_R, ytop, ytop + M2_HEAD_H))
        k = q if k is None else k.union(q)
    return k

def g_lead():                        # the gripper servo's lead where the body guides it: up the plug, along the arm's channel, in the spine hook
    w = 1.5
    k = box(-0.8, 16.1, -w, w, G1 + 0.9, G1 + 1.6).union(box(-0.8, 0.8, -w, w, G1 + 0.9, PTOP - 1.3))
    return k.union(box(14.75, 16.1, -6.8, -3.6, GZ + 3.0, GZ + 13.0))

# ================================================================ holsters
def rail_in():
    return [(XI0, G0 - 3.0), (XI1, G0 - 3.0), (XI1, G0 + 0.3), (-NK - GAP, G0 + 0.3), (-NK - GAP, G1 - 0.3), (XI1, G1 - 0.3), (XI1, MZ - 1.2), (XI0, MZ - 1.2)]

def rail_out():
    return [(NK + GAP, G0 + 0.3), (NK + GAP, G1 - 0.3), (XO1, G1 - 0.3), (XO1, G0 - 3.0), (10.8, G0 - 3.0), (10.8, G0 + 0.3)]

CAM = [(XI0, MZ - 1.3), (CAMX, MZ - 1.3), (CAMX, MZ + 3.6), (CAMX - 1.2, MZ + 4.8), (XI0, MZ + 4.8)]

def loop(alpha, bump=True):
    """One holster loop in the docked leg's frame: two rails in the tool's groove, back stop, the cam that opens the latch,
    and a detent bump that keeps a parked tool from sliding back out."""
    r0 = (seat(alpha) @ np.array([0, 0, G0, 1.0]))[0]
    a0, a1 = -math.degrees(TIP / r0), math.degrees((BP0 + 1.5) / r0)
    s = revolve_leg(in_plane(alpha, rail_in()), a0, a1).union(revolve_leg(in_plane(alpha, rail_out()), a0, a1))
    M = seat(alpha)
    s = s.union(tf(box(-NK - 1.5, NK + 1.5, NK + 0.3, BP0 + 0.5, G0 + 0.3, G1 - 0.3), M))
    cam = wedge_y(CAM, -7.5, 3.0)
    cam = cam.cut(prism_z([(CAMX + 0.01, -2.4), (CAMX - RAMPH, -7.6), (CAMX + 3, -7.6), (CAMX + 3, -2.4)], MZ - 5, MZ + 15))
    s = s.union(tf(cam, M))
    if bump:
        s = s.union(tf(prism_z([(NK + GAP + 0.05, -8.75), (NK + GAP - BUMP, -6.75), (NK + GAP + 0.05, -4.75)], G0 + 0.3, G1 - 0.3), M))
    return s

def holster(bump=True):
    """Left side, chassis frame. Both loops on one upright plate in the docked leg's plane, two shelves to a wall plate.
    Hangs by a hook in the tub's rear connector window and two M3 from above into nuts in the tub's bosses."""
    H = Tr(XH, YH, 0) @ Rz(TH_D)
    s = loop(LOOPS["A"], bump).union(loop(LOOPS["B"], bump))
    P = [np.array(in_plane(LOOPS[k], [(XI0, G0 - 3.0), (XI0, MZ + 4.8), (XO1, G1 - 0.3), (XO1, G0 - 3.0)])) for k in "AB"]
    Q = np.vstack(P)
    plate = wedge_y([tuple(Q[i]) for i in ConvexHull(Q).vertices], BP0, BP1)
    for d in (0, 5, 10):                                                   # room for the shin's fork when the leg is at the low loop
        plate = plate.cut(tf(box(-9, 9, 0, 24, -40, -15), M_shin(*dock_pose(LOOPS["A"], d))))
    s = tf(s.union(plate), H)
    z0 = Q[:, 1].min() + 0.6
    cpt = lambda r: (H @ np.array([r, BP1 - 0.5, 0, 1.0]))[:2]
    s = s.union(prism_z([cpt(71.0), cpt(88.0), (-36.0, YW + 0.2), (-5.5, YW + 0.2)], z0, z0 + 3.0))          # low shelf -> wall plate
    s = s.union(prism_z([cpt(80.0), cpt(97.0), (-36.0, YW + 7.2), (-5.5, YW + 7.2)], 24.2, 27.2))            # high shelf -> lip
    x0, x1 = -38.0, -4.7
    w = box(x0, x1, YW + 0.2, YW + 3.2, z0, 11.0).union(box(-28.2, -13.8, YW + 0.2, YW + 3.2, 11.0, HC))     # wall plate, column between the bosses
    w = w.cut(rbox(WIN_R[0] + 1, WIN_R[1] - 1, YW - 1, YW + 5, 7.5, 20.5, 2.5, "|Y"))                        # open at the connector window
    w = w.union(box(x0, x1, YW + 0.2, YW + 7.0, HC, HC + 3.0))                                               # flange on the bosses, level with the lid
    w = w.union(box(x0, x1, YW + 7.2, YW + 9.0, 24.2, HC + 3.0)).union(box(x0, x1, YW + 6.9, YW + 7.3, HC, HC + 3.0))   # lip: closes the nut slots
    for x in WSCREW:
        w = w.cut(zc(x, YW + 3.5, M3, HC - 1, HC + 4)).cut(csk_z(x, YW + 3.5, HC + 3.0))
    hx0, hx1 = WIN_R[0] + 3.3, WIN_R[1] - 3.3                                                                # hook over the window's lower edge
    w = w.union(box(hx0, hx1, YW - 4.4, YW + 1.0, 3.3, 5.8)).union(box(hx0, hx1, YW - 4.4, YW - 2.7, 1.4, 5.8))
    return s.union(w)

# ================================================================ chassis
def tub():
    """Stock tub with: bosses and nuts for the holsters, the rear connector windows cut down to leave full wall under those
    bosses, hip case screws moved to where a driver reaches them (end wall and floor), 2.4 mm holes."""
    t = rbox(-XO, XO, -YW, YW, ZF0, HC, 5.0).cut(box(-XI, XI, -YB, YB, ZF0 + FLR, HC + 1))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XO - 1.0), sx * XE))
        t = t.union(rbox(x0, x1, -YG, YG, -3.0, 0.0, 4.0))
        x0, x1 = sorted((sx * (XE - 4.0), sx * XE))
        t = t.union(box(x0, x1, -YG, YG, 0, HC))
        x0, x1 = sorted((sx * XO, sx * (XE - 4.0)))
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * (YIN - c - 3.0), sy * (YIN - c)))
            t = t.union(box(x0, x1, y0, y1, 0, HC))
        x0, x1 = sorted((sx * (XE - 11.0), sx * (XE - 4.0)))
        t = t.union(box(x0, x1, -4.5, 4.5, 0, HC))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * (YW - 0.5), sy * (YW + 7.0)))
        t = t.union(box(-4.5, 4.5, y0, y1, 12.0, HC))
        for x in WSCREW:                                                   # holster bosses with a 45 deg gusset under them
            t = t.union(box(x - 4.5, x + 4.5, y0, y1, 22.0, HC))
            g = cq.Workplane("YZ").polyline([(sy * (YW - 0.1), 14.0), (sy * (YW + 7.0), 22.01), (sy * (YW - 0.1), 22.01)]).close().extrude(9.0).translate((x - 4.5, 0, 0))
            t = t.union(g)
    t = t.union(rbox(XE - 1, NX, -15, 15, -3.0, HC + 3.0, 2.0))
    t = t.union(box(NX, NX + RAIL_D, -RAIL_F / 2, RAIL_F / 2, -3.0, 0.5))
    for x, y in POSTS:
        t = t.union(zc(x, y, 3.5, ZF0 + FLR - 0.1, BZ))
    for x, y in POSTS:                                                     # board: M3 x 12 from below into the 22 mm standoff; head in this pocket
        t = t.cut(zc(x, y, M3, ZF0 - 1, BZ + 1)).cut(hexp_z(x, y, 6.6, ZF0 - 0.01, ZF0 + 2.0))
    for sx in (1.0, -1.0):
        x0, x1 = sorted((sx * (XI - 1), sx * (XO + 1)))
        t = t.cut(box(x0, x1, -(YIN - c - 3.0), YIN - c - 3.0, 4.0, HC - 6.0))                    # leads from the hip pockets into the bay
        for sy in (1.0, -1.0):
            for z in CASE_HIP_WALL:                                        # ASSUMED case screws: through the end wall, driver from outside
                x0, x1 = sorted((sx * (XE - 4.0) - sx, sx * XE + sx))
                t = t.cut(xc(sy * (YIN + 12.0), z, M2, x0, x1))
            for y in CASE_HIP_FLOOR:                                       # ASSUMED case screws: through the pocket floor, driver from below
                t = t.cut(zc(sx * XH, sy * y, M2, -4.0, 1.0))
        x = sx * (XE - 7.5)
        x0, x1 = sorted((x + sx * 2.9, x - sx * 5.0))
        t = t.cut(zc(x, 0, M3, 14.0, HC + 1)).cut(box(x0, x1, -M3_NUT_W / 2, M3_NUT_W / 2, 23.0, 23.0 + M3_NUT_H))
    for sy in (1.0, -1.0):
        y = sy * (YW + 3.5)
        y0, y1 = sorted((y - sy * 2.9, y + sy * 5.0))
        t = t.cut(zc(0, y, M3, 11.0, HC + 1)).cut(box(-M3_NUT_W / 2, M3_NUT_W / 2, y0, y1, 23.0, 23.0 + M3_NUT_H))
        for x in WSCREW:                                                   # holster screws: M3 from above, nut slot open to the outside
            t = t.cut(zc(x, y, M3, 15.0, HC + 1)).cut(box(x - M3_NUT_W / 2, x + M3_NUT_W / 2, y0, y1, 25.0, 25.0 + M3_NUT_H))
        y0, y1 = sorted((sy * (YB - 1), sy * (YW + 1)))
        t = t.cut(rbox(26.0 - 18.0, 26.0 + 18.0, y0, y1, 3.0, 21.0, 3.0, "|Y"))                    # front connector window (PLACEHOLDER, as stock)
        t = t.cut(rbox(WIN_R[0], WIN_R[1], y0, y1, 3.0, 21.0, 3.0, "|Y"))                          # rear window: 12 mm, the holster's hook hangs in it
    zl = HC / 2 + 1
    return t.cut(xc(0, zl, M3, XE + 1, NX + 1)).cut(box(NX - 2.0 - M3_NUT_H, NX - 2.0, -M3_NUT_W / 2, M3_NUT_W / 2, zl - M3_NUT_W / 2, HC + 4))

def rail_nose():
    return sk.rail_nose()

def deck():
    d = sk.deck()
    for sx in (1.0, -1.0):                                                 # leads of the legs (knee servo -> hip servo, gripper) come down here
        x0, x1 = sorted((sx * SLOT_X[0], sx * SLOT_X[1]))
        d = d.cut(rbox(x0, x1, -3.0, 3.0, DZ0 - 1, DZ1 + 1, 2.5))
    return d

# ================================================================ screw heads that stand proud (so the clash checks see them)
def scr_coxa():                      # leg frame: cradle wall screws, lower disc screws
    k = None
    for x in CASE_KNEE:
        for sy in (1.0, -1.0):
            y0, y1 = sorted((sy * PW, sy * (PW + M2_HEAD_H)))
            q = yc(x, KZ, M2_HEAD_R, y0, y1)
            k = q if k is None else k.union(q)
    for x, y in disc_xy():
        k = k.union(zc(x, y, M2_HEAD_R, ZB0 - M2_HEAD_H, ZB0))
    return k

def scr_link():                      # thigh frame
    k = None
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY1, sy * (PY1 + M2_HEAD_H)))
        for x, z in disc_xy() + [(u, 0.0) for u in CASE_FOOT]:
            q = yc(x, z, M2_HEAD_R, y0, y1)
            k = q if k is None else k.union(q)
    return k

def scr_shin():                      # shin frame
    k = None
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY1, sy * (PY1 + M2_HEAD_H)))
        for x, z in disc_xy():
            q = yc(x, z, M2_HEAD_R, y0, y1)
            k = q if k is None else k.union(q)
    return k

def scr_tub():                       # chassis frame: hip case screws in the end walls and under the pocket floors
    k = None
    for sx in (1.0, -1.0):
        for sy in (1.0, -1.0):
            for z in CASE_HIP_WALL:
                x0, x1 = sorted((sx * XE, sx * (XE + M2_HEAD_H)))
                q = xc(sy * (YIN + 12.0), z, M2_HEAD_R, x0, x1)
                k = q if k is None else k.union(q)
            for y in CASE_HIP_FLOOR:
                k = k.union(zc(sx * XH, sy * y, M2_HEAD_R, -3.0 - M2_HEAD_H, -3.0))
    return k

# ================================================================ the three nose tools (shared module; one at a time on the nose rail)
sys.path.insert(0, os.path.join(HERE, "..", "side_holsters_xl330"))
import tool6
NOSE = tool6.Nose(NX, 0.5, DZ1, HC / 2 + 1, FLOOR)   # rail on the nose face from z 0.5 to the lid's top; floor of the drawn stance
PHI_G = 50.0                         # nose gripper: finger opening used in checks and pictures
