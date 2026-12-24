"""Round-3 variant "stack_leg_toolfoot" (2026-12-23): THE QUICK-CHANGE TOOL FOOT for the stacked-knee chassis.
CONCEPT FOR REVIEW ONLY, nothing is fitted or ordered.

The idea: the stock leg (../sprawl_stacked_knee: knee servo on the hip, foot servo lying in the thigh, no servo below the
ankle) with a new shin whose END is a tool socket. The walking foot is just one tool. Every tool has the same plug; a
tool changes by hand in a few seconds without a screwdriver, and the front legs can (geometry only) swap a small tool
themselves in a rack on the lid (reach checked; the push-in is NOT solved, see `check`).

Socket and latch, and why this one (a tapered square plug, a bayonet and a magnet were the options in the task):
  plug    10 x 10 mm square, 14.7 mm long, the two outer (+x) vertical edges chamfered 2.5 mm: it goes in ONE way only,
          and it is symmetric left/right, so one shin print and every tool fit all four legs. A square cannot turn, so a
          foot twisting on the floor cannot unscrew it (a bayonet can), and it holds a side load by its 15 mm engagement,
          not by a pull force (a magnet + peg peels off under a side load at the end of a 20 mm lever).
  latch   one printed spring tongue in the INNER (-x) wall of the socket, 5 mm wide, 1.8 mm thick, 15 mm long, root at the
          top. A barbed tooth on its free end snaps into a notch in the plug when the plug is pushed home. The tongue's
          inner face is relieved 0.3 mm, so a side load on the plug bears on the two walls beside the tongue and never
          pushes the tongue open. The tooth's catch face is undercut 7 deg: a pull on the tool pulls the tooth deeper.
          A 14.5 x 1 mm O-ring in the tool's collar preloads the plug against the tooth: no rattle.
  load    walking loads push the plug IN (collar on the socket's end face) or sideways (socket walls); nothing in walking
          pulls on the tooth unless the shin leans more than atan(1/mu) from plumb (`check` prints the leans).
  release push the tool up (unloads the barb), press the tongue's pad (it stands 1.3 mm proud of the socket's inner face),
          pull the tool off. Fit: push the tool in until it clicks.
  lead    the shin carries a 3-pin pogo-pin connector (bought, spring side) in a pocket at the top of the socket. Powered
          tools have three flat pads on top of their plug. The tool lead (three wires, from the board, not drawn above
          the ankle) runs with the leg's bus lead, crosses the ankle in a loop on the inner side, and lies in a groove in
          the shin's inner (-x) face down to the pogo pocket.
  rail    the standard 22 mm dovetail rail stays on the shin's outer face, moved up above the socket onto a 1.5 mm riser
          (so rail tools slide on from below past the socket).

Tools drawn (plug, collar and O-ring are real; working ends are PLACEHOLDERS): walking tip (stock push-on rubber tip),
hook, pad/brush holder (placeholder pad), and the baseline finger gripper (../gripper_concept) moved off the rail onto a
socket tool: same micro servo, finger and rubber palm at the same places relative to the foot, held by a bracket on the
tool's collar; its servo lead goes through the plug to the pads. "Small" tools keep everything below the collar inside a
17 x 18.5 mm band (the collar's own outline); any small tool fits either pocket of the lid rack.

Lid rack: two tilted pockets in the lid space, the front one for the front left leg, the rear one (turned 180 deg) for the
rear right leg; their pose comes from a grid search over the leg's joints that keeps pocket and tool inside the lid
rectangle and as low as possible, then a solid clash check. A pocket is a frame that carries the tool's collar on two
ledges, a fixed fin beside the socket's latch pad, and two spring leaves (PLACEHOLDER blocks) that hold the tool 1.6 mm
away from the fin. Drop-off: tool in along the axis, shin 1.6 mm sideways (the fin presses the pad), shin out along the
axis. Pick-up: socket down the axis onto the plug (click), shin out. What does NOT work: a 3-joint leg cannot push the
socket 15 mm straight along a tilted axis; `check` prints how far it drifts or turns. The rack also covers most of the
lid space and a parked tool stands above the knee servos.

ASSUMED as in stock: servo case height, shaft offset, disc size and EVERY screw position in a servo case. New: printed
nylon (PA12) for the shin (the tongue strains 1.4 % at full travel: too much for PLA as a repeated snap); loads in `check`
are estimates from handbook strengths for printed nylon, not tests. Pogo connector size is a placeholder.

Frames as stock. Leg: x outward, y across the leg, z up, hip axis = z axis, z = 0 = underside of the hip servo.
Shin (= tool) frame: ankle axis at the origin, the shin along -z, x outward in the drawn pose; a seated tool is drawn in it.
Run: SHELL_TMP=<dir> uv run --with cadquery --with mitsuba --with numpy --with scipy --with pillow python stack_leg_toolfoot.py [spp] [check]
  -> stack_leg_toolfoot.png, step/*.step"""
import sys, os, math, json, hashlib
import numpy as np
import cadquery as cq
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sprawl_stacked_knee"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "gripper_concept"))
import sprawl_stacked_knee as sk     # the stock design; importing builds nothing
import leg_gripper_concept as lg     # the baseline leg gripper
cc, lc = sk.cc, sk.lc
from sprawl_stacked_knee import (box, rbox, zc, yc, xc, dovetail_x, Rz, Tr, M_thigh, M_shin, mv, tf, disc_holes_y, vol, boxed, hits, sweep,
                                 XK, KZ, FEM, A0, PSI0, PY0, PY1, NECK, BAR0, BAR1, TAPER, COL, XH, YH, XE, XO, NX, YW, YG, ZF0, DZ0, DZ1,
                                 BZ, B2Z, PILLAR, SPLAY, LEGS, ROBOT_KG, RATED, NYLON, HC, OFF, L, W, HY, RAIL_D, RAIL_F, STEEL)
TMP = lc.TMP
SLUG = "stack_leg_toolfoot"

# ---- socket (shin frame) ----
PLUG, CL = 10.0, 0.15                # plug square; clearance per side
KEY = 2.5                            # chamfer on the plug's two outer vertical edges
SQ = 8.5                             # half width of the socket sleeve (17 x 17 outside)
LE = 15.0                            # plug engagement
MZ = -63.5                           # socket mouth (the sleeve's end face)
PTOP = MZ + LE - 0.3                 # top face of a plug
POGO0, POGO1 = MZ + LE, MZ + LE + 5.5                # pocket for the pogo-pin connector
SLV1 = POGO1 + 1.5                   # top of the straight sleeve; tapers into the 14 mm stick above
COLLAR = 3.0                         # tool collar thickness (20 x 20, flush with the sleeve on the inner side)
CX0, CX1, CY = -SQ, 10.0, 10.0       # collar outline
RING = (7.25, 8.1, 0.8)              # O-ring in a groove on the collar: inner and outer radius, depth
TONGUE_Y, SLOT, TT = 2.5, 0.6, 1.8   # tongue half width, slot width each side, thickness
RELIEF, PROUD = 0.3, 1.3             # tongue inner face relieved; release pad proud of the sleeve's inner face
TOOTH = [(-(PLUG / 2 + CL + RELIEF), MZ + 1.0), (-3.9, MZ + 2.8), (-3.9, MZ + 4.4), (-(PLUG / 2 + CL + RELIEF), MZ + 4.2)]   # x, z: ramp below, barb above
NOTCH = (-5.1, -3.6, 2.9, MZ + 0.6, MZ + 4.6)        # plug notch: x0, x1, half width, z0, z1
TIB = -(MZ - COLLAR - 17.0)          # ankle axis -> floor with the walking tip (stock push-on tip 17 mm tall)
RZ0, RZ1 = -44.0, -22.0              # shin rail, moved up above the socket (stock: 17.5 to 39.5 above the floor)
RISER = SQ                           # the rail stands on a riser flush with the sleeve's outer face
GROOVE = (-5.4, 2.2)                 # lead groove in the inner face: bottom x, half width
BAND = (-SQ, 10.0, 8.5, 20.0)        # small tools below the collar stay inside x0..x1, |y| <= w, depth
SHIFT = 1.6                          # rack: the tool's sideways play that lets the fin press the pad
ROT = np.diag([-1.0, -1.0, 1.0, 1.0])  # the rear right leg is the front left one turned 180 deg about the vertical
STOCK = dict(standing=(279, 229, 102), chassis=(179, 106, 43.5), stance=(229, 179), belly=28.1, body_top=71.6, leg_top=102.1, crouch=79.1, tall=51.3,
             fold=(185, 133, 128), grams=309, pieces=14, leg_g=48, hip=(51, 115), knee=(-36, 112), ankle=(-119, 119), torque=3.0, tib=80.0)
ZA0 = KZ + FEM * math.sin(math.radians(A0))
XA0 = XK + FEM * math.cos(math.radians(A0))
FLOOR = ZA0 - TIB
NEWFLOOR = FLOOR

# ---------------------------------------------------------------- helpers
def wedge_y(pts, y0, y1):            # a prism with an outline in the x-z plane, from y0 to y1
    return cq.Workplane("XZ").polyline([tuple(map(float, p)) for p in pts]).close().extrude(-(y1 - y0)).translate((0, y0, 0))

def prism_z(pts, z0, z1):
    return cq.Workplane("XY").polyline([tuple(map(float, p)) for p in pts]).close().extrude(z1 - z0).translate((0, 0, z0))

def plug_outline(g=0.0):             # the keyed square, grown by g
    h, k = PLUG / 2 + g, KEY - g * (math.sqrt(2) - 1)
    return [(-h, -h), (h - k, -h), (h, -h + k), (h, h - k), (h - k, h), (-h, h)]

def hull_solid(P):
    """Convex hull of a point set as a solid."""
    P = np.asarray(P, float)
    h = ConvexHull(P)
    faces = []
    for simp, eq in zip(h.simplices, h.equations):
        a, b, c_ = (P[i] for i in simp)
        if np.dot(np.cross(b - a, c_ - a), eq[:3]) < 0:
            b, c_ = c_, b
        faces.append(cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*map(float, v)) for v in (a, b, c_)], close=True)))
    return cq.Workplane(obj=cq.Solid.makeSolid(cq.Shell.makeShell(faces)).fix())

def from_cc(sol):                    # a baseline solid built round the baseline foot -> this shin frame
    return sol.translate((-cc.XA, 0, -TIB - cc.FLOOR))

# ---------------------------------------------------------------- shin with the socket
def shin():
    s = box(-NECK, NECK, -PY1, PY1, -BAR1, -BAR0)                          # stock: cross bar, rings, plates
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * PY0, sy * PY1))
        s = s.union(yc(0, 0, 11.0, y0, y1)).union(box(-NECK, NECK, y0, y1, -BAR1, 0))
    cz1 = -BAR1 - TAPER
    vee = cq.Workplane("XY").workplane(offset=cz1).rect(2 * COL, 2 * COL).workplane(offset=-BAR1 - cz1).rect(2 * NECK, 2 * PY1).loft()
    win = cq.Workplane("YZ").polyline([(-15.0, -BAR1 - 1.0), (15.0, -BAR1 - 1.0), (0.0, -29.0)]).close().extrude(2 * COL + 4).translate((-COL - 2, 0, 0))
    s = s.union(vee.cut(win)).union(box(-COL, COL, -COL, COL, SLV1 + 2.0, cz1))
    taper = cq.Workplane("XY").workplane(offset=SLV1).rect(2 * SQ, 2 * SQ).workplane(offset=3.5).rect(2 * COL, 2 * COL).loft()
    s = s.union(taper).union(rbox(-SQ, SQ, -SQ, SQ, MZ, SLV1, 1.5))
    s = s.union(box(COL - 1.5, RISER, -7.0, 7.0, RZ0, RZ1))                # riser under the rail
    s = disc_holes_y(s, 0, 0, -PY1 - 1, PY1 + 1)
    zl = (RZ0 + RZ1) / 2                                                   # rail lock: M3 through the rail, nut slot open to the side
    s = s.cut(xc(0, zl, 1.7, -2, RISER + 1)).cut(box(1.5, 4.2, -2.9, 13.0, zl - 2.9, zl + 2.9))
    s = s.cut(prism_z(plug_outline(CL), MZ - 1, MZ + LE))                  # the socket
    s = s.cut(box(-1.95, 1.95, -4.7, 4.7, POGO0 - 0.1, POGO1))             # pogo connector pocket
    gx, gw = GROOVE
    s = s.cut(box(-SQ - 1, gx, -gw, gw, POGO0 + 2.0, -29.0))               # lead groove in the inner face
    s = s.cut(box(gx - 0.2, -1.9, -gw, gw, POGO0 + 2.0, POGO1 - 0.5))      # ... and into the pocket
    xi = -(PLUG / 2 + CL)                                                  # the latch tongue in the inner wall
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * TONGUE_Y, sy * (TONGUE_Y + SLOT)))
        s = s.cut(box(-SQ - 1, xi + 0.1, y0, y1, MZ - 1, MZ + LE))
    s = s.cut(box(-SQ - 1, xi - RELIEF - TT, -TONGUE_Y, TONGUE_Y, MZ + 5.0, MZ + LE))   # thinned above the pad
    s = s.cut(box(xi - RELIEF, xi + 0.1, -TONGUE_Y, TONGUE_Y, MZ - 1, MZ + LE))         # inner relief
    s = s.union(box(-SQ - PROUD, xi - RELIEF, -TONGUE_Y, TONGUE_Y, MZ, MZ + 5.0))       # release pad, proud of the face
    return s.union(wedge_y(TOOTH, -TONGUE_Y + 0.1, TONGUE_Y - 0.1))                    # barbed tooth

def rail_shin():
    zl = (RZ0 + RZ1) / 2
    return dovetail_x(RISER, 0, RZ0, RZ1).cut(xc(0, zl, 1.7, RISER - 1, RISER + RAIL_D + 1))

def pogo():                          # PLACEHOLDER: 3-pin pogo connector, spring side, pins down
    p = box(-1.75, 1.75, -4.5, 4.5, POGO0 + 0.2, POGO1 - 0.2)
    for y in (-2.54, 0.0, 2.54):
        p = p.union(zc(0, y, 0.5, PTOP + 0.1, POGO0 + 0.3))
    return p

def lead():                          # PLACEHOLDER: the tool lead from the pogo pocket up the groove, leaving towards the ankle
    gx = GROOVE[0]
    p = box(gx - 1.4, -1.95 + 0.1, -0.9, 0.9, POGO0 + 2.5, POGO0 + 4.3)
    p = p.union(box(gx - 1.6, gx - 0.1, -0.9, 0.9, POGO0 + 2.5, -27.0))
    return p.union(box(gx - 1.6, gx - 0.1, -0.9, 0.9, -27.0, -24.0)).union(box(-12.0, gx - 0.1, -0.9, 0.9, -25.8, -24.0))

# ---------------------------------------------------------------- tools (shin frame, seated)
def plug(powered=False):
    p = prism_z(plug_outline(), MZ - 0.5, PTOP)
    try:
        p = p.faces(">Z").edges().chamfer(0.7)
    except Exception:
        pass
    x0, x1, hw, z0, z1 = NOTCH
    p = p.cut(box(x0, x1, -hw, hw, z0, z1))
    if powered:                                                            # pads on top, lead channel down the middle
        p = p.cut(box(-1.95, 1.95, -4.7, 4.7, PTOP - 1.2, PTOP + 1)).cut(box(-0.9, 0.9, -2.2, 2.2, MZ - COLLAR - 1, PTOP))
    return p

def collar():
    c = rbox(CX0, CX1, -CY, CY, MZ - COLLAR, MZ, 2.0)
    r0, r1, d = RING
    return c.cut(zc(0, 0, r1, MZ - d, MZ + 1).cut(zc(0, 0, r0, MZ - d - 1, MZ + 2)))

def ring():                          # bought: O-ring, drawn compressed in its groove
    r0, r1, d = RING
    return zc(0, 0, r1 - 0.05, MZ - d + 0.05, MZ).cut(zc(0, 0, r0 + 0.05, MZ - d, MZ + 1))

def t_walk():                        # walking tip: plug, collar, peg for the stock push-on rubber tip
    return plug().union(collar()).union(zc(0, 0, 5.5, -TIB + 6.0, MZ - COLLAR))

def boot():
    return from_cc(cc.boot())

def t_hook():                        # hook: PLACEHOLDER working end, real plug
    h = plug().union(collar()).union(rbox(-3.0, 3.0, -2.5, 2.5, -TIB + 3.0, MZ - COLLAR + 0.5, 1.0))
    h = h.union(rbox(-3.0, 9.5, -2.5, 2.5, -TIB + 3.0, -TIB + 8.0, 1.0)).union(rbox(4.5, 9.5, -2.5, 2.5, -TIB + 3.0, -TIB + 16.0, 1.0))
    return h

def t_pad():                         # pad / brush holder: PLACEHOLDER clip, real plug
    h = plug().union(collar()).union(rbox(-SQ, 10.0, -SQ, SQ, MZ - COLLAR - 3.0, MZ - COLLAR + 0.5, 2.0))
    for x0, x1 in ((-SQ, -SQ + 2.0), (8.0, 10.0)):
        h = h.union(box(x0, x1, -SQ, SQ, MZ - COLLAR - 7.0, MZ - COLLAR - 3.0))
    return h

def pad():                           # PLACEHOLDER: a foam pad or brush head, 14.5 x 16 x 10
    return rbox(-SQ + 2.0, 8.0, -SQ + 0.5, SQ - 0.5, MZ - COLLAR - 13.0, MZ - COLLAR - 3.0, 2.0)

GR = dict(SX0=19.0, XP=25.0, ZP=-TIB + 30.0)          # the baseline gripper, with the shin axis at x = 0 and the floor at -TIB

def t_grip():                        # gripper body: plug, collar, arm, spine and ear tabs of the baseline base
    sx0, xp, zp = GR["SX0"], GR["XP"], GR["ZP"]
    ye = lg.mH / 2 - lg.mED - lg.mET - 0.3
    g = plug(powered=True).union(collar()).union(box(CX1 - 1.0, sx0 - 0.3, -10.0, ye, MZ - COLLAR, MZ))
    g = g.union(zc(0, 0, 5.5, -TIB + 6.0, MZ - COLLAR))
    ztop = zp + lg.mL - lg.mOFF + lg.mEO + 1.0
    g = g.union(box(16.2, sx0 - 0.3, -10.0, ye, MZ - COLLAR, ztop))
    zc_ = zp - lg.mOFF + lg.mL / 2
    for z0, z1, zh in ((zp - lg.mOFF - lg.mEO - 1.0, zp - lg.mOFF - 0.3, zc_ - lg.mHOLE / 2), (zp + lg.mL - lg.mOFF + 0.3, ztop, zc_ + lg.mHOLE / 2)):
        g = g.union(box(16.2, sx0 + lg.mW, 2.5, ye, z0, z1)).cut(yc(xp, zh, 1.15, 1.5, ye + 1))
    return g.cut(box(-0.9, 0.9, -2.2, 2.2, MZ - COLLAR - 1, MZ - COLLAR + 0.5))

def pads():                          # PLACEHOLDER: pogo target, three flat pads on a small board in the plug's top
    return box(-1.75, 1.75, -4.5, 4.5, PTOP - 1.2, PTOP - 0.1)

def g_servo():
    return from_cc(lg.servo())

def g_finger(a):
    return from_cc(lg.finger(a))

def g_fpad(a):
    return from_cc(lg.pad(a))

def g_palm():
    return from_cc(lg.palm())

def rail_lamp():                     # EXAMPLE rail tool, PLACEHOLDER: lamp / camera pod on the shin rail, one M3
    zl = (RZ0 + RZ1) / 2
    p = rbox(RISER + 0.2, RISER + 8.5, -10, 10, RZ0, RZ1, 1.5).cut(cc.slot_x(RISER, 0, RZ0 - 1, RZ1 + 1))
    p = p.union(rbox(RISER + 8.5, RISER + 13.0, -9, 9, RZ0 + 2, RZ1 - 2, 2.0))
    return p.union(xc(0, zl, 6.0, RISER + 13.0, RISER + 17.0)).cut(xc(0, zl, 1.7, RISER - 1, RISER + 18))

# ---------------------------------------------------------------- rack pocket (tool frame of the parked tool)
CUP = (-13.5, BAND[1] + 3.0, 11.5, MZ - COLLAR - 8.0, MZ - COLLAR)  # frame: x0, x1, half width, z0, z1

def cup_frame():
    x0, x1, hw, z0, z1 = CUP
    return box(x0, x1, -hw, hw, z0, z1).cut(box(BAND[0] - 0.3 - SHIFT, BAND[1] + 0.3, -BAND[2] - 0.3, BAND[2] + 0.3, z0 - 1, z1 + 1))

def cup_fin():                       # post and fin beside the socket's release pad; spring leaves (PLACEHOLDER blocks)
    x0 = CUP[0]
    xf = -SQ - PROUD - 0.3                                                 # fin tip: 0.3 clear of the pad with the tool at home
    f = box(x0, x0 + 1.3, -4.0, 4.0, MZ - COLLAR, MZ + 4.6).union(box(x0 + 1.3, xf, -2.0, 2.0, MZ + 1.2, MZ + 4.6))
    for sy in (1.0, -1.0):
        y0, y1 = sorted((sy * 5.0, sy * 8.0))
        f = f.union(box(CX0 - 0.3 - SHIFT, CX0 - 0.3, y0, y1, MZ - COLLAR, MZ - 0.6))
    return f

def cup_points():                    # what the search keeps inside the lid space and above the lid: frame and post corners
    x0, x1, hw, z0, z1 = CUP
    P = [(x, y, z) for x in (x0, x1) for y in (-hw, hw) for z in (z0, z1)]
    return np.array(P + [(x, y, z) for x in (x0, x0 + 1.3) for y in (-4.0, 4.0) for z in (z1, MZ + 4.6)])

def rack_pocket(M):
    """One pocket placed by M (tool frame -> chassis solids frame): frame, a support down to the base plate, fin."""
    x0, x1, hw, z0, z1 = CUP
    C = mv(M, np.array([(x, y, z) for x in (x0, x1) for y in (-hw, hw) for z in (z0, z1)]))
    S = C.copy()
    S[:, 2] = DZ1 + 2.0
    sup = hull_solid(np.vstack([C, S]))
    keep = tf(box(BAND[0] - 0.3 - SHIFT, BAND[1] + 0.3, -BAND[2] - 0.3, BAND[2] + 0.3, MZ - 200, z1), M)              # the tools hang free
    keep = keep.union(tf(box(CX0 - 0.3 - SHIFT, CX1 + 0.3, -CY - 0.3, CY + 0.3, z1, MZ + 200), M))                   # collar and socket come in along the axis
    return sup.union(tf(cup_frame(), M)).cut(keep).union(tf(cup_fin(), M))

def rack(M):
    """Both pockets on one base plate held by the two deck screws on the centre line: the front one for the front left leg,
    the rear one (the same pocket turned 180 deg) for the rear right leg."""
    left = rack_pocket(M)
    b = left.val().BoundingBox()
    pad_ = rbox(min(b.xmin, 0.0) - 1.0, b.xmax + 1.0, b.ymin - 1.0, b.ymax + 1.0, DZ1, DZ1 + 2.0, 3.0)
    plate = pad_.union(pad_.rotate((0, 0, 0), (0, 0, 1), 180)).union(rbox(-4.5, 4.5, -YW - 7.0, YW + 7.0, DZ1, DZ1 + 2.0, 2.0))
    for y in (YW + 3.5, -YW - 3.5):
        plate = plate.cut(zc(0, y, 1.7, DZ1 - 1, DZ1 + 3)).cut(zc(0, y, 3.2, DZ1 + 1.0, DZ1 + 3))
    return plate.union(left).union(left.rotate((0, 0, 0), (0, 0, 1), 180))

def free_rect(rk, lid):
    """Largest rectangle of the lid space left free by the rack's footprint (1 mm grid)."""
    x0, x1, b = lid
    sec = rk.intersect(box(-200, 200, -200, 200, DZ1 + 0.5, DZ1 + 1.5))
    vs, _ = sec.val().tessellate(0.1, 0.3)
    occ = np.zeros((int(x1 - x0), int(2 * b)), bool)
    xs, ys = np.arange(x0 + 0.5, x1), np.arange(-b + 0.5, b)
    for f in sec.val().Solids():
        bb_ = f.BoundingBox()
        for i, x in enumerate(xs):
            for j, y in enumerate(ys):
                if bb_.xmin - 0.5 <= x <= bb_.xmax + 0.5 and bb_.ymin - 0.5 <= y <= bb_.ymax + 0.5 and f.isInside(cq.Vector(float(x), float(y), DZ1 + 1.0), 0.6):
                    occ[i, j] = True
    used = occ.mean()
    best = (0, 0, 0)
    for j0 in range(occ.shape[1]):                                       # brute force over row bands
        for j1 in range(j0 + 1, occ.shape[1] + 1):
            col = ~occ[:, j0:j1].any(1)
            run = mx = 0
            for c_ in col:
                run = run + 1 if c_ else 0
                mx = max(mx, run)
            if mx * (j1 - j0) > best[0]:
                best = (mx * (j1 - j0), mx, j1 - j0)
    return float(used), best[1], best[2]

# ---------------------------------------------------------------- assembly
WALK = ("t_walk", "boot", "ring")
GROUPS = dict(fixed=("hip", "horn_hip"), coxa=("coxa", "knee", "horn_knee"), thigh=("link", "foot", "horn_foot"),
              shin=("shin", "rail_shin", "pogo", "lead") + WALK)
BARE = GROUPS["shin"][:4]            # the shin without a tool
GRIP = ("t_grip", "g_servo", "g_finger", "g_fpad", "g_palm", "pads", "ring")
BODY = ("tub", "rail_nose", "deck", "board", "board2", "pillars")
PRINTED_LEG = ("coxa", "link", "shin", "t_walk")
TOOLS = ("t_hook", "t_pad", "t_grip")
COLOURS = dict(cc.COLOURS, board2="#3f7d58", pillars=STEEL, t_walk="#7fb2e5", t_hook="#7fb2e5", t_pad="#7fb2e5", t_grip="#7fb2e5", ring="#141416",
               pad="#e4c79a", pogo="#c9a227", pads="#c9a227", lead="#c8372d", g_servo="#2f5fc0", g_finger="#e9e4d8", g_fpad="#141416", g_palm="#141416",
               rail_lamp="#7fb2e5", rack="#8fbf73")
lc.ROUGH.update(pillars=0.15, board2=0.3, ring=0.5, pad=0.7, g_fpad=0.5, g_palm=0.5, lead=0.4, pogo=0.15, pads=0.15)

def leg_mats(theta, alpha, psi):
    return sk.leg_mats(theta, alpha, psi)

def robot_items(theta=SPLAY, alpha=A0, psi=PSI0, dx=0.0, dz=None, extra=None, body=BODY, rackM=None, reach=None):
    """extra: {leg name: [(part, group)]} added to that leg; reach: (theta, alpha, psi) for the front left leg, bare shin."""
    P = Tr(dx, 0, -FLOOR if dz is None else dz)
    items = [(n, P) for n in body]
    for name, sx, sy in LEGS:
        S = P @ np.diag([sx, sy, 1.0, 1.0])
        pose = reach if (reach and name == "front left") else (theta, alpha, psi)
        m = leg_mats(*pose)
        for g, names in GROUPS.items():
            if g == "shin" and (reach and name == "front left" or extra and name in extra):
                names = BARE
            items += [(n, S @ m[g]) for n in names]
        for n, g in (extra or {}).get(name, []):
            items.append((n, S @ m[g]))
    if rackM is not None:
        items.append(("rack", P))
        items += [(n, P @ rackM) for n in ("t_hook", "ring")]
        items += [(n, P @ ROT @ rackM) for n in ("t_pad", "pad", "ring")]
    return items

def build():
    s = dict(hip=cc.servo_hip(), horn_hip=cc.horns()[0], coxa=sk.coxa(), knee=sk.servo_knee(), horn_knee=sk.discs_y(XK, KZ), link=sk.link(),
             foot=sk.servo_foot(), horn_foot=sk.discs_y(FEM, 0), shin=shin(), rail_shin=rail_shin(), pogo=pogo(), lead=lead(),
             t_walk=t_walk(), boot=boot(), ring=ring(), t_hook=t_hook(), t_pad=t_pad(), pad=pad(), t_grip=t_grip(), pads=pads(),
             g_servo=g_servo(), g_finger=g_finger(lg.STOW), g_fpad=g_fpad(lg.STOW), g_palm=g_palm(), rail_lamp=rail_lamp(),
             tub=sk.tub(), rail_nose=sk.rail_nose(), deck=sk.deck(), board=sk.board(BZ), board2=sk.board(B2Z), pillars=sk.pillars(),
             st_shin=sk.shin(), st_rail=sk.rail_shin(), st_boot=sk.from_cc_shin(cc.boot()))
    files, info, pts = {}, {}, {}
    for name, sol in s.items():
        mesh(name, sol, files, info, pts)
    return s, files, info, pts

def mesh(name, sol, files, info, pts):
    vs, ts = sol.val().tessellate(0.03, 0.15)
    V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
    files[name] = os.path.join(TMP, f"slt_{name}.ply")
    lc.write_flat(files[name], V, F)
    info[name] = (sol.val().Volume(), V.min(0), V.max(0))
    pts[name] = V[ConvexHull(V).vertices]

def extent(pts, items):
    P = np.vstack([mv(M, pts[n]) for n, M in items])
    return P.min(0), P.max(0)

# ---------------------------------------------------------------- clash checks
def leg_placed(s, theta, alpha, psi, groups=GROUPS):
    m = leg_mats(theta, alpha, psi)
    return {g: boxed({n: tf(s[n], m[g]) for n in groups[g]}) for g in ("fixed", "coxa", "thigh", "shin")}

def pose_hits(s, body, theta, alpha, psi, others=None, only=None, groups=GROUPS):
    g = leg_placed(s, theta, alpha, psi, groups)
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

def foot_xz(alpha, psi):
    p = M_shin(alpha, psi) @ np.array([0, 0, -TIB, 1.0])
    return p[0], p[2]

def torque(alpha, psi):
    return ROBOT_KG / 2 * abs(foot_xz(alpha, psi)[0] - XK) / 10.0

def shin_lean(alpha, psi):           # degrees of the shin from plumb
    return abs(alpha + 90.0 - psi)

def stance_search(s, body, pts, info, krange, arange, mode):
    """As stock: grid 1 x 0.5 deg over the clear knee and ankle ranges, the best candidates verified with the solid clash check.
    crouch: smallest overall height on the rubber tips with 5 mm under chassis, brackets and thighs; tall: largest belly
    height with the knee torque at or under half the rating."""
    lowfix = min(min(info[n][1][2] for n in BODY), min(info[n][1][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    topfix = max(max(info[n][2][2] for n in BODY), max(info[n][2][2] for n in GROUPS["fixed"] + GROUPS["coxa"]))
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in ("shin", "rail_shin", "t_walk")])
    cands = []
    for al in np.arange(krange[0], krange[1] + 0.01, 1.0):
        zt = mv(M_thigh(al), Pt)[:, 2]
        for ps in np.arange(arange[0], arange[1] + 0.01, 0.5):
            Ms = M_shin(al, ps)
            floor = mv(Ms, pts["boot"])[:, 2].min()
            zs = mv(Ms, Ps)[:, 2]
            if min(lowfix, zt.min()) < floor + 5.0 or zs.min() < floor + 1.5:
                continue
            fx, tq = foot_xz(al, ps)[0], torque(al, ps)
            top = max(topfix, zt.max(), zs.max())
            r = dict(alpha=float(al), psi=float(ps), floor=float(floor), h=float(top - floor), belly=float(lowfix - floor), reach=float(fx), tq=float(tq))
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

def fold_search(s, body, pts, krange, arange, ztop0):
    """As stock: smallest rectangle from above resting on the belly, legs posed alike, each in its own quarter; then the
    lowest pose within 3 % of it. Grid 5 x 5 x 4 deg, solid check against chassis, boards and the lid rack."""
    Pc = np.vstack([pts[n] for n in GROUPS["coxa"]])
    Pt = np.vstack([pts[n] for n in GROUPS["thigh"]])
    Ps = np.vstack([pts[n] for n in GROUPS["shin"]])
    th = np.radians(np.arange(-30.0, 181.0, 5.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    als = sorted(set(list(np.arange(math.ceil(krange[0] / 5) * 5, krange[1] + 0.01, 5.0)) + [float(krange[1])]))
    pss = sorted(set(list(np.arange(math.ceil(arange[0] / 4) * 4, arange[1] + 0.01, 4.0)) + [float(arange[0]), float(arange[1])]))
    for al in als:
        Qt = mv(M_thigh(al), Pt)
        for ps in pss:
            Q = np.vstack([Pc, Qt, mv(M_shin(al, ps), Ps)])
            if Q[:, 2].min() < ZF0:
                continue
            ztop = max(Q[:, 2].max(), ztop0)
            X = XH + ct * Q[:, 0] - st * Q[:, 1]
            Y = YH + st * Q[:, 0] + ct * Q[:, 1]
            ok = (X.min(1) >= 1.0) & (Y.min(1) >= 1.0)
            for i in np.nonzero(ok)[0]:
                xm, ym = X[i].max(), Y[i].max()
                ln, wd = max(NX + RAIL_D, xm) + max(XE, xm), 2 * max(YH + OFF, ym)
                cands.append((ln * wd, ztop - ZF0, len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), length=float(ln), width=float(wd), h=float(ztop - ZF0))))
    cands.sort()
    out = []
    for n, (_, _, _, r) in enumerate(cands[:60]):
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    near = sorted([k for k in cands if k[0] <= 1.03 * out[0]["length"] * out[0]["width"]], key=lambda k: (round(k[1]), k[0]))
    for n, (_, _, _, r) in enumerate(near[:60]):
        if not pose_hits(s, body, r["theta"], r["alpha"], r["psi"]):
            out.append(dict(r, tried=n + 1))
            break
    return out

def lid_space(s, hip):
    """Largest rectangle on the lid that nothing on a leg passes over (legs in the drawn posture, hip swung through its whole
    clear range, front and rear). Each leg part is cut at lid level, its outline from above swept in 1 deg steps; 1 mm margin."""
    half = box(-400, 400, -400, 400, DZ1 + 0.05, DZ1 + 400)
    def outline(sol, M):
        part = tf(sol, M).intersect(half)
        try:
            if part.val().Volume() < 0.5:
                return np.zeros((0, 2))
        except Exception:
            return np.zeros((0, 2))
        vs, _ = part.val().tessellate(0.05, 0.2)
        xy = np.array([[v.x, v.y] for v in vs])
        h = xy[ConvexHull(xy).vertices]
        return np.array([h[i] + (h[(i + 1) % len(h)] - h[i]) * t for i in range(len(h))
                         for t in np.linspace(0, 1, max(2, int(np.linalg.norm(h[(i + 1) % len(h)] - h[i])) + 1), endpoint=False)])
    H = np.linalg.inv(Tr(XH, YH, 0))
    m = leg_mats(0, A0, PSI0)
    P = np.vstack([outline(s[n], H @ m[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS[g]] + [np.zeros((0, 2))])
    th = np.radians(np.arange(hip[0], hip[1] + 0.5, 1.0))[:, None]
    X, Y = (XH + np.cos(th) * P[:, 0] - np.sin(th) * P[:, 1]).ravel(), (YH + np.sin(th) * P[:, 0] + np.cos(th) * P[:, 1]).ravel()
    C = np.vstack([np.column_stack([sx * X, sy * Y]) for sx in (1, -1) for sy in (1, -1)])
    best = None
    for b in np.arange(5.0, YW + 0.01, 0.5):
        near = C[np.abs(C[:, 1]) < b + 1.0]
        x1 = min([XE - 1 if b <= YG else XO] + ([near[near[:, 0] > 0, 0].min() - 1.0] if (near[:, 0] > 0).any() else []))
        x0 = max([-XE if b <= YG else -XO] + ([near[near[:, 0] < 0, 0].max() + 1.0] if (near[:, 0] < 0).any() else []))
        if best is None or (x1 - x0) * 2 * b > best[0]:
            best = ((x1 - x0) * 2 * b, float(x0), float(x1), float(b))
    return best[1:]

def reach_search(s, body, pts, others, hip, krange, arange, lid, legtop_z):
    """Front left leg putting its bare socket on a tool parked in a pocket: grid 2 deg hip x 1 deg knee x 1 deg ankle.
    Kept: the pocket (frame, fin) and every small tool parked in it inside the lid rectangle (1 mm margin, front half; the rear pocket is the same turned 180 deg, for the rear right leg) and
    3 mm above the lid. Ranked by the highest point of pocket + tool; the best are built and solid-checked (leg against
    chassis, boards, both pockets with their tools, the standing front right and rear left legs, and itself)."""
    x0, x1, b = lid
    Pk = np.vstack([cup_points()] + [pts[n] for n in ("t_walk", "boot", "t_hook", "t_pad", "pad")])
    th = np.radians(np.arange(hip[0], hip[1] + 0.1, 2.0))
    ct, st = np.cos(th)[:, None], np.sin(th)[:, None]
    cands = []
    for al in np.arange(max(krange[0], 40.0), krange[1] + 0.01, 1.0):
        for ps in np.arange(arange[0], arange[1] + 0.01, 1.0):
            Q = mv(M_shin(al, ps), Pk)
            if Q[:, 2].min() < DZ1 + 3.0:
                continue
            X = XH + ct * Q[:, 0] - st * Q[:, 1]
            Y = YH + st * Q[:, 0] + ct * Q[:, 1]
            ok = (X.min(1) >= 1.0) & (X.max(1) <= x1 - 1) & (Y.min(1) >= -b + 1) & (Y.max(1) <= b - 1)
            ang = insertion(al, ps, only_angle=True)
            for i in np.nonzero(ok)[0]:
                cands.append((round(float(Q[:, 2].max()), 1), len(cands), dict(theta=float(np.degrees(th[i])), alpha=float(al), psi=float(ps), top=float(Q[:, 2].max()), ang=ang)))
    cands.sort()
    n_ok = len(cands)
    sq = [r for _, _, r in cands if r["ang"] >= 80.0]
    alt = dict(sq[0], ins=insertion(sq[0]["alpha"], sq[0]["psi"])) if sq else None
    for n, (_, _, r) in enumerate(cands[:30]):
        Mp = leg_mats(r["theta"], r["alpha"], r["psi"])["shin"]
        rk = rack(Mp)
        parked = boxed({"rack": rk, "parked hook": tf(s["t_hook"], Mp), "parked pad": tf(s["t_pad"], ROT @ Mp)})
        h = pose_hits(s, dict(body, **parked), r["theta"], r["alpha"], r["psi"], others, groups=dict(GROUPS, shin=BARE))
        if not h:
            return dict(r, tried=n + 1, n=n_ok, alt=alt)
    return dict(n=n_ok, fail=True, alt=alt)

def mouth_xz(alpha, psi):            # socket mouth and shin axis (towards the tip) in the leg's x-z plane
    M = M_shin(alpha, psi)
    return (M @ np.array([0, 0, MZ, 1.0]))[[0, 2]], (M[:3, :3] @ np.array([0, 0, -1.0]))[[0, 2]]

def insertion(alpha, psi, stroke=15.0, only_angle=False):
    """The last 15 mm of putting the socket on a parked plug, run backwards from the seated pose. (1) shin direction held:
    the ankle must follow the thigh's circle, so the mouth drifts sideways off the plug's axis; (2) mouth kept on the axis
    with knee and ankle together: the shin turns instead. Returns the angle thigh / shin axis, (1) in mm and (2) in deg."""
    m0, e0 = mouth_xz(alpha, psi)
    u = np.array([math.cos(math.radians(alpha)), math.sin(math.radians(alpha))])
    ang = math.degrees(math.acos(min(1.0, abs(float(np.dot(u, e0))))))
    if only_angle:
        return ang
    side = None
    for a in np.arange(alpha - 40, alpha + 40, 0.01):                     # (1)
        mm = mouth_xz(a, psi + (a - alpha))[0]                            # psi follows alpha: the shin keeps its direction
        ax = -float(np.dot(mm - m0, e0))
        if abs(ax - stroke) < 0.02:
            sd = float(np.linalg.norm(mm - m0 + ax * e0))
            side = sd if side is None else min(side, sd)
    from scipy.optimize import fsolve                                     # (2)
    sol = fsolve(lambda v: mouth_xz(*v)[0] - (m0 - stroke * e0), [alpha - 10.0, psi])
    turn = math.degrees(math.acos(min(1.0, float(np.dot(e0, mouth_xz(*sol)[1])))))
    return ang, side, turn

def gripper_check(s):
    """The socket gripper on this leg: finger closed on the palm (empty) and swept to stowed, every 5 deg, against the leg
    and the tool."""
    hard = boxed({n: s[n] for n in ("shin", "rail_shin", "t_grip", "g_servo", "g_palm", "pogo")})
    a = 30
    while a > -60:
        if vol(g_fpad(a - 1), s["g_palm"]) > 0.05 or vol(g_finger(a - 1), s["g_palm"]) > 0.05 or vol(g_finger(a - 1), s["t_grip"]) > 0.05:
            break
        a -= 1
    bad = []
    for ang in range(int(a), int(lg.STOW) + 1, 5):
        bad += [f"finger at {ang}: {h}" for h in hits(boxed({"finger": g_finger(ang)}), hard)]
    bad += hits(boxed({n: s[n] for n in ("t_grip", "g_servo", "g_palm")}), boxed({n: s[n] for n in ("shin", "rail_shin", "pogo", "lead")}))
    return a, bad

def own_moment(s, info, alpha, psi, shin_parts):
    """Moment of the thigh, foot servo, shin and tool about the knee axis, leg stretched level (g.mm)."""
    tot = 0.0
    for g, names in (("thigh", GROUPS["thigh"]), ("shin", shin_parts)):
        M = M_thigh(alpha) if g == "thigh" else M_shin(alpha, psi)
        for n in names:
            if n in ("foot", "knee"):
                gr = cc.SERVO_G
            elif n in ("boot", "g_palm", "st_boot"):
                gr = info[n][0] / 1000 * 1.15
            elif n == "g_servo":
                gr = lg.SERVO_G
            else:
                gr = info[n][0] / 1000 * NYLON
            cpt = s[n].val().Center()
            p = M @ np.array([cpt.x, cpt.y, cpt.z, 1.0])
            tot += gr * abs(p[0] - XK)
    return tot

# ---------------------------------------------------------------- main
if __name__ == "__main__":
    spp = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 96
    s, files, info, PTS = build()
    body = boxed({n: s[n] for n in BODY})
    g_of = lambda n: info[n][0] / 1000 * NYLON
    a45 = math.radians(SPLAY)
    fx, fy = XH + XA0 * math.cos(a45), YH + XA0 * math.sin(a45)
    lo, hi = extent(PTS, robot_items())
    blo, bhi = extent(PTS, [(n, Tr(0, 0, -FLOOR)) for n in BODY])
    legtop = max(info[n][2][2] for n in GROUPS["coxa"]) - FLOOR
    Md = dict(coxa=np.eye(4), thigh=M_thigh(A0), shin=M_shin(A0, PSI0))
    llo, lhi = extent(PTS, [(n, Md[g]) for g in ("coxa", "thigh", "shin") for n in GROUPS[g]])
    print(f"TOOL-FOOT LEG on the stock stacked-knee chassis. Ankle axis -> floor {TIB:.1f} mm with the walking tip (stock {STOCK['tib']:.0f}); socket mouth {-MZ - 0:.1f} below the ankle axis, "
          f"{TIB + MZ:.1f} above the floor")
    print(f"overall standing: {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.1f} mm (length x width x height, walking tips, no other tools; stock {STOCK['standing'][0]} x {STOCK['standing'][1]} x {STOCK['standing'][2]})")
    print(f"chassis: {bhi[0] - blo[0]:.0f} x {2 * (YH + OFF):.0f} x {DZ1 - ZF0:.1f} mm, the stock chassis unchanged; the lid rack is an add-on (below)")
    print(f"stance: {2 * fx:.0f} x {2 * fy:.0f} mm (feet apart, hips at {SPLAY:.0f} deg; stock {STOCK['stance'][0]} x {STOCK['stance'][1]})")
    print(f"belly: {ZF0 - FLOOR:.1f} mm in the stock drawn pose (thigh {A0:.0f} deg, shin plumb; stock {STOCK['belly']}: the shin is {TIB - STOCK['tib']:.1f} longer)")
    print(f"body top: {bhi[2]:.1f} mm (stock {STOCK['body_top']})")
    print(f"leg top: {legtop:.1f} mm (top face of the knee servos; stock {STOCK['leg_top']})")
    print(f"leg height: {lhi[2] - llo[2]:.1f} mm in the drawn pose, floor to the top of the knee servo")
    # --- weights
    leg_g = sum(g_of(n) for n in ("coxa", "link", "shin", "rail_shin", "t_walk"))
    chassis_g = g_of("tub") + g_of("rail_nose") + g_of("deck")
    st_shin_g = g_of("st_shin") + g_of("st_rail")
    my_foot_g = g_of("shin") + g_of("rail_shin") + g_of("t_walk")
    for n in ("coxa", "link", "shin", "rail_shin", "t_walk", "t_hook", "t_pad", "t_grip"):
        v, plo, phi = info[n]
        print(f"    {n:9s} {v / 1000:6.2f} cm3 = {v / 1000 * NYLON:5.1f} g   {phi[0] - plo[0]:.0f} x {phi[1] - plo[1]:.0f} x {phi[2] - plo[2]:.0f} mm")
    print(f"printed: {chassis_g + 4 * leg_g:.0f} g solid nylon in {2 + 4 * 4} pieces, whole robot walking (stock {STOCK['grams']} g in {STOCK['pieces']}); per leg {leg_g:.0f} g in 4 pieces "
          f"(hip bracket, thigh, shin with rail, walking tool; stock {STOCK['leg_g']} g in 3). Spare tools: hook {g_of('t_hook'):.1f} g, pad holder {g_of('t_pad'):.1f} g, gripper body {g_of('t_grip'):.1f} g")
    sock_g = g_of("shin") + g_of("rail_shin") - st_shin_g
    print(f"socket: sleeve 17 x 17 mm, {SLV1 - MZ:.1f} mm long (mouth to the taper), plug {PLUG:.0f} x {PLUG:.0f} x {PTOP - MZ:.1f} mm keyed by two 2.5 mm chamfers, collar 18.5 x 20 x 3. "
          f"Shin with socket and rail {g_of('shin') + g_of('rail_shin'):.1f} g against stock shin {st_shin_g:.1f} g (+{sock_g:.1f} g); walking tool {g_of('t_walk'):.1f} g; "
          f"O-ring, pogo pair and lead about 1.5 g (bought, ASSUMED)")
    print(f"added at the foot against stock: +{TIB - STOCK['tib']:.1f} mm length (ankle axis to floor), +{my_foot_g - st_shin_g + 1.5:.1f} g (shin + walking tool + bought parts against the stock shin; same rubber tip)")
    # --- latch numbers (estimates)
    E, SIG, TAU = 1500.0, 15.0, 15.0                                       # MPa: printed PA12, ACROSS layers (the tongue prints standing)
    Lt, bt = LE, 2 * TONGUE_Y
    dfl = (TOOTH[1][0] - (-PLUG / 2)) + 0.1
    strain = 1.5 * TT * dfl / Lt ** 2
    f_press = 3 * E * (bt * TT ** 3 / 12) * dfl / Lt ** 3
    pull = min(bt * TT * SIG, (2 * TONGUE_Y - 0.2) * (TOOTH[2][1] - TOOTH[0][1]) * TAU)
    side = (PLUG ** 3 / 6) * 0.9 * 20.0 / (COLLAR + 17.0)                 # section about 0.9 of the full square (key chamfers, notch), 20 MPa, lever mouth -> tip
    walk_n = ROBOT_KG * 9.81
    print(f"latch: tongue {bt:.0f} x {TT} x {Lt:.0f} mm, tooth {-TOOTH[0][0] - PLUG / 2:.2f}..{-TOOTH[1][0] - 0:.1f}: release travel {dfl:.1f} mm, bending strain {100 * strain:.1f} % (nylon, not PLA), "
          f"press force about {f_press:.1f} N. Holding (ESTIMATES, printed nylon across layers {SIG:.0f} MPa): pull-out {pull:.0f} N ({pull / 9.81:.0f} kg) on the tooth; "
          f"side load at the walking tip about {side:.0f} N ({side / 9.81:.0f} kg) before the plug bends at the mouth; push-in carried by the collar on the socket face. "
          f"Walking on one foot, {ROBOT_KG} kg = {walk_n:.1f} N down plus {walk_n:.1f} N sideways (mu 1): the plug is pushed in, the side load rests on the walls beside the tongue: "
          f"{side / walk_n:.0f} x margin in bending, zero load on the tooth")
    print(f"swap by hand: 3 steps to take a tool off (push it up, press the pad, pull), 1 to fit (push in to the click); no screwdriver. Release pad on the shin's inner face, {PROUD} mm proud")
    # --- clashes in the drawn pose
    g0 = leg_placed(s, SPLAY, A0, PSI0)
    flat = {n: v for g in g0.values() for n, v in g.items()}
    ok_pairs = ({"shin", "rail_shin"}, {"shin", "pogo"}, {"shin", "lead"}, {"t_walk", "boot"}, {"t_walk", "ring"}, {"pogo", "lead"})
    bad = hits(flat, flat, skip=tuple({n, n} for n in flat) + ok_pairs)
    bad = sorted(set("/".join(sorted(h.split("/"))) for h in bad))
    bad += hits(flat, body)
    tools_on = {}
    for n in ("t_hook", "t_pad", "t_grip", "g_servo", "g_palm", "rail_lamp"):
        tools_on[n] = boxed({n: tf(s[n], leg_mats(SPLAY, A0, PSI0)["shin"])})[n]
    sh = {n: v for n, v in flat.items() if n in BARE}
    for n in ("t_hook", "t_pad", "t_grip", "g_servo", "g_palm"):
        bad += hits({n: tools_on[n]}, {k: v for k, v in sh.items() if not (n == "t_grip" and k == "pogo")}) + hits({n: tools_on[n]}, body)
    bad += hits({"rail_lamp": tools_on["rail_lamp"]}, {k: v for k, v in sh.items() if k != "rail_shin"}) + hits({"rail_lamp": tools_on["rail_lamp"]}, {"t_walk": flat["t_walk"]})
    print("clashes in the drawn pose (one leg pair by pair with the walking tool, leg against chassis and boards, each tool seated alone, rail tool):", bad if bad else "none")
    # --- the slow part, cached
    key = hashlib.md5(open(os.path.abspath(__file__)).read().split("# ---------------------------------------------------------------- main")[0].encode()).hexdigest()
    cache = os.path.join(TMP, "slt_analysis.json")
    R = json.load(open(cache)) if os.path.exists(cache) and "check" not in sys.argv else {}
    if R.get("key") != key:
        fr = {f"front right {n}": v[0].mirror("XZ") for n, v in flat.items()}
        rl = {f"rear left {n}": v[0].mirror("YZ") for n, v in flat.items()}
        others = boxed(dict(fr, **rl))
        R = dict(key=key)
        R["hip0"] = sweep(lambda t: pose_hits(s, body, t, A0, PSI0, others), SPLAY)
        R["knee"] = sweep(lambda x: pose_hits(s, body, SPLAY, x, 90.0), A0)
        R["ankle"] = sweep(lambda x: pose_hits(s, body, SPLAY, 20.0, x, only=(("thigh", "shin"),)), PSI0, span=235)
        R["ankle_drawn"] = sweep(lambda x: pose_hits(s, body, SPLAY, A0, x), PSI0, span=235)
        kr, ar = R["knee"][:2], R["ankle"][:2]
        R["lid"] = lid_space(s, R["hip0"][:2])
        R["reach"] = reach_search(s, body, PTS, others, R["hip0"][:2], kr, ar, R["lid"], KZ + W / 2)
        if not R["reach"].get("fail"):
            rp = R["reach"]
            Mp = leg_mats(rp["theta"], rp["alpha"], rp["psi"])["shin"]
            rk = rack(Mp)
            body_r = dict(body, **boxed({"rack": rk, "parked hook": tf(s["t_hook"], Mp), "parked pad": tf(s["t_pad"], ROT @ Mp)}))
            R["hip"] = sweep(lambda t: pose_hits(s, body_r, t, A0, PSI0, others), SPLAY)
        else:
            body_r = body
            R["hip"] = R["hip0"]
        R["crouch"] = stance_search(s, body, PTS, info, kr, ar, "crouch")
        R["tall"] = stance_search(s, body, PTS, info, kr, ar, "tall")
        R["fold"] = fold_search(s, body_r, PTS, kr, ar, DZ1 if R["reach"].get("fail") else body_r["rack"][2][2])
        ga, gbad = gripper_check(s)
        R["gripper"] = [float(ga), gbad]
        json.dump(R, open(cache, "w"), default=float)
    h0, h1, hs0, hs1 = R["hip"]
    k0, k1, ks0, ks1 = R["knee"]
    j0, j1, js0, js1 = R["ankle"]
    d0, d1, ds0, ds1 = R["ankle_drawn"]
    cr, tl, (fmin, fo), rp = R["crouch"], R["tall"], R["fold"], R["reach"]
    print(f"hip swing: {SPLAY - h0:.0f} deg forward and {h1 - SPLAY:.0f} deg backward of the drawn pose for a front leg, with the lid rack fitted (stock {STOCK['hip'][0]} / {STOCK['hip'][1]}; "
          f"without the rack {SPLAY - R['hip0'][0]:.0f} / {R['hip0'][1] - SPLAY:.0f}). Stops forward on {', '.join(hs0) or 'nothing'}; backward on {', '.join(hs1) or 'nothing'}")
    print(f"knee range: {k0:+.0f} to {k1:+.0f} deg from level = {k1 - k0:.0f} deg, shin square to the thigh (stock {STOCK['knee'][0]:+d} to {STOCK['knee'][1]:+d}); "
          f"stops below on {', '.join(ks0) or 'nothing'}; above on {', '.join(ks1) or 'nothing'}")
    print(f"ankle range: {j0:+.0f} to {j1:+.0f} deg = {j1 - j0:.0f} deg against its own thigh (stock {STOCK['ankle'][0]:+d} to {STOCK['ankle'][1]:+d}); stops on {', '.join(js0) or 'nothing'} and "
          f"{', '.join(js1) or 'nothing'}; with the thigh as drawn {d0:+.0f} to {d1:+.0f}")
    print(f"knee torque: {torque(A0, PSI0):.1f} kg.cm standing in a trot ({ROBOT_KG} kg, two feet down, foot {XA0 - XK:.0f} mm out from the knee axis) against {RATED:.0f} (stock {STOCK['torque']})")
    print(f"lowest crouch: {cr['h']:.1f} mm overall on four walking tips, 5 mm under belly, brackets and thighs (stock {STOCK['crouch']}); thigh {cr['alpha']:+.0f} deg, shin {cr['psi']:.1f} deg, "
          f"knee torque {cr['tq']:.1f}. Grid 1 x 0.5 deg over the clear ranges, solid check on the winner (candidate {cr['tried']})")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, {tl['h']:.0f} mm overall (stock belly {STOCK['tall']}); thigh {tl['alpha']:+.0f}, shin {tl['psi']:.1f} deg, knee torque {tl['tq']:.1f} (limit {RATED / 2:.1f}) "
          f"(candidate {tl['tried']})")
    leans = [(n, shin_lean(a, p)) for n, a, p in (("drawn", A0, PSI0), ("crouch", cr["alpha"], cr["psi"]), ("tall", tl["alpha"], tl["psi"]))]
    print(f"    shin lean from plumb: {', '.join(f'{n} {v:.0f} deg' for n, v in leans)}: the floor force pulls on the tooth only past {math.degrees(math.atan(1.0)):.0f} deg with mu 1 -> "
          f"{'never in these stances' if max(v for _, v in leans) < 45 else 'CAN pull in one of them'}")
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} mm from above, {fo['h']:.0f} mm high, resting on the belly, lid rack fitted (stock {STOCK['fold'][0]} x {STOCK['fold'][1]} x {STOCK['fold'][2]}); "
          f"hips {fo['theta']:+.0f}, thighs {fo['alpha']:+.0f}, shins {fo['psi']:+.0f}. Smallest rectangle {fmin['length']:.0f} x {fmin['width']:.0f}, {fmin['h']:.0f} high")
    stz = max(foot_xz(al, ps)[1] for al in np.arange(k0, k1 + 0.1, 2.0) for ps in np.arange(j0, j1 + 0.1, 2.0)) - FLOOR
    print(f"reach: walking tip {XK + FEM + TIB:.1f} mm from the hip axis with the leg straight (stock {XK + FEM + STOCK['tib']:.0f}); highest touch {stz:.0f} mm above the floor for a front foot "
          f"(knee and ankle anywhere in their clear ranges, geometry only, the other three feet standing as drawn)")
    pay_l = (RATED / 2 * 10000 - own_moment(s, info, 0.0, 0.0, BARE + WALK)) / (FEM + TIB)
    pay_s = (RATED / 2 * 10000 - own_moment(s, info, 0.0, 0.0, ("st_shin", "st_rail", "st_boot"))) / (FEM + STOCK["tib"])
    pay_g = (RATED / 2 * 10000 - own_moment(s, info, 0.0, 0.0, BARE + ("t_grip", "g_servo", "g_finger", "g_palm"))) / (FEM + TIB)
    print(f"payload: {pay_l:.0f} g at the walking tip, leg stretched level, knee at half its rating ({RATED / 2:.1f} kg.cm) after the leg's own weight (stock leg, same sum: {pay_s:.0f} g); "
          f"{pay_g:.0f} g with the gripper tool fitted")
    x0, x1, b = R["lid"]
    lid_area = (x1 - x0) * 2 * b
    print(f"lid space: {x1 - x0:.0f} x {2 * b:.0f} mm (X {x0:+.0f} to {x1:+.0f}) clear of every leg part over the lid through the whole hip swing, legs in the drawn posture; "
          f"{legtop - (DZ1 - FLOOR):.1f} mm above the lid before a payload stands higher than the leg top. Same as stock: only parts below the ankle changed, and they never pass over the lid")
    print(f"tool mount: (1) socket at the shin's end, {LE:.0f} mm keyed square, spring latch, no screws, pogo pins for powered tools: ONE tool at a time; "
          f"(2) standard dovetail rail on the shin's outer face, 22 mm, {TIB + RZ0:.1f} to {TIB + RZ1:.1f} mm above the floor (stock 17.5 to 39.5), one M3 lock screw. "
          f"Two tools per leg at once (socket + rail); the gripper's bracket blocks the rail")
    ga, gbad = R["gripper"]
    print(f"gripper: yes as a socket tool, the baseline servo, finger and palm at their baseline places round the foot (finger closes empty at {ga:.0f} deg, stowed {lg.STOW:.0f}; "
          f"{'no clashes' if not gbad else 'CLASHES: ' + ', '.join(gbad)}). The unchanged rail gripper does NOT work here: the rail is {TIB + RZ0 - 17.5:.0f} mm higher than stock, so its finger "
          f"would close {TIB + RZ0 - 17.5:.0f} mm above the palm")
    print(f"tools that fit: walking tip, hook, pad/brush holder (small: inside the collar's 17 x 18.5 mm outline below the collar, park in the lid rack), finger gripper (powered, through the pogo pins; hand swap only)")
    print(f"per leg: {leg_g:.0f} g printed in 4 pieces, 0 pin joints (3 servo joints on discs; the latch is a printed flexure), screws: 8 hip disc + 4 knee case + 8 thigh disc + 4 foot case + 8 shin disc + 1 rail lock "
          f"= 33 (stock 32, no new screw), bought extras: 14.5 x 1 mm O-ring on each tool, one 3-pin pogo connector pair, a 3-wire lead hip to foot (about 250 mm)")
    if rp.get("fail"):
        print(f"self swap: NO pose found ({rp['n']} grid poses kept a pocket inside the lid space; none passed the solid check)")
    else:
        Mp = leg_mats(rp["theta"], rp["alpha"], rp["psi"])["shin"]
        rk = rack(Mp)
        rb = rk.val().BoundingBox()
        ang, side, turn = insertion(rp["alpha"], rp["psi"])
        axis = Mp[:3, :3] @ np.array([0, 0, 1.0])
        mouth = Mp @ np.array([0, 0, MZ, 1.0])
        top_over = rp["top"] - (KZ + W / 2)
        used, fl, fw = free_rect(rk, R["lid"])
        print(f"lid rack: one print, two tilted pockets turned 180 deg to each other (front one for the front left leg, rear one for the rear right leg), base pads and a bar to the deck's two "
              f"centre-line screws (longer M3). It covers {100 * used:.0f} % of the {x1 - x0:.0f} x {2 * b:.0f} lid space; the largest free rectangle left is {fl:.0f} x {fw:.0f} mm. "
              f"With a tool parked it stands {rp['top'] - DZ1:.0f} mm above the lid, {top_over:+.1f} mm against the leg top: {'inside' if top_over <= 0 else 'ABOVE'} the lid-space height "
              f"({legtop - (DZ1 - FLOOR):.1f}). {rk.val().Volume() / 1000 * NYLON:.0f} g. A pocket takes any small tool; the gripper does not fit (servo and finger stand out 31 mm)")
        print(f"self swap: REACH yes, PUSH-IN not shown. End pose for the front left leg at its pocket: hip {rp['theta']:+.0f}, thigh {rp['alpha']:+.0f}, shin {rp['psi']:+.0f} deg "
              f"(knee range ends at {k1:+.0f}); socket axis {math.degrees(math.acos(abs(axis[2]))):.0f} deg from plumb, mouth {mouth[2] - DZ1:.0f} mm above the lid, "
              f"{math.hypot(mouth[0] - XH, mouth[1] - YH):.0f} mm from the hip axis; solid check passed against chassis, boards, rack, both parked tools, the standing legs and itself "
              f"(candidate {rp['tried']} of {rp['n']}). But the thigh meets the socket axis at {ang:.0f} deg, not 90: over the last 15 mm the socket either drifts {side:.1f} mm off the plug's "
              f"line (shin direction held) or turns {turn:.1f} deg (mouth kept on the line). A 0.15 mm fit cannot take that; the pocket would have to let the tool float and rock that much (NOT designed)")
        alt = rp.get("alt")
        if alt:
            print(f"    a pose with the thigh within 10 deg of square to the axis exists (hip {alt['theta']:+.0f}, thigh {alt['alpha']:+.0f}, shin {alt['psi']:+.0f}; not solid-checked): "
                  f"drift {alt['ins'][1]:.1f} mm or turn {alt['ins'][2]:.1f} deg, but the parked tool then stands {alt['top'] - (KZ + W / 2):+.1f} mm against the leg top")
        print(f"    the robot stands on three feet meanwhile: body shift and balance NOT checked; the approach path is not swept, only the end pose")
    print("against stock:")
    same = [f"chassis, stance, knee torque {torque(A0, PSI0):.1f}, knee and ankle ranges, lowest crouch {cr['h']:.1f}, folded {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f}, lid space"]
    better = [f"tools change without a screwdriver; one socket takes walking tip, hook, pad and the finger gripper; powered tools plug in through pogo pins",
              f"tools on the socket sit on the shin's axis instead of 10-20 mm off to the side on the rail",
              f"tallest stand belly {tl['belly']:.1f} against {STOCK['tall']}; straight reach {XK + FEM + TIB:.1f} against {XK + FEM + STOCK['tib']:.0f}",
              f"a lid rack for two small tools that the front-left and rear-right legs can reach (end pose only)"]
    worse = [f"walking tip {TIB - STOCK['tib']:.1f} mm further from the ankle: belly, body top and leg top each +{TIB - STOCK['tib']:.1f} in the stock drawn pose (standing {hi[2]:.1f} against {STOCK['standing'][2]})",
             f"per leg {leg_g:.0f} g in 4 pieces against {STOCK['leg_g']} in 3; the foot is +{my_foot_g - st_shin_g + 1.5:.1f} g; payload at the tip {pay_l:.0f} g against {pay_s:.0f}",
             f"shin rail {TIB + RZ0 - 17.5:.0f} mm higher than stock: stock rail tools that reach the floor (rail gripper, hook) need new versions; the gripper tool blocks the rail"]
    if not rp.get("fail"):
        worse.append(f"hip swing backward {h1 - SPLAY:.0f} against {STOCK['hip'][1]} with the rack fitted; a parked tool stands {top_over:.1f} mm above the knee servos; the rack covers {100 * used:.0f} % of the lid space")
    for t in same:
        print(f"    same: {t}")
    for t in better:
        print(f"    better: {t}")
    for t in worse:
        print(f"    worse: {t}")
    if "check" in sys.argv:
        raise SystemExit
    # ---------------------------------------------------------------- export and pictures
    Mp = leg_mats(rp["theta"], rp["alpha"], rp["psi"])["shin"]
    s["rack"] = rack(Mp)
    mesh("rack", s["rack"], files, info, PTS)
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "coxa", "link", "shin", "t_walk", "t_hook", "t_pad", "t_grip", "rack"):
        sol = s[n].union(s["rail_shin"]) if n == "shin" else s[n].union(s["rail_nose"]) if n == "tub" else s[n]
        cq.exporters.export(sol, os.path.join(HERE, "step", f"{SLUG}_{n}.step"))

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    from PIL import Image
    tools = {"front left": [(n, "shin") for n in GRIP], "rear left": [(n, "shin") for n in WALK + ("rail_lamp",)]}
    # 1: whole robot
    t = (5, 0, 44)
    r1 = lc.shot("slt_r1.png", files, robot_items(extra=tools, rackM=Mp), cam=at(t, (0.74, 0.50, 0.50), 1060), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    # 2: side view standing and lowest crouch; tallest stand; self swap
    DS, DC = -165.0, 150.0
    two = robot_items(dx=DS, rackM=Mp) + robot_items(alpha=cr["alpha"], psi=cr["psi"], dx=DC, dz=-cr["floor"], rackM=Mp)
    t = (0, 0, 44)
    pa = lc.shot("slt_r2a.png", files, two, cam=at(t, (0.0, -1.0, 0.16), 1620), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(1040, 390))
    t = (0, 0, 52)
    pb = lc.shot("slt_r2b.png", files, robot_items(alpha=tl["alpha"], psi=tl["psi"], dz=-tl["floor"], rackM=Mp), cam=at(t, (0.0, -1.0, 0.30), 820), target=t, fov=24,
                 colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    reach_items = robot_items(reach=(rp["theta"], rp["alpha"], rp["psi"]), rackM=Mp)
    t = tuple((Tr(0, 0, -FLOOR) @ Mp @ np.array([0, 0, MZ, 1.0]))[:3] + np.array([0, 0, 10.0]))
    pc = lc.shot("slt_r2c.png", files, reach_items, cam=at(t, (-0.30, -0.60, 0.85), 600), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp, size=(520, 390))
    im = Image.new("RGB", (1040, 780))
    im.paste(Image.open(pa).convert("RGB").resize((1040, 390)), (0, 0))
    im.paste(Image.open(pb).convert("RGB").resize((520, 390)), (0, 390))
    im.paste(Image.open(pc).convert("RGB").resize((520, 390)), (520, 390))
    r2 = os.path.join(TMP, "slt_r2.png")
    im.save(r2)
    # 3: one leg close up: walking tool pulled down out of the socket, the other tools beside it
    MS = M_shin(A0, PSI0)
    legp = [(n, Md["thigh"]) for n in GROUPS["thigh"]] + [(n, MS) for n in BARE]
    legp += [(n, MS @ Tr(0, 0, -24)) for n in WALK]
    legp += [(n, MS @ Tr(13, -29, -24)) for n in ("t_hook", "ring")]
    legp += [(n, MS @ Tr(-17, 26, -24)) for n in ("t_pad", "pad", "ring")]
    legp += [(n, MS @ Tr(-26, 60, -24)) for n in GRIP]
    t = (XA0 - 10, 12, FLOOR + 22)
    r3 = lc.shot("slt_r3.png", files, legp, cam=at(t, (-0.80, -0.40, 0.40), 440), target=t, fov=24, colours=COLOURS, floor=FLOOR - 24, spp=spp)
    # 4: one leg pulled apart
    P = Tr(0, 0, -FLOOR)
    out = lambda g, dx, dz: P @ np.diag([1.0, -1.0, 1.0, 1.0]) @ leg_mats(SPLAY, A0, PSI0)["coxa"] @ Tr(dx, 0, dz) @ Md[g]
    apart = [("tub", P), ("rail_nose", P), ("deck", P), ("board", P), ("board2", P), ("pillars", P), ("rack", P)]
    for name, sx, sy in LEGS:
        apart += [(n, P @ np.diag([sx, sy, 1.0, 1.0]) @ leg_mats(SPLAY, A0, PSI0)["fixed"]) for n in GROUPS["fixed"]]
    apart += [("coxa", out("coxa", 44, 0)), ("knee", out("coxa", 44, 40)), ("horn_knee", out("coxa", 44, 40)), ("link", out("thigh", 96, 40)), ("foot", out("thigh", 96, 78)),
              ("horn_foot", out("thigh", 96, 78)), ("shin", out("shin", 142, 40)), ("rail_shin", out("shin", 142, 40)), ("pogo", out("shin", 142, 58)), ("lead", out("shin", 142, 40)),
              ("t_walk", out("shin", 142, 6)), ("ring", out("shin", 142, 12)), ("boot", out("shin", 142, -14))]
    t = (80, -70, 58)
    r4 = lc.shot("slt_r4.png", files, apart, cam=at(t, (0.50, 0.66, 0.50), 1180), target=t, fov=24, colours=COLOURS, floor=0.0, spp=spp)
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Round 3: the quick-change tool foot. The shin ends in a socket; the walking tip is one of its tools",
             [f"Stock chassis and stacked knee. Keyed 10 mm square plug, printed spring latch, pogo pins for powered tools; push in to fit, push-press-pull to remove. "
              f"Walking tip {TIB - STOCK['tib']:.1f} mm lower than stock, foot +{my_foot_g - st_shin_g + 1.5:.0f} g.",
              f"Standing {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2]:.0f} mm, lowest crouch {cr['h']:.0f}. Lid rack: a leg reaches its pocket, the push-in is not solved; "
              f"parked tools stand {rp['top'] - (KZ + W / 2):.0f} mm over the knee servos. Tool ends are placeholders."],
             [(r1, "Whole robot, review colours\nFinger gripper in the front left socket, lamp pod on a rear shin rail, hook and pad parked in the lid rack."),
              (r2, f"Side: standing {hi[2]:.0f} mm, lowest crouch {cr['h']:.0f} mm. Below: tallest stand (belly {tl['belly']:.0f})\nand the front left leg putting its socket on the parked hook."),
              (r3, "Leg servos: hip flat (shaft vertical), knee on its side on the hip, foot on its side in the thigh\nThigh and shin; walking tip pulled out of the socket (latch pad faces the body); hook, pad, gripper tools."),
              (r4, "One leg pulled apart\nHip bracket, knee servo, thigh, foot servo, shin with socket and rail, pogo pins, walking tool, O-ring, rubber tip.")],
             [("tub", COLOURS["tub"]), ("deck", COLOURS["deck"]), ("hip bracket", COLOURS["coxa"]), ("thigh", COLOURS["link"]), ("shin + socket", COLOURS["shin"]),
              ("tool rails", COLOURS["rail_nose"]), ("tools (printed)", COLOURS["t_walk"]), ("lid rack", COLOURS["rack"]), ("pogo pins", COLOURS["pogo"]), ("tool lead", COLOURS["lead"]),
              ("rubber", COLOURS["boot"]), ("servos", COLOURS["hip"]), ("micro servo", COLOURS["g_servo"]), ("boards", COLOURS["board"])], cols=2)
    print("sheet written")
