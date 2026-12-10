"""Scoop and finger for floor pickup, version for the REV D board, CONCEPT (2026-12-09).
(The earlier version that hangs under rev E is kept as scoop_revE_under.py.)

Rev D version (Paul, same day, "we need to move fast"): the piece sits ON TOP of rev D and screws to its two FRONT
corner holes (2.2 mm, 4 mm in from each edge, 52 mm apart), which the hip servos no longer use; nothing can go under
rev D because of the bare hip board below it. Two round feet on the corners, an arm forward from each, a cross beam
just ahead of the board's front edge, then the bar, the vertical strut and the tilted tray as before.
Axes for this version: origin at the BOARD CENTRE, z = 0 the board's underside (top face at z = 1.6).

ORDER VERSION (Paul, later the same day): the scoop goes on the BACK of the robot, on rev D's two BACK corner holes
(same pattern as the front ones); the cameras are on the front and balance it. So in this file +x points BACKWARD
out of the robot's tail, and wherever the older notes below say front or nose, read back or tail. Confirmed by Paul:
room under rev D for a screw head (M2 x 8 up from below into the nut pocket on top of each foot); no header or plug
overhangs the holes; nothing stands in the beam's way; 65 mm is floor to the board's underside when walking.
Added for ordering: a second side wall, so the closed finger, the back wall and that wall enclose the object (it
is held in a pocket, not pinched); the finger's hub now clamps the stock single-arm horn under a cap with two M2
screws from below and plain nuts on the cap (the femur plate's pattern); three printed pieces.
Still unmeasured: how far the BACK servos reach (40 mm assumed, as for the front); the horn (dimensions as used for
the femur plate); the finger servo is drawn as an MG92B. First print is a fit check.

Earlier notes, rev C A picture to discuss, not checked against the robot:
do not order from it.

Rev B (Paul, same day): Z shape seen from the side. The piece screws to the board, runs forward just under the board
past its front edge, then drops at an angle to the tray, so the tray rides close to the floor at the normal stance
and only a small crouch puts its edge down. (Rev A hung the tray on two long legs under the board's middle.)

Rev C (Paul, same day): the tray is tilted nose-up by TILT at the walking stance, so its edge rides well clear of the
floor and what is on it slides back against the wall. To pick up, the robot pitches its nose down by TILT, which
lays the tray flat on the floor, lunges, then pitches back up: a scooping motion. The strut is vertical, the bar runs
40 mm past the board's front edge (front servos reach 30-35 mm out), board underside taken as 65 mm up when walking.

Idea (Paul 2026-12-09, after the Georgia Tech "Dusty" robot): a thin tray carried under the nose, off the floor while
walking. To pick up, the robot stops with the object just ahead, swings the finger across in front of the object (a
gate), crouches until the tray's front edge is on the floor, lunges forward so the edge goes under the object, then
closes the finger, which drags the object up the ramp and clamps it against the tray's back wall. The same finger is
therefore also the gripper.

Two printed pieces:
  tray   : two short heads on rev E's two M2 "roller" holes (as the sticky pad), a bar forward under the board, a
           sloping strut down to the tray (ramped front edge, back wall, one side wall)
           and an outrigger shelf that holds the finger servo shaft-down
           ahead of the tray's edge.
  finger : a blade on a hub that takes the stock single-arm servo horn in a pocket (how the horn is retained is not
           drawn yet; the femur plate's clamp is the pattern to copy).
Fastening: M2 x 10 from the top of the board with nuts in side slots; M2 through the servo ears with nuts in hex
pockets under the shelf. No threads in the plastic.

NOT CHECKED: clearance to the front hip servos, horns and knee links, and to parts on the board's underside (the bar
runs 10 to 13 mm below it); the stance height (STANCE) and so the gap under the tray;
whether the front legs can pitch the nose down; servo dimensions are the MG92B ones Paul measured 2026-12-02, an
MG90S differs slightly; weight on the nose (servo about 14 g, about 115 mm ahead of the board centre).

Run: uv run --with cadquery --with matplotlib --with numpy python scoop.py
Axes: x = forward, y = across the body (+y = left), z = up; z = 0 is the main board's underside, origin midway
between the two holes. The floor, when crouched, is at z = -DROP."""
import math
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# ---- mount (same as the sticky pad) ----
HOLE_SPAN = 52.0                 # rev D front corner holes: 4 mm in from the front and side edges of the 100 x 60 board
HOLE_X = 46.0
FRONT = 50.0                     # board front edge
TOP = 1.6                        # board top face
BOSS_D, BOSS_H = 7.0, 5.0        # round foot on the board (the nearest header is about 4.7 mm from the hole centre)
ARM_LIFT = 1.5                   # arms and beam start this far above the board top
BEAM_X0, BEAM_X1, BEAM_H = FRONT + 2.0, FRONT + 8.0, 5.0
BLOCK, HEAD_H = 8.0, 7.0
LEG_X, LEG_Y = 8.0, 5.0
M2_CLEAR = 2.3
NUT_AF, NUT_T = 4.0, 1.6
NUT_Z = BOSS_H + 1.0
SCREW_REACH = 13.0
# ---- tray ----
TRAY_L, TRAY_W = 25.0, 60.0
TILT = 10.0                      # tray nose-up at the walking stance, degrees (Paul 2026-12-09)
STANCE = 65.0                    # board underside above the floor when walking (Paul 2026-12-09: "maybe 65"; 75 at neutral.
                                 # ASSUMED to mean the board's height, to be confirmed)
DROP = 40.0                      # the tray's back bottom corner below the board underside (Paul 2026-12-09: "only 40 mm",
                                 # well off the ground; the robot crouches as well as pitching to pick up)
ZF = -DROP                       # "floor" of the tray's own level frame, before the tilt
SPINE_W, SPINE_T, RIB_H = 18.0, 3.0, 8.0
BAR_Z1 = TOP + ARM_LIFT + BEAM_H  # top of the bar = top of the cross beam, above the board
CLEAR_FRONT = 28.0   # Paul 2026-12-09: tray wall 30 mm from the screw holes is enough on rev D (was 40)               # how far the bar runs past the board's front edge before the drop, to clear the front
                                 # servos (Paul 2026-12-09: they reach 30-35 mm out, "the part should stick out 40 mm probably")
BAR_X1 = FRONT + CLEAR_FRONT
STRUT_DEG, STRUT_T, STRUT_W = 90.0, 3.0, 30.0   # strut slope from horizontal (90 = straight down, Paul 2026-12-09; was 60), thickness, width
STRUT_HT = STRUT_T / math.sin(math.radians(STRUT_DEG))
STRUT_RUN = (BAR_Z1 + DROP) / math.tan(math.radians(STRUT_DEG))
TRAY_T, EDGE_T, RAMP = 1.6, 1.0, 10.0          # ramp: 1.2 mm rise over 10 mm = about 7 degrees
WALL_T, WALL_H = 2.0, 8.0
TRAY_X0 = BAR_X1 + STRUT_RUN - WALL_T          # the strut lands on the tray's back wall
EDGE_X = TRAY_X0 + TRAY_L
# ---- finger servo (MG92B as measured; shaft pointing down) ----
SL, SW, SHC = 22.5, 12.0, 25.0
EAR_LEN, EAR_T, EAR_DROP = 31.0, 2.0, 2.5
HOLE_SP = 28.0
SHAFT_OFF = 5.0
CASING_H, SPLINE_H = 4.0, 9.0
PIV_X, PIV_Y = EDGE_X + 18.0, TRAY_W / 2 + 8.0   # finger axis: 18 mm ahead of the edge, 8 mm left of the tray
EAR_TO_ARM = 12.0                # ear face nearest the shaft (the face that rests on the shelf) to the far face of the horn's arm,
                                 # horn pressed on (Paul measured 2026-12-09). His other figure, 10 from the flat case top, gives 12.5
                                 # with EAR_DROP 2.5; the ear figure is used because the shelf is what locates the servo
ARM_T = 2.0                      # horn arm thickness (Paul 2026-12-09; I had 1.5)
ZS = ZF + 5.5 + EAR_TO_ARM - EAR_DROP   # the servo's shaft face: puts the arm's far face 5.5 above the tray underside (= HORN_Z)
SHELF_T = 4.0
SHELF_TOP = ZS + EAR_DROP        # ears rest here
SHELF_Y0, SHELF_Y1 = TRAY_W / 2, TRAY_W / 2 + 16.0
# ---- finger ----
FIN_L, FIN_T = 62.0, 4.0
FIN_Z0, FIN_Z1 = 3.1, 10.2       # above the tray underside: 1.5 mm over the tray's 1.6 mm top (was 0.6; Paul asked, 2026-12-09).
                                 # Stick felt or foam tape under the blade so thin things cannot slip beneath it
HUB_R, HUB_Z0, HUB_Z1 = 11.5, 3.5, 5.5 + ARM_T - 0.2   # hub top 0.2 below the arm's near face, so the cap bears on the arm
HORN_Z = 5.5                     # underside of the horn arm's pocket, above the tray underside (arm 2 thick: 5.5 to 7.5)
CAP_T = 2.0                      # cap over the horn's arm, around its hub; thin enough that the nuts on it stay below the servo's round casing
CLAMP_R = 9.0                    # the two clamp screws, either side of the arm (outside the servo's 11.8 mm round casing)
OPEN, GATE, CLOSED = 0.0, 90.0, 124.0   # finger angle from straight out, turning toward the tray. With the 25 mm tray the blade's
                                        # tip meets the back wall at 128 deg (clear at 127, checked by intersection): firmware limit 125

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def prism_xz(pts, y0, y1):
    """Polygon in the x-z plane, extruded from y0 to y1."""
    return cq.Workplane("XZ").polyline(pts).close().extrude(y1 - y0).translate((0, y1, 0))

def tilt(shape):
    """Level frame of the tray -> as mounted: nose up by TILT about the tray's back bottom corner."""
    return shape.rotate((TRAY_X0, 0, ZF), (TRAY_X0, 1, ZF), -TILT)

def pitch(shape):
    """Walking stance -> pick-up pose: the body pitched nose down by TILT about the board's centre."""
    return shape.rotate((0, 0, 0), (0, 1, 0), TILT)

def build_tray():
    hy = HOLE_SPAN / 2
    # two round feet on the board's front corner holes, an arm forward from each, a cross beam ahead of the front edge
    z1, z0 = BAR_Z1, BAR_Z1 - SPINE_T
    za = TOP + ARM_LIFT
    part = box(BEAM_X0, BEAM_X1, -hy - BOSS_D / 2, hy + BOSS_D / 2, za, z1)
    for s in (-1, 1):
        y = s * hy
        part = part.union(cq.Workplane("XY").circle(BOSS_D / 2).extrude(BOSS_H).translate((HOLE_X, y, TOP)))
        part = part.union(box(HOLE_X + 2.6, BEAM_X0 + 1, y - BOSS_D / 2, y + BOSS_D / 2, za, TOP + BOSS_H))
        part = part.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(BOSS_H + 2).translate((HOLE_X, y, TOP - 1)))
        part = part.cut(cq.Workplane("XY").polygon(6, (NUT_AF + 0.3) / math.cos(math.pi / 6)).extrude(NUT_T + 0.4)
                        .translate((HOLE_X, y, TOP + BOSS_H - NUT_T - 0.2)))
    # bar forward from the beam, with a rib under it (everything here is ahead of the board's front edge)
    part = part.union(box(BEAM_X0, BAR_X1, -SPINE_W / 2, SPINE_W / 2, z0, z1))
    part = part.union(box(BEAM_X0, BAR_X1, -1.5, 1.5, z0 - RIB_H, z0))
    # sloping strut from the end of the bar down to the tray's back wall, and a gusset in the corner under the bar
    xb = BAR_X1 + STRUT_RUN
    part = part.union(prism_xz([(BAR_X1 - STRUT_HT, z1), (BAR_X1, z1), (xb, ZF), (xb - STRUT_HT, ZF)], -STRUT_W / 2, STRUT_W / 2))
    back = lambda z: BAR_X1 - STRUT_HT + (z1 - z) / (z1 + DROP) * STRUT_RUN      # x of the strut's rear face at height z
    part = part.union(prism_xz([(BAR_X1 - 16, z0), (back(z0) + 0.5, z0), (back(z0 - 12) + 0.5, z0 - 12)], -1.5, 1.5))
    # tray with the ramped front edge (built level, tilted as one block at the end)
    mount = part
    part = (prism_xz([(TRAY_X0, ZF), (EDGE_X, ZF), (EDGE_X, ZF + EDGE_T), (EDGE_X - RAMP, ZF + TRAY_T),
                                (TRAY_X0, ZF + TRAY_T)], -TRAY_W / 2, TRAY_W / 2))
    part = part.union(box(TRAY_X0 - 1.0, TRAY_X0 + WALL_T, -TRAY_W / 2, TRAY_W / 2, ZF, ZF + WALL_H))                      # back wall
    part = part.union(box(TRAY_X0, EDGE_X - RAMP, -TRAY_W / 2, -TRAY_W / 2 + WALL_T, ZF, ZF + WALL_H))               # side wall away from the finger
    part = part.union(box(TRAY_X0, EDGE_X - RAMP, TRAY_W / 2 - WALL_T, TRAY_W / 2, ZF, ZF + WALL_H))                 # side wall under the outrigger
    # outrigger: post at the tray's back left corner, beam and servo shelf running forward past the edge
    shelf_x1 = PIV_X + SHAFT_OFF + (EAR_LEN - SL) / 2 + 1.5
    part = part.union(box(TRAY_X0, TRAY_X0 + 6, SHELF_Y0, SHELF_Y1, ZF, SHELF_TOP))
    part = part.union(box(TRAY_X0, shelf_x1, SHELF_Y0, SHELF_Y1, SHELF_TOP - SHELF_T, SHELF_TOP))
    part = part.union(prism_xz([(TRAY_X0 + 6, SHELF_TOP - SHELF_T), (TRAY_X0 + 6, ZF + 2), (TRAY_X0 + 24, SHELF_TOP - SHELF_T)],
                               SHELF_Y1 - 4, SHELF_Y1))
    bx0, bx1 = PIV_X - (SL - SHAFT_OFF), PIV_X + SHAFT_OFF                    # servo body
    part = part.union(box(TRAY_X0, bx0 - 6, SHELF_Y1 - 2.5, SHELF_Y1, SHELF_TOP, SHELF_TOP + 5))   # rib on the beam's outer edge
    part = part.cut(box(bx0 - 0.3, bx1 + 0.3, PIV_Y - SW / 2 - 0.3, PIV_Y + SW / 2 + 0.3, SHELF_TOP - SHELF_T - 1, SHELF_TOP + 1))
    part = part.cut(cq.Workplane("XY").circle(6.3).extrude(SHELF_T + 2).translate((PIV_X, PIV_Y, SHELF_TOP - SHELF_T - 1)))   # the round casing overhangs the case end
    for hx in ((bx0 + bx1) / 2 - HOLE_SP / 2, (bx0 + bx1) / 2 + HOLE_SP / 2):
        part = part.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(SHELF_T + 2).translate((hx, PIV_Y, SHELF_TOP - SHELF_T - 1)))
        part = part.cut(cq.Workplane("XY").polygon(6, (NUT_AF + 0.3) / math.cos(math.pi / 6)).extrude(NUT_T + 0.2)
                        .translate((hx, PIV_Y, SHELF_TOP - SHELF_T)))
    part = mount.union(tilt(part))
    assert part.val().isValid() and len(part.val().Solids()) == 1, "tray is not one solid"
    return part

def build_finger():
    """Finger in its own frame: axis = z axis, pointing along +x, z measured from the floor."""
    part = cq.Workplane("XY").circle(HUB_R).extrude(HUB_Z1 - HUB_Z0).translate((0, 0, HUB_Z0))
    part = part.union(box(9, 20, -4.5, 4.5, FIN_Z0, FIN_Z1))                      # root block, wide enough to keep walls beside the horn's arm
    part = part.union(box(18, FIN_L, -FIN_T / 2, FIN_T / 2, FIN_Z0, FIN_Z1))      # blade
    # pocket for the stock single-arm horn, open upward: hub 7 mm, arm 6 -> 3.5 mm wide, 15.5 mm centre to tip
    horn = (cq.Workplane("XY").circle(3.7).extrude(12)
            .union(cq.Workplane("XY").polyline([(0, -3.2), (15.8, -1.95), (15.8, 1.95), (0, 3.2)]).close().extrude(12)))
    part = part.cut(horn.translate((0, 0, HORN_Z)))
    part = part.cut(cq.Workplane("XY").circle(3.8).extrude(1.6).translate((0, 0, HORN_Z - 1.2)))   # the hub's ring round the screw stands about 1 mm
                                                                                                # proud of the arm (Paul 2026-12-09; I had 0.5): 1.2 mm recess
    part = part.cut(cq.Workplane("XY").circle(2.6).extrude(12))                                    # horn screw, reached from below
    for sy in (-1, 1):
        part = part.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(12).translate((0, sy * CLAMP_R, 0)))
    assert part.val().isValid() and len(part.val().Solids()) == 1, "finger is not one solid"
    return part

def build_cap():
    """Cap in the finger's frame: sits on the hub, over the horn's arm, around the horn's hub."""
    part = cq.Workplane("XY").circle(HUB_R).extrude(CAP_T).translate((0, 0, HUB_Z1))
    part = part.cut(cq.Workplane("XY").circle(3.75).extrude(CAP_T + 2).translate((0, 0, HUB_Z1 - 1)))
    for sy in (-1, 1):
        part = part.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(CAP_T + 2).translate((0, sy * CLAMP_R, HUB_Z1 - 1)))
    assert part.val().isValid() and len(part.val().Solids()) == 1, "cap is not one solid"
    return part

def place_finger(f, angle):
    return f.rotate((0, 0, 0), (0, 0, 1), -angle).translate((PIV_X, PIV_Y, ZF))

tray, finger, cap = build_tray(), build_finger(), build_cap()
assert HUB_Z1 + CAP_T + NUT_T <= (ZS - CASING_H) - ZF, "nuts on the cap would reach the servo's round casing"
for name, p in (("scoop_for_revD_tray", tray), ("scoop_for_revD_finger", finger), ("scoop_for_revD_cap", cap)):
    cq.exporters.export(p, name + ".step")
    cq.exporters.export(p, name + ".stl", tolerance=0.01, angularTolerance=0.1)
    bb = p.val().BoundingBox()
    print("%-20s %.0f x %.0f x %.0f mm, about %.1f g in nylon" % (name, bb.xlen, bb.ylen, bb.zlen, p.val().Volume() * 1.01e-3))
edge_stance = tilt(box(EDGE_X - 0.5, EDGE_X, -1, 1, ZF, ZF + 0.2)).val().BoundingBox().zmin + STANCE
floor_p = pitch(tray).val().BoundingBox().zmin          # lowest point of the piece once the body is pitched
print("bar ends %.0f mm behind the board's back edge, tray edge %.0f mm, finger axis %.0f mm behind the board centre" % (CLEAR_FRONT, EDGE_X - FRONT, PIV_X))
print("walking (board %.0f mm up): tray tilted %.0f deg edge-up, its edge %.1f mm off the floor" % (STANCE, TILT, edge_stance))
print("pick-up: pitch the tail down %.0f deg about the board centre -> tray level; it touches the floor with the board centre %.1f mm up,"
      " i.e. %.1f mm %s than walking" % (TILT, -floor_p, abs(STANCE + floor_p), "lower" if STANCE + floor_p > 0 else "higher"))
print("that pitch moves the front hips about %.0f mm down and the rear hips about %.0f mm up" % ((2 * (46 * math.sin(math.radians(TILT))),) * 2)[:1] * 2 if False else
      "that pitch moves the rear hips about %.0f mm down and the front hips %.0f mm up (hips taken as 50 mm either side of centre)" % ((50 * math.sin(math.radians(TILT)),) * 2))

# ---- things drawn for context only ----
bx0, bx1 = PIV_X - (SL - SHAFT_OFF), PIV_X + SHAFT_OFF
eo = (EAR_LEN - SL) / 2
servo = (box(bx0, bx1, PIV_Y - SW / 2, PIV_Y + SW / 2, ZS, ZS + SHC)
         .union(box(bx0 - eo, bx1 + eo, PIV_Y - SW / 2, PIV_Y + SW / 2, ZS + EAR_DROP, ZS + EAR_DROP + EAR_T))
         .union(cq.Workplane("XY").circle(5.9).extrude(CASING_H).translate((PIV_X, PIV_Y, ZS - CASING_H)))
         .union(cq.Workplane("XY").circle(2.4).extrude(SPLINE_H).translate((PIV_X, PIV_Y, ZS - SPLINE_H))))
board = box(-50, 50, -30, 30, 0, 1.6)
def floor_at(z):
    return box(-60, 190, -70, 80, z - 0.6, z - 0.1)
def thing(x, y, z=ZF):           # a stand-in object, 20 x 12 x 9 mm (an earbud is about this size)
    return box(x - 6, x + 6, y - 10, y + 10, z, z + 9).edges("|Z").fillet(4.0)

def tris(shape, colour, tol=0.2):
    v, f = shape.val().tessellate(tol)
    P = np.array([[p.x, p.y, p.z] for p in v])
    return [(P[list(t)], colour) for t in f]
light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light)
def draw(ax, parts, elev, azim, title, c=(60, 5, -15), lim=62):
    polys, cols = [], []
    for tri, col in parts:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        s = 0.55 + 0.45 * abs(float(np.dot(n / nn, light)))
        polys.append(tri); cols.append((col[0] * s, col[1] * s, col[2] * s, col[3] if len(col) > 3 else 1.0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="none"))
    ax.set_xlim(c[0] - lim, c[0] + lim); ax.set_ylim(c[1] - lim, c[1] + lim); ax.set_zlim(c[2] - lim, c[2] + lim)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=11); ax.set_axis_off()
ORANGE, BLUE, GREY = (1.0, 0.6, 0.15), (0.2, 0.45, 0.9), (0.35, 0.35, 0.4, 0.9)
TEAL = (0.1, 0.7, 0.7)
GREEN, FLOOR, RED = (0.25, 0.5, 0.3, 0.35), (0.8, 0.75, 0.65, 0.35), (0.85, 0.2, 0.2)
def robot(angle):                # the two pieces and the servo as mounted, at the walking stance
    return tris(tray, ORANGE) + tris(tilt(servo), GREY) + tris(tilt(place_finger(finger, angle)), BLUE) + tris(tilt(place_finger(cap, angle)), TEAL)
def robot_p(angle, obj=None):    # the same with the body pitched for pick-up; the tray's level frame is then level again
    both = lambda sh: pitch(tilt(sh))
    return (tris(pitch(tray), ORANGE) + tris(both(servo), GREY) + tris(both(place_finger(finger, angle)), BLUE)
            + tris(both(place_finger(cap, angle)), TEAL)
            + (tris(both(obj), RED) if obj is not None else []))
fig = plt.figure(figsize=(18, 12))
ax = fig.add_subplot(2, 3, 1, projection="3d")
draw(ax, robot(OPEN) + tris(board, GREEN) + tris(floor_at(-STANCE), FLOOR) + tris(thing(EDGE_X + 30, 0, -STANCE), RED), 3, -90,
     "1. walking: tray tilted %.0f deg up, edge %.0f mm off the floor" % (TILT, edge_stance), c=(55, 0, -25), lim=98)
ax = fig.add_subplot(2, 3, 2, projection="3d")
draw(ax, robot_p(GATE, thing(EDGE_X + 8, 0)) + tris(pitch(board), GREEN) + tris(floor_at(floor_p), FLOOR), 3, -90,
     "2. tail pitched %.0f deg down: tray flat on the floor, finger across as a gate, lunge back" % TILT, c=(55, 0, -25), lim=98)
ax = fig.add_subplot(2, 3, 3, projection="3d")
draw(ax, robot_p(GATE, thing(EDGE_X + 8, 0)), 30, -50, "the same pose, seen from behind the robot", c=(108, 8, -48), lim=60)
ax = fig.add_subplot(2, 3, 4, projection="3d")
draw(ax, robot_p(CLOSED, thing(TRAY_X0 + 8, 16)), 30, -50, "3. finger closes: object enclosed against the walls; then pitch back up", c=(108, 8, -48), lim=60)
ax = fig.add_subplot(2, 3, 5, projection="3d")
draw(ax, robot(GATE) + tris(board, GREEN), 89, -90, "from above (BACK of the robot to the right)", c=(60, 8, -22), lim=98)
ax = fig.add_subplot(2, 3, 6, projection="3d")
draw(ax, tris(tray, ORANGE) + tris(finger.translate((60, -70, ZF)), BLUE) + tris(cap.translate((40, -70, ZF)), TEAL), 30, -50, "the three printed pieces", c=(85, 0, -20), lim=75)
fig.suptitle("Scoop and finger for the BACK of the rev D board, mounted on top; first print is a fit check.  Orange = tray piece, blue = finger, teal = horn cap, "
             "grey = finger servo (shaft down), red = object, green = main board, beige = floor.", fontsize=12)
fig.tight_layout(); fig.savefig("scoop_for_revD.png", dpi=80)
