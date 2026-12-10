"""Dual camera bracket for the REV D board (2026-12-09), first fit-check print. Same camera plate as rev B
(cam_bracket.py, made for the sensor deck): plate tilted 10 deg down, both boards BEHIND it on four posts each,
Raspberry Pi AI Camera on the left seen from the front (M2), Adafruit MLX90640 on the right (M2.5).
What differs: it stands ON TOP of rev D on the board's two FRONT corner holes (2.2 mm, 52 mm apart, 4 mm in from
the front and side edges). Round feet with an M2 nut pocket on top; M2 x 8 screws come up from below (Paul: there
is room for the head under rev D). From each foot a tab goes outward to a strip along the board's side edge,
outside the camera boards, forward to the plate. The plate's bottom edge is level with the board's top face.
The scoop on the back corners balances it (mech/scoop/scoop.py).
NOMINAL, not measured: as rev B (MLX outline, AI lens block). Not checked: servo plugs in headers 4 and 10 beside
the tabs (tabs stay within 3.5 mm of the hole centre along the board, as the scoop's feet do).
Run: uv run --with cadquery --with matplotlib --with numpy python cam_bracket_revd.py -> cam_bracket_for_revD.png, .step, .stl
Axes: x = forward (0 = board front edge), y = across the board (0..60), z = up (0 = board TOP face)."""
import math
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

TILT = 10.0
HOLE_X, HOLES_Y = -4.0, (4.0, 56.0)           # rev D front corner holes
FOOT_D, FOOT_H = 7.0, 5.0
M2_CLEAR, NUT_AF, NUT_T = 2.3, 4.0, 1.6
STRIP_W, STRIP_H = 3.0, 5.0                    # strips along the board's side edges, outside the camera boards
PLATE_T, PLATE_Z0, PLATE_Z1 = 2.5, 5.0, 28.5   # stays under the 29 mm limit set by the lidar's scan plane
PLATE_X = 8.0                                  # plate's back face at its bottom edge, ahead of the board edge
BOSS = 1.5                                     # posts behind the plate; plate + post = 4 mm, so a 7 mm lens shows 3 mm
BOARD_T = 1.6

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl_x(d, length, x, y, z):                 # cylinder along +x starting at x
    return cq.Workplane("YZ").circle(d / 2).extrude(length).translate((x, y, z))

def tilt(w):                                   # lean the top forward about the plate's bottom edge
    return w.rotate((PLATE_X, 0, PLATE_Z0), (PLATE_X, 1, PLATE_Z0), TILT)

ZC = (PLATE_Z0 + PLATE_Z1) / 2 + 0.5           # centre of both hole patterns
XB = PLATE_X - BOSS                            # front face of the camera boards
# name, board width, hole dx, hole dy, centre y, board above / below the pattern centre, hole radius, post radius
CAMS = [("ai", 25.0, 21.0, 12.5, 15.5, 8.25, 15.61, 1.15, 2.4), ("mlx", 25.4, 20.0, 12.5, 44.5, 8.9, 8.9, 1.4, 2.8)]
plate = box(PLATE_X, PLATE_X + PLATE_T, -2.0, 62.0, PLATE_Z0, PLATE_Z1)
# the AI Camera half reaches lower, so a rail can close the lens window underneath (keeps the left arm's side of
# the plate tied to the rest at top AND bottom). Not on the MLX half: the deck's Qwiic sockets need the room.
AI_Z0 = 0.0
plate = plate.union(box(PLATE_X, PLATE_X + PLATE_T, -2.0, 62.0, AI_Z0, PLATE_Z0))   # full width on rev D: no Qwiic sockets below
boards = None
for name, bw, dx, dy, yc, up, dn, hr, br in CAMS:
    for sy in (-1, 1):
        for sz in (-1, 1):
            hy, hz = yc + sy * dx / 2, ZC + sz * dy / 2
            plate = plate.union(cyl_x(2 * br, BOSS, XB, hy, hz))
    for sy in (-1, 1):
        for sz in (-1, 1):
            plate = plate.cut(cyl_x(2 * hr, PLATE_T + BOSS + 2, XB - 1, yc + sy * dx / 2, ZC + sz * dy / 2))
    wx0, wx1 = XB - 1, PLATE_X + PLATE_T + 1
    b = box(XB - BOARD_T, XB, yc - bw / 2, yc + bw / 2, ZC - dn, ZC + up)
    if name == "ai":
        zl = ZC - dy / 2                       # lower hole row = lens centre line
        # window for the lens block (nominally 12.8 x 14.4 mm, centred on the lower hole row)
        plate = plate.cut(box(wx0, wx1, yc - 7.4, yc + 7.4, AI_Z0 + 2.5, PLATE_Z1 - 2.5))
        b = b.union(box(XB, XB + 4.5, yc - 6.4, yc + 6.4, zl - 7.2, zl + 7.2)).union(cyl_x(6.0, 7.0, XB, yc, zl))
    else:
        # window for the sensor can, plus a band at mid height for the two Qwiic sockets on the board's front
        plate = plate.cut(box(wx0, wx1, yc - 7.15, yc + 7.15, ZC - 5.5, ZC + 5.5))
        plate = plate.cut(box(wx0, wx1, yc - 13.3, yc + 13.3, ZC - 3.4, ZC + 3.4))
        b = b.union(cyl_x(9.3, 6.0, XB, yc, ZC))
        for sy in (-1, 1):
            b = b.union(box(XB, XB + 3.0, yc + sy * 10.6 - 2.1, yc + sy * 10.6 + 2.1, ZC - 3.0, ZC + 3.0))
    boards = b if boards is None else boards.union(b)
plate, boards = tilt(plate), tilt(boards)

arms = None
for y, side in zip(HOLES_Y, (-1, 1)):
    ya, yb = (-2.0, -2.0 + STRIP_W) if side < 0 else (62.0 - STRIP_W, 62.0)
    a = cq.Workplane("XY").circle(FOOT_D / 2).extrude(FOOT_H).translate((HOLE_X, y, 0))
    a = a.union(box(HOLE_X - FOOT_D / 2, HOLE_X + FOOT_D / 2, min(ya, y), max(yb, y), 0, STRIP_H))      # tab from the foot out to the strip
    a = a.union(box(HOLE_X - FOOT_D / 2, PLATE_X + 2.0, ya, yb, 0, STRIP_H))                           # strip forward to the plate
    g = (cq.Workplane("XZ").polyline([(PLATE_X - 9, STRIP_H), (PLATE_X + 1.5, STRIP_H + 9), (PLATE_X + 1.5, STRIP_H)]).close()
         .extrude(-STRIP_W).translate((0, ya, 0)))                                                     # gusset up the plate's back
    a = a.union(g)
    a = a.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(FOOT_H + 2).translate((HOLE_X, y, -1)))
    a = a.cut(cq.Workplane("XY").polygon(6, (NUT_AF + 0.3) / math.cos(math.pi / 6)).extrude(NUT_T + 0.4).translate((HOLE_X, y, FOOT_H - NUT_T - 0.2)))
    arms = a if arms is None else arms.union(a)
bracket = plate.union(arms)
assert bracket.val().isValid()
assert bracket.intersect(boards).val().Volume() < 1e-3, "bracket overlaps a camera"

# surroundings, for the picture only
deck = box(-60, 0, 0, 60, -1.6, 0)
assert len(bracket.val().Solids()) == 1
cq.exporters.export(bracket, "cam_bracket_for_revD.step")
cq.exporters.export(bracket, "cam_bracket_for_revD.stl", tolerance=0.01, angularTolerance=0.1)
bb = bracket.val().BoundingBox()
print("bracket %.1f x %.1f x %.1f mm, top at z = %.1f mm above the board top, volume %.0f mm3" % (bb.xlen, bb.ylen, bb.zlen, bb.zmax, bracket.val().Volume()))
bt = boards.val().BoundingBox(); print("camera tops at z = %.1f mm, lens fronts at x = %.1f mm ahead of the board edge, plate front at x = %.1f, board backs at x = %.1f" % (bt.zmax, bt.xmax, bb.xmax, bt.xmin))

def tris(shape, colour, tol=0.15):
    v, f = shape.val().tessellate(tol)
    P = np.array([[p.x, p.y, p.z] for p in v])
    return [(P[list(t)], colour) for t in f]
light = np.array([0.5, -0.4, 0.8]); light /= np.linalg.norm(light)
def draw(ax, parts, elev, azim, title):
    polys, cols = [], []
    for tri, col in parts:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        s = 0.55 + 0.45 * abs(float(np.dot(n / nn, light)))
        polys.append(tri); cols.append((col[0] * s, col[1] * s, col[2] * s, 1.0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="none"))
    ax.set_xlim(-40, 28); ax.set_ylim(-4, 64); ax.set_zlim(-20, 48); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=10); ax.set_axis_off()
ORANGE, GREEN, DGREEN, BLUE, GREY = (1.0, 0.6, 0.15), (0.35, 0.6, 0.4), (0.2, 0.45, 0.3), (0.35, 0.55, 0.95), (0.7, 0.7, 0.7)
scene = tris(deck, DGREEN)
fig = plt.figure(figsize=(16, 17))
views = (("on rev D, from the front left", 20, -35, True, True), ("on rev D, from the side", 4, -90, True, True),
         ("straight from the front: only lenses and screw holes show", 6, 0, True, True), ("on rev D, from behind", 28, 150, True, True),
         ("printed part alone, from the front", 20, -35, False, False), ("printed part alone, from behind", 25, 150, False, False))
for k, (title, elev, azim, with_scene, with_cams) in enumerate(views):
    ax = fig.add_subplot(3, 2, k + 1, projection="3d")
    draw(ax, tris(bracket, ORANGE) + (scene if with_scene else []) + (tris(boards, BLUE) if with_cams else []), elev, azim, title)
fig.suptitle("Dual camera bracket for the rev D board (first fit-check print). Orange = one printed piece on the board's two front corner holes; blue = AI Camera (left) and MLX90640 (right),\n"
             "mounted BEHIND the plate, tilted 10 deg down. Green = rev D board. Hole patterns are real; board outlines nominal.", fontsize=11)
fig.tight_layout(); fig.savefig("cam_bracket_for_revD.png", dpi=95)
