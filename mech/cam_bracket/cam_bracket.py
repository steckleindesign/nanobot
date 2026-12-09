"""Dual camera bracket for the sensor deck, rev B (2026-12-02): printable try for an FDM fit check.
One printed piece: a front plate tilted 10 deg down, ahead of the deck's front edge, on two arms that
are clamped under the Pi's two FRONT M2.5 screws.
Rev B layout (Paul, 2026-12-02): the camera boards sit BEHIND the plate, so from the front only the
lenses come through its windows. Each board is screwed to four short posts on the plate's back face:
screws go in from the front, nuts sit behind the board. Raspberry Pi AI Camera on the left (seen from
the front), Adafruit MLX90640 on the right.
Dimensions used: AI Camera from the product brief (25 x 23.862 mm, holes 21 x 12.5 mm, upper row 2 mm
below the top edge, lens block centred on the lower row), M2 screws (Paul tried one). MLX: holes
20 x 12.5 mm and about 2.8 mm -> M2.5 screws (Paul measured). AI lens sticks out about 7 mm, MLX can a
little less, board backs 1-2 mm (Paul). NOMINAL, not measured: board outlines of the MLX, size of the AI
lens block, Qwiic socket positions on the MLX, the Pi's height above the deck.
Run: uv run --with cadquery --with matplotlib --with numpy python cam_bracket.py -> cam_bracket_revB.png, .step, .stl
Axes: x = forward (0 = deck front edge), y = across the deck (0..60), z = up (0 = deck top face)."""
import math
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

TILT = 10.0
PI_HOLE_X, PI_HOLES_Y = -18.5, (1.0, 59.0)     # the Pi's two front holes (deck/gen_pcb.py PI_HOLES)
PI_FRONT = -15.0                               # front edge of the Pi board
PI_TOP = 11.0 + 1.4                            # socket stack + Pi board thickness (nominal)
ARM_W, ARM_T = 6.0, 3.0
STRIP_W = 3.0                                  # the arms run forward as narrow strips outside the camera boards
PLATE_T, PLATE_Z0, PLATE_Z1 = 2.5, 5.0, 28.5   # stays under the 29 mm limit set by the lidar's scan plane
PLATE_X = 8.0                                  # plate's back face at its bottom edge, ahead of the deck edge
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
plate = plate.union(box(PLATE_X, PLATE_X + PLATE_T, -2.0, 31.2, AI_Z0, PLATE_Z0))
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
for y, side in zip(PI_HOLES_Y, (-1, 1)):
    a = box(PI_HOLE_X - 3.5, PI_HOLE_X + 4.5, y - ARM_W / 2, y + ARM_W / 2, PI_TOP, PI_TOP + ARM_T)
    a = a.cut(cq.Workplane("XY").circle(1.4).extrude(ARM_T + 2).translate((PI_HOLE_X, y, PI_TOP - 1)))     # M2.5 clearance
    ya, yb = (y - ARM_W / 2, y - ARM_W / 2 + STRIP_W) if side < 0 else (y + ARM_W / 2 - STRIP_W, y + ARM_W / 2)
    a = a.union(box(PI_HOLE_X + 3.5, PLATE_X + 2.5, ya, yb, PI_TOP, PI_TOP + ARM_T))
    a = a.union(box(PI_FRONT + 1.5, PLATE_X + 2.5, ya, yb, PI_TOP - 3.0, PI_TOP))     # deeper once clear of the Pi
    g = (cq.Workplane("XZ").polyline([(PLATE_X - 11, PI_TOP - 3.0), (PLATE_X + 1.0, PLATE_Z0 + 1), (PLATE_X + 2.0, PI_TOP - 3.0)]).close()
         .extrude(STRIP_W).translate((0, yb, 0)))
    a = a.union(g)
    arms = a if arms is None else arms.union(a)
bracket = plate.union(arms)
assert bracket.val().isValid()
assert bracket.intersect(boards).val().Volume() < 1e-3, "bracket overlaps a camera"

# surroundings, for the picture only
deck = box(-45, 0, 0, 60, -1.6, 0).union(box(-45, -15, -2.5, 62.5, -1.6, 0))
pi = box(-45, -15, -2.5, 62.5, 11.0, PI_TOP)
standoffs = None
for y in PI_HOLES_Y:
    s = cq.Workplane("XY").circle(2.5).extrude(11.0).translate((PI_HOLE_X, y, 0))
    standoffs = s if standoffs is None else standoffs.union(s)
qwiic = box(-6.6, 0, 35, 41, 0, 3).union(box(-6.6, 0, 43.5, 49.5, 0, 3)).union(box(-6.6, 0, 52, 58, 0, 3))
header = box(-8.8, -3.7, 4.7, 30.2, 0, 8.5)
assert len(bracket.val().Solids()) == 1
cq.exporters.export(bracket, "cam_bracket_revB.step")
cq.exporters.export(bracket, "cam_bracket_revB.stl", tolerance=0.01, angularTolerance=0.1)
bb = bracket.val().BoundingBox()
print("bracket %.1f x %.1f x %.1f mm, top at z = %.1f mm above the deck, volume %.0f mm3" % (bb.xlen, bb.ylen, bb.zlen, bb.zmax, bracket.val().Volume()))
bt = boards.val().BoundingBox(); print("camera tops at z = %.1f mm, lens fronts at x = %.1f mm ahead of the deck edge, plate front at x = %.1f, board backs at x = %.1f" % (bt.zmax, bt.xmax, bb.xmax, bt.xmin))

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
scene = tris(deck, DGREEN) + tris(pi, GREEN) + tris(standoffs, GREY) + tris(qwiic, GREY) + tris(header, GREY)
fig = plt.figure(figsize=(16, 17))
views = (("on the deck, from the front left", 20, -35, True, True), ("on the deck, from the side", 4, -90, True, True),
         ("straight from the front: only lenses and screw holes show", 6, 0, True, True), ("on the deck, from behind", 28, 150, True, True),
         ("printed part alone, from the front", 20, -35, False, False), ("printed part alone, from behind", 25, 150, False, False))
for k, (title, elev, azim, with_scene, with_cams) in enumerate(views):
    ax = fig.add_subplot(3, 2, k + 1, projection="3d")
    draw(ax, tris(bracket, ORANGE) + (scene if with_scene else []) + (tris(boards, BLUE) if with_cams else []), elev, azim, title)
fig.suptitle("Dual camera bracket rev B (first fit-check print). Orange = one printed piece, clamped under the Pi's two front screws; blue = AI Camera (left) and MLX90640 (right), "
             "mounted BEHIND the plate, tilted 10 deg down.\nGreen = deck and Pi, grey = standoffs, jumper header, Qwiic sockets. Hole patterns are real; board outlines nominal.", fontsize=11)
fig.tight_layout(); fig.savefig("cam_bracket_revB.png", dpi=95)
