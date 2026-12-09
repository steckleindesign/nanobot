"""Dual camera bracket for the sensor deck: CONCEPT ONLY, not for printing.
One printed piece: a plate tilted 10 deg down, standing just ahead of the deck's front edge, carried by
two arms that are clamped under the Pi's two FRONT mounting screws (the M2.5 screws that go through the
Pi into the deck standoffs). No extra holes in the deck, nothing threaded into the nylon: the Pi screws
go into the metal standoffs, the cameras are held with M2 screws and nuts behind the plate.
Raspberry Pi AI Camera on the left, Adafruit MLX90640 breakout on the right (seen from the front).
Camera board sizes and hole patterns are nominal figures, NOT measured: AI Camera 25 x 24 mm with holes
21 x 12.5 mm; MLX90640 breakout 25.4 x 17.8 mm with holes 20.32 x 12.7 mm.
Run: uv run --with cadquery --with matplotlib --with numpy python concept_cam.py -> concept_cam.png, .step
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
PI_TOP = 11.0 + 1.4                            # socket stack + Pi board thickness (nominal)
ARM_W, ARM_T = 6.0, 3.0
PLATE_T, PLATE_Z0, PLATE_Z1 = 2.5, 5.0, 28.5   # stays under the 29 mm limit set by the lidar's scan plane
PLATE_X = 5.0                                  # plate's back face at its bottom edge, ahead of the deck edge
BOSS = 2.5                                     # stand-off of each camera board from the plate (parts on the back)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def tilt(w):                                   # lean the top forward about the plate's bottom edge
    return w.rotate((PLATE_X, 0, PLATE_Z0), (PLATE_X, 1, PLATE_Z0), TILT)

# cameras: (name, board width, board height, hole dx, hole dy, centre y, lens diameter, lens length)
CAMS = [("ai", 25.0, 24.0, 21.0, 12.5, 15.5, 9.0, 9.0), ("mlx", 25.4, 17.8, 20.32, 12.7, 44.5, 9.3, 7.0)]
ZC = (PLATE_Z0 + PLATE_Z1) / 2 + 0.5
plate = box(PLATE_X, PLATE_X + PLATE_T, -2.0, 62.0, PLATE_Z0, PLATE_Z1)
boards = None
for name, bw, bh, dx, dy, yc, ld, ll in CAMS:
    # window behind the board so its rear parts and cable have room; bosses and M2 holes at the corners
    plate = plate.cut(box(PLATE_X - 1, PLATE_X + PLATE_T + 1, yc - dx / 2 + 3.2, yc + dx / 2 - 3.2, ZC - bh / 2 + 1.5, ZC + bh / 2 - 1.5))
    for sy in (-1, 1):
        for sz in (-1, 1):
            hy, hz = yc + sy * dx / 2, ZC + sz * dy / 2
            plate = plate.union(cq.Workplane("YZ").circle(2.4).extrude(BOSS).translate((PLATE_X + PLATE_T, hy, hz)))
            plate = plate.cut(cq.Workplane("YZ").circle(1.1).extrude(PLATE_T + BOSS + 2).translate((PLATE_X - 1, hy, hz)))
    b = box(PLATE_X + PLATE_T + BOSS, PLATE_X + PLATE_T + BOSS + 1.6, yc - bw / 2, yc + bw / 2, ZC - bh / 2, ZC + bh / 2)
    b = b.union(cq.Workplane("YZ").circle(ld / 2).extrude(ll).translate((PLATE_X + PLATE_T + BOSS + 1.6, yc, ZC)))
    boards = b if boards is None else boards.union(b)
plate, boards = tilt(plate), tilt(boards)

arms = None
for y in PI_HOLES_Y:
    a = box(PI_HOLE_X - 3.5, PLATE_X + 1.5, y - ARM_W / 2, y + ARM_W / 2, PI_TOP, PI_TOP + ARM_T)
    a = a.cut(cq.Workplane("XY").circle(1.4).extrude(ARM_T + 2).translate((PI_HOLE_X, y, PI_TOP - 1)))     # M2.5 clearance
    # gusset from the arm down/up the plate so the plate cannot nod
    g = (cq.Workplane("XZ").polyline([(PLATE_X - 9, PI_TOP), (PLATE_X + 1.0, PLATE_Z0 + 1), (PLATE_X + 1.5, PI_TOP)]).close()
         .extrude(ARM_W).translate((0, y + ARM_W / 2, 0)))
    a = a.union(g)
    arms = a if arms is None else arms.union(a)
bracket = plate.union(arms)
assert bracket.val().isValid()

# surroundings, for the picture only
deck = box(-45, 0, 0, 60, -1.6, 0).union(box(-45, -15, -2.5, 62.5, -1.6, 0))
pi = box(-45, -15, -2.5, 62.5, 11.0, PI_TOP)
standoffs = None
for y in PI_HOLES_Y:
    s = cq.Workplane("XY").circle(2.5).extrude(11.0).translate((PI_HOLE_X, y, 0))
    standoffs = s if standoffs is None else standoffs.union(s)
qwiic = box(-6.6, 0, 35, 41, 0, 3).union(box(-6.6, 0, 43.5, 49.5, 0, 3)).union(box(-6.6, 0, 52, 58, 0, 3))
header = box(-8.8, -3.7, 4.7, 30.2, 0, 8.5)
cq.exporters.export(bracket, "concept_cam.step")
bb = bracket.val().BoundingBox()
print("bracket %.1f x %.1f x %.1f mm, top at z = %.1f mm above the deck, volume %.0f mm3" % (bb.xlen, bb.ylen, bb.zlen, bb.zmax, bracket.val().Volume()))
bt = boards.val().BoundingBox(); print("camera tops at z = %.1f mm, lens fronts at x = %.1f mm ahead of the deck edge" % (bt.zmax, bt.xmax))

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
fig = plt.figure(figsize=(16, 11.5))
views = (("on the deck, from the front left", 20, -35, True, True), ("on the deck, from the side", 4, -90, True, True),
         ("on the deck, from behind", 28, 150, True, True), ("printed part alone", 20, -35, False, False))
for k, (title, elev, azim, with_scene, with_cams) in enumerate(views):
    ax = fig.add_subplot(2, 2, k + 1, projection="3d")
    draw(ax, tris(bracket, ORANGE) + (scene if with_scene else []) + (tris(boards, BLUE) if with_cams else []), elev, azim, title)
fig.suptitle("Dual camera bracket: CONCEPT ONLY. Orange = one printed piece, clamped under the Pi's two front screws; blue = AI Camera (left) and MLX90640 (right), "
             "tilted 10 deg down.\nGreen = deck and Pi, grey = standoffs, jumper header, Qwiic sockets. Nominal camera dimensions; not for printing.", fontsize=11)
fig.tight_layout(); fig.savefig("concept_cam.png", dpi=95)
