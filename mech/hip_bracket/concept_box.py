"""Hip-to-knee bracket: CONCEPT ONLY, to show the idea. Every servo dimension here is a nominal
micro-servo figure from memory, not measured on the MG92B, and the relative position of the two
servos is read off one photo. Do not print from this.
Run: uv run --with cadquery --with matplotlib --with numpy python concept.py   -> concept.png, concept.step
Axes: x = outward from the body, y = toward the robot's front, z = up. Hip axis = the z axis."""
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

L, W, H = 22.8, 12.2, 22.7            # servo body: length, width, case height (placeholder)
EAR_LEN, EAR_T, EAR_DROP = 32.3, 2.5, 4.3
SHAFT_OFF, HOLE_SP = 5.9, 27.8
COXA, KZ, KY = 20.0, -10.0, 8.0       # knee axis: 20 mm outboard (as the firmware assumes); height and face position are guesses
T, c = 3.0, 0.3

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

eo = (EAR_LEN - L) / 2
# hip servo: shaft up at the origin, body running fore-aft
hip = (box(-W/2, W/2, -SHAFT_OFF, L - SHAFT_OFF, -H, 0)
       .union(box(-W/2, W/2, -SHAFT_OFF - eo, L - SHAFT_OFF + eo, -EAR_DROP - EAR_T, -EAR_DROP))
       .union(cq.Workplane("XY").circle(5.8).extrude(4)).union(cq.Workplane("XY").circle(2.4).extrude(8)))
# knee servo: shaft pointing forward (+y), body hanging down
kz1 = KZ + SHAFT_OFF; kz0 = kz1 - L
knee = (box(COXA - W/2, COXA + W/2, KY - H, KY, kz0, kz1)
        .union(box(COXA - W/2, COXA + W/2, KY - EAR_DROP - EAR_T, KY - EAR_DROP, kz0 - eo, kz1 + eo))
        .union(cq.Workplane("XZ").circle(5.8).extrude(-4).translate((COXA, KY, KZ)))
        .union(cq.Workplane("XZ").circle(2.4).extrude(-8).translate((COXA, KY, KZ))))

ear_z = -EAR_DROP - EAR_T             # hip ears rest on the collar here
ear_y = KY - EAR_DROP - EAR_T         # knee ears rest on the face plate here
y_back = -SHAFT_OFF - eo - 1.0
collar = box(-W/2 - T, W/2 + T, y_back, L - SHAFT_OFF + eo + 1.0, ear_z - 9.0, ear_z)
plate = box(COXA - W/2 - T, COXA + W/2 + T, ear_y - T, ear_y, kz0 - eo - 1.0, kz1 + eo + 1.0)
spine = box(W/2 + T, COXA - W/2 - c, y_back, ear_y, ear_z - 9.0, kz1 + eo + 1.0)
shelf = box(W/2 + T, COXA + W/2 + T, y_back, ear_y, kz1 + c + 0.2, kz1 + eo + 1.0)
bracket = collar.union(plate).union(spine).union(shelf)
bracket = bracket.cut(box(-W/2 - c, W/2 + c, -SHAFT_OFF - c, L - SHAFT_OFF + c, -H - 5, 5))               # hip body pocket
bracket = bracket.cut(box(-W/2 - c, W/2 + c, -SHAFT_OFF - eo - c, L - SHAFT_OFF + eo + c, ear_z, 5))       # room for the hip ears
bracket = bracket.cut(box(COXA - W/2 - c, COXA + W/2 + c, KY - H - 5, KY + 5, kz0 - c, kz1 + c))           # knee body window
for y in (-SHAFT_OFF + L/2 - HOLE_SP/2, -SHAFT_OFF + L/2 + HOLE_SP/2):                                    # 2 screws down through the hip ears
    bracket = bracket.cut(cq.Workplane("XY").circle(0.85).extrude(30).translate((0, y, -25)))
for z in ((kz0 + kz1)/2 - HOLE_SP/2, (kz0 + kz1)/2 + HOLE_SP/2):                                           # 2 screws through the knee ears
    bracket = bracket.cut(cq.Workplane("XZ").circle(0.85).extrude(30).translate((COXA, 15, z)))
assert bracket.val().isValid()
cq.exporters.export(bracket, "concept.step")

def tris(shape, colour, tol=0.15):
    v, f = shape.val().tessellate(tol)
    P = np.array([[v[i].x, v[i].y, v[i].z] for i in range(len(v))])
    return [(P[list(t)], colour) for t in f]

light = np.array([0.35, -0.5, 0.8]); light /= np.linalg.norm(light)
def draw(ax, parts, elev, azim, title):
    polys, cols = [], []
    for tri, col in parts:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        s = 0.55 + 0.45 * abs(float(np.dot(n / nn, light)))
        polys.append(tri); cols.append((col[0] * s, col[1] * s, col[2] * s, 1.0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="none"))      # one collection: depth-sorted together
    ax.set_xlim(-16, 36); ax.set_ylim(-22, 30); ax.set_zlim(-42, 10); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=10); ax.set_axis_off()

BLUE, ORANGE = (0.35, 0.55, 0.95), (1.0, 0.6, 0.15)
fig = plt.figure(figsize=(16, 6.4))
views = (("with both servos, seen from the front and outside", 22, 50, True), ("with both servos, seen from behind and outside", 22, -50, True), ("the printed part alone, from the front and outside", 22, 50, False))
for k, (title, elev, azim, with_servos) in enumerate(views):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    parts = tris(bracket, ORANGE) + ((tris(hip, BLUE) + tris(knee, BLUE)) if with_servos else [])
    draw(ax, parts, elev, azim, title)
fig.suptitle("Hip-to-knee bracket: CONCEPT ONLY. Orange = one printed part, blue = hip servo (shaft up) and knee servo (shaft forward).\n"
             "Placeholder servo dimensions and positions; not for printing.", fontsize=11)
fig.tight_layout(); fig.savefig("concept.png", dpi=105)
bb = bracket.val().BoundingBox(); print("bracket %.0f x %.0f x %.0f mm, volume %.0f mm3" % (bb.xlen, bb.ylen, bb.zlen, bracket.val().Volume()))
