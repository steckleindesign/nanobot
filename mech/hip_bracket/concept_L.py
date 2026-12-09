"""Hip-to-knee bracket, simple version: CONCEPT ONLY. One printed piece = a spine with four tabs:
two horizontal tabs under the hip servo's ears, two vertical tabs behind the knee servo's ears,
and a triangular gusset on each side of the corner. Four screws with nuts.
Servo dimensions are nominal micro-servo figures from memory and the servo positions are read
off one photo. Do not print from this.
Run: uv run --with cadquery --with matplotlib --with numpy python concept_L.py -> concept_L.png, .step
Axes: x = outward from the body, y = toward the robot's front, z = up. Hip axis = the z axis."""
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

L, W, H = 22.8, 12.2, 22.7
EAR_LEN, EAR_T, EAR_DROP = 32.3, 2.5, 4.3
SHAFT_OFF, HOLE_SP = 5.9, 27.8
COXA, KZ, KY = 20.0, -10.0, 8.0
T, c = 4.0, 0.3                       # tab thickness; fit clearance

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

eo = (EAR_LEN - L) / 2
hip = (box(-W/2, W/2, -SHAFT_OFF, L - SHAFT_OFF, -H, 0)
       .union(box(-W/2, W/2, -SHAFT_OFF - eo, L - SHAFT_OFF + eo, -EAR_DROP - EAR_T, -EAR_DROP))
       .union(cq.Workplane("XY").circle(5.8).extrude(4)).union(cq.Workplane("XY").circle(2.4).extrude(8)))
kz1 = KZ + SHAFT_OFF; kz0 = kz1 - L
knee = (box(COXA - W/2, COXA + W/2, KY - H, KY, kz0, kz1)
        .union(box(COXA - W/2, COXA + W/2, KY - EAR_DROP - EAR_T, KY - EAR_DROP, kz0 - eo, kz1 + eo))
        .union(cq.Workplane("XZ").circle(5.8).extrude(-4).translate((COXA, KY, KZ)))
        .union(cq.Workplane("XZ").circle(2.4).extrude(-8).translate((COXA, KY, KZ))))

ez = -EAR_DROP - EAR_T                # hip ears rest on the horizontal tabs at this height
ey = KY - EAR_DROP - EAR_T            # knee ears rest on the vertical tabs at this y
ya, yb = -SHAFT_OFF - eo - 1.0, L - SHAFT_OFF + eo + 1.0
za, zb = kz0 - eo - 1.0, kz1 + eo + 1.0
xs0, xs1 = W/2 + c, COXA - W/2 - c    # the spine lives in the gap between the two servo bodies
hip_rail  = box(xs0, xs1, ya, yb, ez - T, ez)
hip_tabs  = box(-4.0, xs1, ya, -SHAFT_OFF - c, ez - T, ez).union(box(-4.0, xs1, L - SHAFT_OFF + c, yb, ez - T, ez))
knee_rail = box(xs0, xs1, ey - T, ey, za, zb)
knee_tabs = box(xs0, COXA + 4.0, ey - T, ey, kz1 + c, zb).union(box(xs0, COXA + 4.0, ey - T, ey, za, kz0 - c))
def gusset(y_far):                    # triangle in the y-z plane, as thick as the spine
    pts = [(ey - T if y_far < 0 else ey, ez - T), (y_far, ez - T), (ey - T if y_far < 0 else ey, ez - T - 14.0)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(xs1 - xs0).translate((xs0, 0, 0))
bracket = hip_rail.union(hip_tabs).union(knee_rail).union(knee_tabs).union(gusset(ya)).union(gusset(13.0))
for y in (-SHAFT_OFF + L/2 - HOLE_SP/2, -SHAFT_OFF + L/2 + HOLE_SP/2):            # hip: 2 vertical screws
    bracket = bracket.cut(cq.Workplane("XY").circle(1.1).extrude(30).translate((0, y, -25)))
for z in ((kz0 + kz1)/2 - HOLE_SP/2, (kz0 + kz1)/2 + HOLE_SP/2):                   # knee: 2 horizontal screws
    bracket = bracket.cut(cq.Workplane("XZ").circle(1.1).extrude(30).translate((COXA, 15, z)))
assert bracket.val().isValid()
assert bracket.intersect(hip).val().Volume() < 1e-6 and bracket.intersect(knee).val().Volume() < 1e-6, "bracket overlaps a servo"
cq.exporters.export(bracket, "concept_L.step")

def tris(shape, colour, tol=0.15):
    v, f = shape.val().tessellate(tol)
    P = np.array([[p.x, p.y, p.z] for p in v])
    return [(P[list(t)], colour) for t in f]

light = np.array([0.35, -0.5, 0.8]); light /= np.linalg.norm(light)
def draw(ax, parts, elev, azim, title):
    polys, cols = [], []
    for tri, col in parts:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        s = 0.55 + 0.45 * abs(float(np.dot(n / nn, light)))
        polys.append(tri); cols.append((col[0] * s, col[1] * s, col[2] * s, 1.0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="none"))
    ax.set_xlim(-16, 36); ax.set_ylim(-22, 30); ax.set_zlim(-42, 10); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=10); ax.set_axis_off()

BLUE, ORANGE = (0.35, 0.55, 0.95), (1.0, 0.6, 0.15)
fig = plt.figure(figsize=(16, 11.5))
views = (("with both servos, from the front and outside", 22, 50, True), ("with both servos, from behind and outside", 22, -50, True),
         ("printed part alone, from the front and outside", 22, 50, False), ("printed part alone, from behind and outside", 22, -50, False))
for k, (title, elev, azim, with_servos) in enumerate(views):
    ax = fig.add_subplot(2, 2, k + 1, projection="3d")
    draw(ax, tris(bracket, ORANGE) + ((tris(hip, BLUE) + tris(knee, BLUE)) if with_servos else []), elev, azim, title)
fig.suptitle("Hip-to-knee bracket, simple version: CONCEPT ONLY. Orange = one printed piece (spine, four tabs, two gussets), "
             "blue = hip servo (shaft up) and knee servo (shaft forward).\nPlaceholder servo dimensions and positions; not for printing.", fontsize=11)
fig.tight_layout(); fig.savefig("concept_L.png", dpi=95)
bb = bracket.val().BoundingBox()
print("simple bracket %.0f x %.0f x %.0f mm, volume %.0f mm3" % (bb.xlen, bb.ylen, bb.zlen, bracket.val().Volume()))
