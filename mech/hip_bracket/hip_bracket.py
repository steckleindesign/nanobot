"""Hip-to-knee bracket for the MG92B leg, rev C (2026-12-02). REAL design from Paul's caliper
measurements; replaces the bent sheet-metal strip. Check the picture against the robot before ordering.

One printed piece (L shape, as in concept_L): a spine in the gap between the two servo bodies, two
horizontal tabs under the hip servo's ears, two vertical tabs behind the knee servo's ears, two gussets.
Four M2 screws through the servo ears and the tabs, plain M2 nuts on the far side (no threads in nylon).

Layout (Paul, 2026-12-02): hip shaft vertical, knee shaft along the robot's front-back direction, knee
servo standing on end beside the hip servo, centred front-to-back on the hip servo. Left legs mirror
right legs -> two hands, A and B.
Rev B (Paul, same day): the knee shaft is at the UPPER end of the knee servo; HIP_LONG = +1 confirmed;
nothing of the bracket may stand above the top of the hip servo's case. The knee servo's own upper ear
overhangs its end by 4.25 mm, so the knee servo is set KNEE_DROP lower than "level with the hip case
top": its upper ear and the tab behind it then finish exactly at the hip case top.
COXA = 20 mm (hip axis to knee axis) is the value the firmware uses.
Rev C (Paul, same day): knee servo turned 180 deg about the vertical, so the knee shaft comes out of
the face nearest the hip shaft: both shafts in the same top corner. HIP_LONG = -1.

Run: uv run --with cadquery --with matplotlib --with numpy python hip_bracket.py
Axes: x = outward from the body, y = the way the knee shaft points, z = up. Hip axis = z axis,
z = 0 = top of the hip servo's case."""
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# ---- MG92B, measured by Paul 2026-12-02 ----
L, W, HC = 22.5, 12.0, 25.0        # body length, width, bottom to the flat top of the case
EAR_LEN, EAR_T = 31.0, 2.0         # tip to tip across the ears, ear thickness
EAR_DROP = HC - 22.5               # case top down to the ear's top face (ear underside is 20.5 up)
HOLE_SP, HOLE_D = 28.0, 2.0        # ear holes
OFF = 5.0                          # shaft centre from the nearer short end
CASING_H, SPLINE_H = 4.0, 9.0      # round casing and spline tip above the case top
# ---- layout ----
COXA = 20.0                        # hip axis -> knee axis
HIP_LONG = -1                      # rev C (Paul 2026-12-02: both shafts in the same corner).   +1: the hip servo's long end points the way the knee shaft points; -1: the other way
T, c = 4.0, 0.3                    # tab thickness; clearance to the servo bodies
M2_CLEAR = 2.3

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

eo = (EAR_LEN - L) / 2
hy0, hy1 = (-OFF, L - OFF) if HIP_LONG > 0 else (-(L - OFF), OFF)
yc = (hy0 + hy1) / 2
hip = (box(-W/2, W/2, hy0, hy1, -HC, 0)
       .union(box(-W/2, W/2, hy0 - eo, hy1 + eo, -EAR_DROP - EAR_T, -EAR_DROP))
       .union(cq.Workplane("XY").circle(5.9).extrude(CASING_H)).union(cq.Workplane("XY").circle(2.4).extrude(SPLINE_H)))
KY = yc + HC / 2                   # knee case top (shaft side) so the knee body is centred on the hip body
KNEE_DROP = eo + 1.0               # ear overhang + 1 mm of tab above the ear
kz1 = -KNEE_DROP; kz0 = kz1 - L; KZ = kz1 - OFF   # shaft at the upper end
knee = (box(COXA - W/2, COXA + W/2, KY - HC, KY, kz0, kz1)
        .union(box(COXA - W/2, COXA + W/2, KY - EAR_DROP - EAR_T, KY - EAR_DROP, kz0 - eo, kz1 + eo))
        .union(cq.Workplane("XZ").circle(5.9).extrude(-CASING_H).translate((COXA, KY, KZ)))
        .union(cq.Workplane("XZ").circle(2.4).extrude(-SPLINE_H).translate((COXA, KY, KZ))))

ez = -EAR_DROP - EAR_T             # hip ears rest on the horizontal tabs at this height
ey = KY - EAR_DROP - EAR_T         # knee ears rest on the vertical tabs at this y
ya, yb = hy0 - eo - 1.0, hy1 + eo + 1.0
za, zb = kz0 - eo - 1.0, kz1 + eo + 1.0
xs0, xs1 = W/2 + c, COXA - W/2 - c                # the spine lives in the gap between the two servo bodies
hip_rail  = box(xs0, xs1, ya, yb, ez - T, ez)
hip_tabs  = box(-W/2, xs1, ya, hy0 - c, ez - T, ez).union(box(-W/2, xs1, hy1 + c, yb, ez - T, ez))
knee_rail = box(xs0, xs1, ey - T, ey, za, zb)
knee_tabs = box(xs0, COXA + W/2, ey - T, ey, kz1 + c, zb).union(box(xs0, COXA + W/2, ey - T, ey, za, kz0 - c))
def gusset(y_far):                 # triangle in the y-z plane under the hip rail, as thick as the spine
    y_near = ey - T if y_far < ey else ey
    pts = [(y_near, ez - T), (y_far, ez - T), (y_near, ez - T - 14.0)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(xs1 - xs0).translate((xs0, 0, 0))
bracket = hip_rail.union(hip_tabs).union(knee_rail).union(knee_tabs).union(gusset(ya))
if yb - ey > 4.0:
    bracket = bracket.union(gusset(yb))
HIP_HOLES = [(0.0, yc - HOLE_SP/2), (0.0, yc + HOLE_SP/2)]
KNEE_HOLES = [(COXA, (kz0 + kz1)/2 - HOLE_SP/2), (COXA, (kz0 + kz1)/2 + HOLE_SP/2)]
for x, y in HIP_HOLES:             # hip: 2 vertical screws
    bracket = bracket.cut(cq.Workplane("XY").circle(M2_CLEAR/2).extrude(40).translate((x, y, -30)))
for x, z in KNEE_HOLES:            # knee: 2 screws along y
    bracket = bracket.cut(cq.Workplane("XZ").circle(M2_CLEAR/2).extrude(60).translate((x, 30, z)))
assert bracket.val().isValid()
assert len(bracket.val().Solids()) == 1, "bracket is not one piece"
assert bracket.intersect(hip).val().Volume() < 1e-6 and bracket.intersect(knee).val().Volume() < 1e-6, "bracket overlaps a servo"
assert hip.intersect(knee).val().Volume() < 1e-6, "servos overlap"

mirror = bracket.mirror("XZ")
for name, part in (("A", bracket), ("B_mirror", mirror)):
    cq.exporters.export(part, "hip_bracket_revC_%s.step" % name)
    cq.exporters.export(part, "hip_bracket_revC_%s.stl" % name, tolerance=0.01, angularTolerance=0.1)
bb = bracket.val().BoundingBox()
print("bracket %.1f x %.1f x %.1f mm (x out, y fore-aft, z up), volume %.0f mm3 = about %.1f g in PA12" % (bb.xlen, bb.ylen, bb.zlen, bracket.val().Volume(), bracket.val().Volume() * 1.01e-3))
print("spine %.1f mm thick in the %.1f mm gap; tabs %.1f mm thick" % (xs1 - xs0, COXA - W, T))
print("hip axis -> knee axis: %.1f mm out, knee axis %.1f mm below the hip case top, knee shaft face at y = %.2f (hip axis at y = 0)" % (COXA, -KZ, KY))
print("web around the upper knee hole: %.2f mm above, %.2f mm below" % (zb - KNEE_HOLES[1][1] - M2_CLEAR/2, KNEE_HOLES[1][1] - M2_CLEAR/2 - (kz1 + c)))
print("top of the bracket is %.2f mm above the hip case top (round casing top %.1f, spline tip %.1f)" % (bb.zmax, CASING_H, SPLINE_H))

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
    ax.set_xlim(-14, 40); ax.set_ylim(yc - 27, yc + 27); ax.set_zlim(-42, 12); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=11); ax.set_axis_off()
BLUE, RED, ORANGE = (0.35, 0.55, 0.95), (0.95, 0.4, 0.35), (1.0, 0.6, 0.15)
fig = plt.figure(figsize=(16, 16))
views = (("with servos, from the knee-shaft side and outside", 22, 55, True), ("with servos, from the other side", 22, -55, True),
         ("with servos, from below", -35, 55, True), ("with servos, from above", 60, 20, True),
         ("printed part alone, same view as top left", 22, 55, False), ("printed part alone, from the other side", 22, -55, False))
for k, (title, elev, azim, with_servos) in enumerate(views):
    ax = fig.add_subplot(3, 2, k + 1, projection="3d")
    draw(ax, tris(bracket, ORANGE) + ((tris(hip, BLUE) + tris(knee, RED)) if with_servos else []), elev, azim, title)
fig.suptitle("Hip-to-knee bracket rev C (hand A; hand B is its mirror image). Orange = printed piece, blue = hip servo (shaft up), "
             "red = knee servo (on end, shaft at its upper end).\nFrom Paul's MG92B measurements of 2026-12-02. Four M2 screws + nuts. Check against the robot before ordering.", fontsize=12)
fig.tight_layout(); fig.savefig("hip_bracket_revC.png", dpi=80)
