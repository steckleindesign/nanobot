"""Microbot (MG958 quadruped) hip-to-knee bracket, rev B (2026-12-11; rev A 2026-12-05). Same layout as Nanobot's rev C bracket
(mech/hip_bracket/hip_bracket.py), scaled to a standard-size servo with FOUR ear holes (two per ear) and M3 screws + nuts.

Servo dimensions measured by Paul on an MG958, 2026-12-06. Ear holes are 4.5 mm; the screws are M3 with a washer
under the head on the ear side (an M3 head alone barely covers a 4.5 mm hole).

Rev B (Paul's fit check of the rev A PLA print, 2026-12-11): the ear holes line up, but the servo body would not
slide in between the tabs: the pocket along the servo's length is 0.5 mm longer now (0.25 mm at each end). Hole
positions are unchanged.

Layout: hip shaft vertical, knee servo standing on end beside the hip servo with its shaft at the upper end, both
shafts in the same top corner, knee body centred front-to-back on the hip body. Two hands: A and its mirror B.

Run: uv run --with cadquery --with matplotlib --with numpy python hip_bracket_mg958.py
Axes: x = outward from the body, y = the way the knee shaft points, z = up. Hip axis = z axis,
z = 0 = top of the hip servo's case."""

import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# ---- MG958, measured by Paul 2026-12-06 ----
L, W, HC = 39.0, 19.5, 41.0        # body length, width, bottom to the flat top of the case
EAR_LEN, EAR_T = 53.0, 3.5         # tip to tip across the ears, ear thickness
EAR_DROP = HC - 33.5               # ear underside is 30 up, ear 3.5 thick ->              # case top down to the ear's top face (ear underside is 20.5 up)
HOLE_SP, HOLE_D = 47.5, 4.5        # ear holes along the servo
HOLE_AX = 10.0                     # the two holes of one ear are this far apart across the servo
OFF = 9.0                          # shaft centre from the nearer short end
CASING_H, SPLINE_H = 1.0, 5.0      # round casing and spline tip above the case top
# ---- layout ----
COXA = 28.0                        # hip axis -> knee axis
HIP_LONG = -1                      # +1: the hip servo's long end points the way the knee shaft points; -1: the other way
T, c = 5.0, 0.3                    # tab thickness; clearance to the servo bodies
CL = c + 0.25                      # clearance at each END of a servo body (rev B: pocket 0.5 mm longer in total)
M2_CLEAR = 3.4                     # M3 clearance (name kept from the Nanobot script)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

eo = (EAR_LEN - L) / 2
hy0, hy1 = (-OFF, L - OFF) if HIP_LONG > 0 else (-(L - OFF), OFF)
yc = (hy0 + hy1) / 2
hip = (box(-W/2, W/2, hy0, hy1, -HC, 0)
       .union(box(-W/2, W/2, hy0 - eo, hy1 + eo, -EAR_DROP - EAR_T, -EAR_DROP))
       .union(cq.Workplane("XY").circle(6.5).extrude(CASING_H)).union(cq.Workplane("XY").circle(3.0).extrude(SPLINE_H)))
KY = yc + HC / 2                   # knee case top (shaft side) so the knee body is centred on the hip body
MARGIN = 2.5                       # tab material beyond the ear tip (web around the outer M3 holes)
KNEE_DROP = eo + MARGIN            # ear overhang + tab margin: the top of the bracket stays level with the hip case top
kz1 = -KNEE_DROP; kz0 = kz1 - L; KZ = kz1 - OFF   # shaft at the upper end
knee = (box(COXA - W/2, COXA + W/2, KY - HC, KY, kz0, kz1)
        .union(box(COXA - W/2, COXA + W/2, KY - EAR_DROP - EAR_T, KY - EAR_DROP, kz0 - eo, kz1 + eo))
        .union(cq.Workplane("XZ").circle(6.5).extrude(-CASING_H).translate((COXA, KY, KZ)))
        .union(cq.Workplane("XZ").circle(3.0).extrude(-SPLINE_H).translate((COXA, KY, KZ))))

ez = -EAR_DROP - EAR_T             # hip ears rest on the horizontal tabs at this height
ey = KY - EAR_DROP - EAR_T         # knee ears rest on the vertical tabs at this y
ya, yb = hy0 - eo - MARGIN, hy1 + eo + MARGIN
za, zb = kz0 - eo - MARGIN, kz1 + eo + MARGIN
xs0, xs1 = W/2 + c, COXA - W/2 - c                # the spine lives in the gap between the two servo bodies
hip_rail  = box(xs0, xs1, ya, yb, ez - T, ez)
hip_tabs  = box(-W/2, xs1, ya, hy0 - CL, ez - T, ez).union(box(-W/2, xs1, hy1 + CL, yb, ez - T, ez))
knee_rail = box(xs0, xs1, ey - T, ey, za, zb)
knee_tabs = box(xs0, COXA + W/2, ey - T, ey, kz1 + CL, zb).union(box(xs0, COXA + W/2, ey - T, ey, za, kz0 - CL))
def gusset(y_far):                 # triangle in the y-z plane under the hip rail, as thick as the spine
    y_near = ey - T if y_far < ey else ey
    pts = [(y_near, ez - T), (y_far, ez - T), (y_near, ez - T - 24.0)]
    return cq.Workplane("YZ").polyline(pts).close().extrude(xs1 - xs0).translate((xs0, 0, 0))
bracket = hip_rail.union(hip_tabs).union(knee_rail).union(knee_tabs).union(gusset(ya))
if yb - ey > 6.0:
    bracket = bracket.union(gusset(yb))
HIP_HOLES = [(sx * HOLE_AX/2, yc + sy * HOLE_SP/2) for sx in (-1, 1) for sy in (-1, 1)]
KNEE_HOLES = [(COXA + sx * HOLE_AX/2, (kz0 + kz1)/2 + sz * HOLE_SP/2) for sz in (-1, 1) for sx in (-1, 1)]
for x, y in HIP_HOLES:             # hip: 2 vertical screws
    bracket = bracket.cut(cq.Workplane("XY").circle(M2_CLEAR/2).extrude(60).translate((x, y, -50)))
for x, z in KNEE_HOLES:            # knee: 2 screws along y
    bracket = bracket.cut(cq.Workplane("XZ").circle(M2_CLEAR/2).extrude(100).translate((x, 50, z)))
assert bracket.val().isValid()
assert len(bracket.val().Solids()) == 1, "bracket is not one piece"
assert bracket.intersect(hip).val().Volume() < 1e-6 and bracket.intersect(knee).val().Volume() < 1e-6, "bracket overlaps a servo"
assert hip.intersect(knee).val().Volume() < 1e-6, "servos overlap"

mirror = bracket.mirror("XZ")
for name, part in (("A", bracket), ("B_mirror", mirror)):
    cq.exporters.export(part, "microbot_hip_bracket_revB_%s.step" % name)
    cq.exporters.export(part, "microbot_hip_bracket_revB_%s.stl" % name, tolerance=0.01, angularTolerance=0.1)
bb = bracket.val().BoundingBox()
print("bracket %.1f x %.1f x %.1f mm (x out, y fore-aft, z up), volume %.0f mm3 = about %.1f g in PLA" % (bb.xlen, bb.ylen, bb.zlen, bracket.val().Volume(), bracket.val().Volume() * 1.24e-3))
print("spine %.1f mm thick in the %.1f mm gap; tabs %.1f mm thick" % (xs1 - xs0, COXA - W, T))
print("hip axis -> knee axis: %.1f mm out, knee axis %.1f mm below the hip case top, knee shaft face at y = %.2f (hip axis at y = 0)" % (COXA, -KZ, KY))
print("web around the upper knee hole: %.2f mm above, %.2f mm below" % (zb - KNEE_HOLES[-1][1] - M2_CLEAR/2, KNEE_HOLES[-1][1] - M2_CLEAR/2 - (kz1 + CL)))
print("servo pocket: %.2f mm long for a %.1f mm body (rev A: %.2f)" % (L + 2 * CL, L, L + 2 * c))
print("hip holes (x, y):", [(round(x, 2), round(y, 2)) for x, y in HIP_HOLES], " knee holes (x, z):", [(round(x, 2), round(z, 2)) for x, z in KNEE_HOLES])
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
    ax.set_xlim(-22, 64); ax.set_ylim(yc - 43, yc + 43); ax.set_zlim(-66, 20); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=11); ax.set_axis_off()
BLUE, RED, ORANGE = (0.35, 0.55, 0.95), (0.95, 0.4, 0.35), (1.0, 0.6, 0.15)
fig = plt.figure(figsize=(16, 16))
views = (("with servos, from the knee-shaft side and outside", 22, 55, True), ("with servos, from the other side", 22, -55, True),
         ("with servos, from below", -35, 55, True), ("with servos, from above", 60, 20, True),
         ("printed part alone, same view as top left", 22, 55, False), ("printed part alone, from the other side", 22, -55, False))
for k, (title, elev, azim, with_servos) in enumerate(views):
    ax = fig.add_subplot(3, 2, k + 1, projection="3d")
    draw(ax, tris(bracket, ORANGE) + ((tris(hip, BLUE) + tris(knee, RED)) if with_servos else []), elev, azim, title)
fig.suptitle("Microbot hip-to-knee bracket rev B, MG958 (hand A; hand B is its mirror image). Orange = printed piece, blue = hip servo (shaft up), "
             "red = knee servo (on end, shaft at its upper end).\nFrom Paul's MG958 measurements of 2026-12-06. Eight M3 x 12 screws + washers + nuts.", fontsize=12)
fig.tight_layout(); fig.savefig("microbot_hip_bracket_revB.png", dpi=80)
