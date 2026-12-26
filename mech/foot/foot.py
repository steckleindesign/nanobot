"""Printed foot for the MG92B leg, rev A (2026-12-04): FIRST DRAFT from Paul's three photos, to be checked.

Today's foot is a purple aluminium clamp-type servo arm: one long M2 screw runs sideways through the arm's pinch-bolt
hole and through the hole in the foot servo's LOWER ear, with a nut; the arm hangs down inside a black rubber sleeve
and its tip is about 40 mm below that screw. One screw only, so nothing but friction stops it turning.

This part keeps the single screw but cannot turn: its top is a fork that swallows the whole lower ear (2 mm thick,
12 mm wide, sticking 4.25 mm past the end of the servo case) and butts against the end of the case.
One M2 x 12 screw through fork and ear, M2 nut in a pocket on the back. No threads in the plastic. Below the fork it
narrows to an 8 mm round leg with a domed tip TIP_DROP = 40 mm below the screw, so a rubber sleeve still goes on.
The part is symmetric left to right: one shape for all four legs.

ASSUMED, not measured: (1) 40 mm is from the screw to the tip; (2) the leg goes down from the side of the ear that
faces the servo case (the back), as the purple arm does; (3) nothing on the shaft side of the ear is in the way of
the 2.3 mm front cheek and the screw head; (4) MG92B ear dimensions as measured for the hip bracket on 2026-12-02.

Run: uv run --with cadquery --with matplotlib --with numpy python foot.py
Axes: z = up, z = 0 = the end face of the servo case that the lower ear sticks out past. x = through the ear
(x = 0 the ear's shaft-side face, the case body lies on the +x side and a little on the -x side). y = across."""
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# ---- MG92B, from the hip bracket measurements ----
W, EAR_T, EAR_OUT = 12.0, 2.0, 4.25          # case width, ear thickness, ear length past the case end
HOLE_BELOW = 2.75                            # ear hole centre below the case end
CASE_FRONT, CASE_BACK = 2.5, 22.5            # case extends this far on the -x and +x side of the ear's front face
# ---- foot ----
TIP_DROP = 40.0                              # screw centre to the tip (Paul: "40 mm down")
c = 0.15                                     # clearance around the ear
FRONT_T, BACK_X = 2.35, 8.0                  # front cheek thickness; back face of the fork
FORK_Z = -8.0                                # bottom of the fork block
LEG_D, LEG_X = 8.0, 3.0                      # round leg and where its axis sits (x)
M2_CLEAR, NUT_AF, NUT_T = 2.3, 4.0, 1.6

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

x0, x1 = -c - FRONT_T, BACK_X
fork = box(x0, x1, -W / 2, W / 2, FORK_Z, -0.2).edges("|Z").fillet(1.5)
fork = fork.cut(box(-c, EAR_T + c, -W / 2 - 1, W / 2 + 1, -EAR_OUT - 0.4, 1))            # slot for the ear, open at both sides
zs = -HOLE_BELOW
fork = fork.cut(cq.Workplane("YZ").circle(M2_CLEAR / 2).extrude(x1 - x0 + 2).translate((x0 - 1, 0, zs)))
import math
fork = fork.cut(cq.Workplane("YZ").polygon(6, (NUT_AF + 0.2) / math.cos(math.pi / 6)).extrude(NUT_T + 0.2).rotate((0, 0, 0), (1, 0, 0), 30)
                .translate((x1 - NUT_T - 0.2, 0, zs)))                                   # rev B (2026-12-25, for nylon): flats at the sides, and open to the top:
fork = fork.cut(box(x1 - NUT_T - 0.2, x1 + 1, -(NUT_AF + 0.2) / 2, (NUT_AF + 0.2) / 2, zs, 1))   # rev A left 0.45 mm of plastic over the nut; the servo case covers the slot
z_tip = zs - TIP_DROP
z_round = FORK_Z - 12.0                                                                  # where the leg has become round
cx = (x0 + x1) / 2
neck = (cq.Workplane("XY").workplane(offset=FORK_Z).center(cx, 0).rect(x1 - x0 - 3.0, W - 3.0)
        .workplane(offset=z_round - FORK_Z).center(LEG_X - cx, 0).circle(LEG_D / 2).loft(combine=True))
leg = cq.Workplane("XY").circle(LEG_D / 2).extrude(z_round - (z_tip + LEG_D / 2)).translate((LEG_X, 0, z_tip + LEG_D / 2))
tip = cq.Workplane("XY").sphere(LEG_D / 2).translate((LEG_X, 0, z_tip + LEG_D / 2))
foot = fork.union(neck).union(leg).union(tip)
assert foot.val().isValid() and len(foot.val().Solids()) == 1, "not one solid"

# the servo's lower end, for the picture and a clash check
servo = box(-CASE_FRONT, CASE_BACK, -W / 2, W / 2, 0, 24).union(box(0, EAR_T, -W / 2, W / 2, -EAR_OUT, 0))
servo = servo.cut(cq.Workplane("YZ").circle(1.0).extrude(EAR_T + 2).translate((-1, 0, zs)))
assert foot.intersect(servo).val().Volume() < 1e-3, "foot overlaps the servo"

cq.exporters.export(foot, "foot_revB.step")
cq.exporters.export(foot, "foot_revB.stl", tolerance=0.01, angularTolerance=0.1)
bb = foot.val().BoundingBox()
print("foot %.1f x %.1f x %.1f mm, volume %.0f mm3 = about %.1f g in PETG" % (bb.xlen, bb.ylen, bb.zlen, foot.val().Volume(), foot.val().Volume() * 1.27e-3))
print("tip %.1f mm below the screw, %.2f mm below the end of the servo case; leg %.0f mm round; screw M2 x 12 + nut" % (zs - bb.zmin, -bb.zmin, LEG_D))

def tris(shape, colour, tol=0.1):
    v, f = shape.val().tessellate(tol)
    P = np.array([[p.x, p.y, p.z] for p in v])
    return [(P[list(t)], colour) for t in f]
light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light)
def draw(ax, parts, elev, azim, title):
    polys, cols = [], []
    for tri, col in parts:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        s = 0.55 + 0.45 * abs(float(np.dot(n / nn, light)))
        polys.append(tri); cols.append((col[0] * s, col[1] * s, col[2] * s, 1.0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="none"))
    ax.set_xlim(-24, 34); ax.set_ylim(-29, 29); ax.set_zlim(-46, 12); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=11); ax.set_axis_off()
ORANGE, BLUE = (1.0, 0.6, 0.15), (0.3, 0.5, 0.95)
fig = plt.figure(figsize=(15, 10))
views = (("on the servo, from the side (ear edge-on)", 8, -90, True), ("on the servo, from the shaft side", 14, -160, True),
         ("on the servo, from the back and below", -12, 30, True), ("printed part alone", 14, -125, False),
         ("printed part alone, back (nut pocket)", 14, 35, False), ("printed part alone, from above (ear slot)", 62, -110, False))
for k, (title, elev, azim, s) in enumerate(views):
    ax = fig.add_subplot(2, 3, k + 1, projection="3d")
    draw(ax, tris(foot, ORANGE) + (tris(servo, BLUE) if s else []), elev, azim, title)
fig.suptitle("Printed foot rev B. Orange = printed foot, blue = lower end of the foot servo with its lower ear.\n"
             "The fork swallows the ear and butts against the case, so one M2 screw + nut holds it and it cannot turn. Tip %.0f mm below the screw." % TIP_DROP, fontsize=12)
fig.tight_layout(); fig.savefig("foot_revB.png", dpi=80)
