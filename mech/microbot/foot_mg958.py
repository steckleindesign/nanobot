"""Microbot (MG958 quadruped) printed foot, rev B (2026-12-11; rev A 2026-12-05). Same idea as Nanobot's foot (mech/foot/foot.py):
a fork that swallows the foot servo's lower ear and butts against the end of the case, with a round leg below.
Here the ear has TWO holes, so two M3 screws + nuts hold it. A slot in the front cheek clears the stiffening rib
that standard-size servos usually have on the shaft side of the ear, between the two holes.

Servo dimensions measured by Paul on an MG958, 2026-12-06 (the rib is a 1 mm ramp between the two holes, assumed to
be on the shaft side of the ear). M3 x 16 screws with a washer under the head. TIP_DROP = 50 mm (Paul, 2026-12-05).

Rev B (Paul's fit check of the rev A PLA print, 2026-12-11): fits, the notch and the screw holes are right, but the
ear is snug in its slot: slot 0.1 mm wider (4.0 mm for the 3.5 mm ear), added on the back side. Nothing else moved.

Run: uv run --with cadquery --with matplotlib --with numpy python foot_mg958.py
Axes: z = up, z = 0 = the end face of the servo case that the lower ear sticks out past. x = through the ear
(x = 0 the ear's shaft-side face, the case body lies on the +x side and a little on the -x side). y = across."""

import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# ---- MG958, measured by Paul 2026-12-06 ----
W, EAR_T, EAR_OUT = 19.5, 3.5, 7.0            # case width, ear thickness, ear length past the case end
HOLE_BELOW = 4.25; HOLE_AX = 10.0; RIB_W = 3.0   # RIB_W = slot for the rib between the holes                            # ear hole centre below the case end
CASE_FRONT, CASE_BACK = 7.5, 33.5            # case extends this far on the -x and +x side of the ear's front face
# ---- foot ----
TIP_DROP = 50.0                              # screw centre to the tip (Paul 2026-12-05: 50 mm)
c = 0.2                                     # clearance around the ear
SLOT_EXTRA = 0.1                            # rev B: ear slot this much wider, on the back (+x) side
FRONT_T, BACK_X = 3.5, 11.5                  # front cheek thickness; back face of the fork
FORK_Z = -13.0                                # bottom of the fork block
LEG_D, LEG_X = 12.0, 3.5                      # round leg and where its axis sits (x)
M2_CLEAR, NUT_AF, NUT_T = 3.4, 5.5, 2.4   # M3 (names kept from the Nanobot script)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

x0, x1 = -c - FRONT_T, BACK_X
fork = box(x0, x1, -W / 2, W / 2, FORK_Z, -0.2).edges("|Z and <X").fillet(2.0)     # rev C: back corners square (1.9 mm beside the nut slots)
fork = fork.cut(box(-c, EAR_T + c + SLOT_EXTRA, -W / 2 - 1, W / 2 + 1, -EAR_OUT - 0.4, 1))            # slot for the ear, open at both sides
zs = -HOLE_BELOW
fork = fork.cut(box(x0 - 1, 0, -RIB_W / 2, RIB_W / 2, -EAR_OUT - 0.4, 1))                # rib slot in the front cheek
for hy in (-HOLE_AX / 2, HOLE_AX / 2):
    fork = fork.cut(cq.Workplane("YZ").circle(M2_CLEAR / 2).extrude(x1 - x0 + 2).translate((x0 - 1, hy, zs)))
import math
for hy in (-HOLE_AX / 2, HOLE_AX / 2):
    fork = fork.cut(cq.Workplane("YZ").polygon(6, (NUT_AF + 0.2) / math.cos(math.pi / 6)).extrude(NUT_T + 0.2).rotate((0, 0, 0), (1, 0, 0), 30)
                    .translate((x1 - NUT_T - 0.2, hy, zs)))                              # rev C: flats at the sides, and open to the top:
    fork = fork.cut(box(x1 - NUT_T - 0.2, x1 + 1, hy - (NUT_AF + 0.2) / 2, hy + (NUT_AF + 0.2) / 2, zs, 1))   # the 1.2 mm web over each nut (under the 1.6 mm nylon rule) is gone; the nut drops in from above and the servo case covers it
z_tip = zs - TIP_DROP
z_round = FORK_Z - 18.0                                                                  # where the leg has become round
cx = (x0 + x1) / 2
neck = (cq.Workplane("XY").workplane(offset=FORK_Z).center(cx, 0).rect(x1 - x0 - 4.0, W - 4.0)
        .workplane(offset=z_round - FORK_Z).center(LEG_X - cx, 0).circle(LEG_D / 2).loft(combine=True))
leg = cq.Workplane("XY").circle(LEG_D / 2).extrude(z_round - (z_tip + LEG_D / 2)).translate((LEG_X, 0, z_tip + LEG_D / 2))
tip = cq.Workplane("XY").sphere(LEG_D / 2).translate((LEG_X, 0, z_tip + LEG_D / 2))
foot = fork.union(neck).union(leg).union(tip)
assert foot.val().isValid() and len(foot.val().Solids()) == 1, "not one solid"

# the servo's lower end, for the picture and a clash check
servo = box(-CASE_FRONT, CASE_BACK, -W / 2, W / 2, 0, 39.0).union(box(0, EAR_T, -W / 2, W / 2, -EAR_OUT, 0))
for hy in (-HOLE_AX / 2, HOLE_AX / 2):
    servo = servo.cut(cq.Workplane("YZ").circle(2.2).extrude(EAR_T + 2).translate((-1, hy, zs)))
assert foot.intersect(servo).val().Volume() < 1e-3, "foot overlaps the servo"

cq.exporters.export(foot, "microbot_foot_revC.step")
cq.exporters.export(foot, "microbot_foot_revC.stl", tolerance=0.01, angularTolerance=0.1)
bb = foot.val().BoundingBox()
print("foot %.1f x %.1f x %.1f mm, volume %.0f mm3 = about %.1f g in PLA" % (bb.xlen, bb.ylen, bb.zlen, foot.val().Volume(), foot.val().Volume() * 1.24e-3))
print("ear slot %.2f mm wide for a %.1f mm ear" % (EAR_T + 2 * c + SLOT_EXTRA, EAR_T))
print("tip %.1f mm below the screw, %.2f mm below the end of the servo case; leg %.0f mm round; 2 x M3 screw + nut" % (zs - bb.zmin, -bb.zmin, LEG_D))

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
    ax.set_xlim(-38, 54); ax.set_ylim(-46, 46); ax.set_zlim(-78, 14); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=11); ax.set_axis_off()
ORANGE, BLUE = (1.0, 0.6, 0.15), (0.3, 0.5, 0.95)
fig = plt.figure(figsize=(15, 10))
views = (("on the servo, from the side (ear edge-on)", 8, -90, True), ("on the servo, from the shaft side", 14, -160, True),
         ("on the servo, from the back and below", -12, 30, True), ("printed part alone", 14, -125, False),
         ("printed part alone, back (nut pocket)", 14, 35, False), ("printed part alone, from above (ear slot)", 62, -110, False))
for k, (title, elev, azim, s) in enumerate(views):
    ax = fig.add_subplot(2, 3, k + 1, projection="3d")
    draw(ax, tris(foot, ORANGE) + (tris(servo, BLUE) if s else []), elev, azim, title)
fig.suptitle("Microbot foot rev C (MG958), from Paul's measurements of 2026-12-06. Orange = printed foot, blue = lower end of the foot servo with its lower ear.\n"
             "The fork swallows the ear and butts against the case, two M3 screws + nuts hold it. Tip %.0f mm below the screw." % TIP_DROP, fontsize=12)
fig.tight_layout(); fig.savefig("microbot_foot_revC.png", dpi=80)
