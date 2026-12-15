"""Printable "Cab" shell for the rev E stack (rev E board, sensor deck, Pi Zero 2 W, rev B camera bracket), DRAFT
2026-12-14 for a demo print. Drawn from nominal dimensions only: rev E and the deck have not arrived and the stack
has never been assembled. Not checked: cable bends, plugs, the real pillar height, parts beside the lidar holes.

Shape: the two-block retro shell Paul picked from the concepts (shell_edges.py "cab"): a low body over the boards
and a taller head over the cameras, its face square to the cameras (10 deg down), two round eyes.
Changes from the concept picture, each forced by the hardware:
  - body 86 mm wide (concept 73): the Pi lies across the deck and its camera ribbon and SD card stick out of its
    two short ends, so each side gets 8.9 mm of room past the Pi (concept: 2.5 mm, which would crease the ribbon);
  - open under the head and no body wall below the head: the shell goes on straight down, and a wall there would
    have to pass through the camera plate;
  - a notch in the back wall for the USB-C and 12 V plugs on rev E's back edge.
Attachment (no threads in plastic): three printed posts stand on the deck's three lidar holes (so no lidar under
this shell). Each post has two bores 5.5 mm apart, each with a captive M2 nut in a side slot: an M2 x 12 comes up
through the deck into one, an M2 x 12 comes down through the roof into the other. Fit the posts to the deck before
the deck goes on the robot (the screw heads end up between the boards).

Run: uv run --with cadquery --with matplotlib --with numpy python shell_cab_revE.py
  -> shell_cab_revE.step/.stl, shell_post_revE.step/.stl, shell_cab_revE.png
Axes: x forward (0 = rev E front edge), y across (0 = centre line, + = left), z up (0 = rev E TOP face)."""
import math
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

WALL = 1.2
RIM = -3.0                                  # bottom edge: 1.4 mm below the board's underside
BX0, BX1, BHY, BZ1 = -107.0, 7.0, 43.0, 43.0   # body, outside. 5.8 mm of room behind the boards: the face leans over the
                                               # camera plate, so the shell goes on 4.5 mm forward of its place, down, then back
HX0, HHY, HZ0, HZ1 = -16.0, 35.0, 22.0, 58.0   # head, outside. 70 wide: the camera bracket's plate is 64 mm wide
                                               # (the concept's 63 mm head was sized on the camera boards alone)
FACE_X, FACE_Z, EYE_Y, TILT = 17.0, 41.5, 14.5, 10.0   # the face plane passes through (FACE_X, 0, FACE_Z)
EYE_R = 6.4
# Where the two lens axes are, from cam_bracket.py (rev B, deck coordinates, then + DECK_TOP in z): the AI camera's
# lens is on its LOWER hole row, 6 mm below the thermal camera's centre, so the two eyes are not at one height.
# Both eyes are therefore the same upright slot, tall enough for either camera.
LENS = {-1: (7.565, 23.6 + 11.17), 1: (8.65, 23.6 + 17.32)}   # side (-1 = robot's right, AI camera): x, z of a point on the axis
SLOPE = 9.0                                 # the head's back top corner is cut off at 45 deg over this length
DECK_TOP = 23.6                             # deck top face: 22 mm pillars + 1.6 mm board
LIDAR = [(-91.3, 0.0), (-59.38, -23.4), (-59.38, 23.4)]   # deck lidar holes (deck 8.7,30 / 40.62,6.6 / 40.62,53.4)
POST_DX = 5.5                               # roof screw sits this far ahead of the deck screw
M2, NUT_AF, NUT_T = 2.4, 4.3, 2.0           # clearance hole, nut slot width and height
NOTCH_HY, NOTCH_Z = 17.0, 12.0              # back notch for the USB-C and jack plugs

N = cq.Vector(math.cos(math.radians(TILT)), 0, -math.sin(math.radians(TILT)))    # face normal (forward, 10 deg down)


def half_space(point, normal, size=400.0):
    """A big box filling the side of the plane that `normal` points to."""
    n = cq.Vector(*normal).normalized()
    plane = cq.Plane(origin=cq.Vector(*point), xDir=n.cross(cq.Vector(0, 1, 0)).normalized() if abs(n.y) < 0.9 else cq.Vector(1, 0, 0), normal=n)
    return cq.Workplane(plane).rect(size, size).extrude(size)


def body(inset):
    w = inset
    b = cq.Workplane("XY").box(BX1 - BX0 - 2 * w, 2 * (BHY - w), BZ1 - w - (RIM - 6.0), centered=(False, True, False)).translate((BX0 + w, 0, RIM - 6.0))
    b = b.edges("|Z").fillet(5.0 - w)
    return b.faces(">Z").edges().fillet(3.0 - w)


def head(inset):
    w = inset
    z0 = HZ0 if w == 0 else RIM - 6.0      # the cavity runs down into the body and out of the open underside
    h = cq.Workplane("XY").box(60.0, 2 * (HHY - w), HZ1 - w - z0, centered=(False, True, False)).translate((HX0 + w, 0, z0))
    face_pt = (FACE_X - w * N.x, 0, FACE_Z - w * N.z)
    h = h.cut(half_space(face_pt, (N.x, 0, N.z)))
    s = 1 / math.sqrt(2)
    h = h.cut(half_space((HX0 + SLOPE + w * s * 0.6, 0, HZ1 - w * s * 0.6), (-s, 0, s)))
    try:
        h = h.edges("not <Z").fillet(2.4 - w)
    except Exception:
        h = h.edges("|Z").fillet(2.4 - w)
    return h


outer = body(0).union(head(0))
inner = body(WALL).union(head(WALL))
below = cq.Workplane("XY").box(400, 400, 20, centered=(True, True, False)).translate((0, 0, RIM - 20))
shell = outer.cut(inner).cut(below)

UP = cq.Vector(math.sin(math.radians(TILT)), 0, math.cos(math.radians(TILT)))    # up along the face
on_face = {}
for sd, (lx, lz) in LENS.items():                     # where each lens axis meets the face plane
    p0 = cq.Vector(lx, sd * EYE_Y, lz)
    on_face[sd] = p0 + N * N.dot(cq.Vector(FACE_X, 0, FACE_Z) - p0)
mid = (on_face[1] + on_face[-1]) * 0.5
span = abs(UP.dot(on_face[1] - on_face[-1]))          # how far apart the two axes are up the face
for sd in (1, -1):                                    # the eyes: identical upright slots
    c = cq.Vector(mid.x, sd * EYE_Y, mid.z)
    eye = (cq.Workplane(cq.Plane(origin=c - N * 6, xDir=UP, normal=N)).slot2D(span + 2 * EYE_R, 2 * EYE_R).extrude(10))
    shell = shell.cut(eye)
print(f"eyes: slots {span + 2 * EYE_R:.1f} x {2 * EYE_R:.1f} mm; lens axes meet the face at z = {on_face[-1].z:.1f} (AI, right) and {on_face[1].z:.1f} (thermal, left)")

notch = (cq.Workplane("YZ").center(0, RIM - 1).rect(2 * NOTCH_HY, 2 * (NOTCH_Z - RIM + 1)).extrude(6).translate((BX0 - 2, 0, 0))
         .edges("|X").fillet(3.0))
shell = shell.cut(notch)

for x, y in LIDAR:                                    # roof screws
    shell = shell.cut(cq.Workplane("XY").circle(M2 / 2).extrude(10).translate((x + POST_DX, y, BZ1 - 5)))

# ---- post: stands on a deck lidar hole, carries the roof -----------------------------------------------------------
POST_H = BZ1 - WALL - DECK_TOP
post = (cq.Workplane("XY").slot2D(POST_DX + 7.5, 7.5).extrude(POST_H).translate((POST_DX / 2, 0, 0)))
post = post.cut(cq.Workplane("XY").circle(M2 / 2).extrude(11.0))                                   # deck screw, from below
post = post.cut(cq.Workplane("XY").circle(M2 / 2).extrude(11.5).translate((POST_DX, 0, POST_H - 11.5)))   # roof screw
post = post.cut(cq.Workplane("XY").box(NUT_AF, 8.0, NUT_T, centered=(True, False, False)).translate((0, -NUT_AF / 2 - 0.2, 3.0)))
post = post.cut(cq.Workplane("XY").box(NUT_AF, 8.0, NUT_T, centered=(True, False, False)).translate((POST_DX, -NUT_AF / 2 - 0.2, POST_H - 3.0 - NUT_T)))

cq.exporters.export(shell, "shell_cab_revE.step")
cq.exporters.export(shell, "shell_cab_revE.stl", tolerance=0.05, angularTolerance=0.2)
cq.exporters.export(post, "shell_post_revE.step")
cq.exporters.export(post, "shell_post_revE.stl", tolerance=0.02, angularTolerance=0.2)

vol = shell.val().Volume() / 1000.0
bb = shell.val().BoundingBox()
print(f"shell {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm, {vol:.1f} cm3: {vol * 1.01:.0f} g in nylon PA12, {vol * 1.24:.0f} g in PLA; valid {shell.val().isValid()}")
print(f"post {POST_H:.1f} mm tall, {post.val().Volume() / 1000.0:.2f} cm3 each")

# ---- picture ---------------------------------------------------------------------------------------------------
def tris(wp, tol=0.2):
    v, f = wp.val().tessellate(tol)
    v = np.array([[p.x, p.y, p.z] for p in v])
    return v[np.array(f)]

contents = [(-100, 0, 30.0, -1.6, 0.0, "#2f7d4f"), (-100, 0, 30.0, 22.0, 23.6, "#2f7d4f"), (-47, -13, 32.5, 23.6, 39.0, "#3a8f5c"),
            (3, 13, 32.0, 28.6, 52.1, "#444444")]
fig = plt.figure(figsize=(16, 9))
views = [(22, -58, "front left"), (20, 122, "back right"), (-28, -50, "from below"), (88, -90, "top")]
light = np.array([0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
for k, (el, az, name) in enumerate(views):
    ax = fig.add_subplot(2, 2, k + 1, projection="3d")
    t = tris(shell)
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); nrm /= np.linalg.norm(nrm, axis=1)[:, None] + 1e-9
    shade = 0.45 + 0.55 * np.abs(nrm @ light)
    cols = np.outer(shade, [0.80, 0.70, 0.55])
    ax.add_collection3d(Poly3DCollection(t, facecolors=np.clip(cols, 0, 1), edgecolors="none", alpha=0.55 if name != "from below" else 1.0))
    if name != "from below":
        for x0, x1, hy, z0, z1, col in contents:
            bx = cq.Workplane("XY").box(x1 - x0, 2 * hy, z1 - z0, centered=(False, True, False)).translate((x0, 0, z0))
            ax.add_collection3d(Poly3DCollection(tris(bx), facecolors=col, edgecolors="none", alpha=0.9))
        for x, y in LIDAR:
            ax.add_collection3d(Poly3DCollection(tris(post.translate((x, y, DECK_TOP))), facecolors="#d9a441", edgecolors="none"))
    ax.set_xlim(-110, 30); ax.set_ylim(-70, 70); ax.set_zlim(-30, 110)
    ax.set_box_aspect((140, 140, 140)); ax.view_init(el, az); ax.set_axis_off(); ax.set_title(name)
fig.suptitle(f"Cab shell for rev E, draft: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm, {WALL} mm wall, about {vol * 1.01:.0f} g in nylon. Boards green, cameras grey, posts yellow.")
fig.tight_layout()
fig.savefig("shell_cab_revE.png", dpi=110)
