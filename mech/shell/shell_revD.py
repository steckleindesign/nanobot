"""Simple cover for the REV D robot (the one that walks now), DRAFT 2026-12-14 for a demo print.
Paul's brief the same day: "simple. it should connect to the 4 screw holes of the board, and have 4 slots for wires
at each corner for the 3 servo joints, a slot by the barrel jack, and a slot in the back for the battery usb."

A hood: roof, two side walls, back wall. The front is open; the roof runs forward over the camera plate like a peak.
Four round posts come down from the roof onto the four corner holes. They land 5 mm above the board, on the feet of
the camera bracket (front) and of the scoop (back); two loose 5 mm rings stand in for the scoop's feet until it is
fitted. Fastening, no threads in plastic: an M2 x 12 comes up from below through board and foot into an M2 nut held
in a side slot of the post. TAKE THE NUT OUT of each foot's own pocket first: two fixed nuts on one screw cannot
both pull tight.

Height: 30 mm of room above the board (Paul: the servo leads are the tallest thing; "30 is enough"). Everything else is from the board
layout (hardware/rev_d/gen_pcb.py) and the bracket and scoop drawings: holes 4 mm in from the edges, servo headers
10 to 25 mm from each short edge, USB-C 41.5 mm and barrel jack 35.8 mm behind the front edge on opposite long
edges (both side walls get the same slot, so left and right cannot be got wrong).

Run: uv run --with cadquery --with matplotlib --with numpy python shell_revD.py [roof height above the board top, mm]
  -> shell_revD.step/.stl, shell_revD_ring.step/.stl, shell_revD.png
Axes: x forward (0 = board front edge, board back edge at -100), y across (0 = centre line), z up (0 = board TOP)."""
import math
import sys
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOF_Z = float(sys.argv[1]) if len(sys.argv) > 1 else 31.2   # roof's top face above the board top. Paul 2026-12-14: the servo
                                                             # leads are the tallest thing; first "4 cm", then "30 is enough"
WALL = 1.2
RIM = -1.0                       # bottom edge: part-way down the board's edge (underside at -1.6), so whatever the board
                                 # rests on (the power bank is under it) cannot foul the walls
X_BACK, X_FRONT = -103.2, 16.0   # outside back face; roof and side walls run on over the camera plate like a cap's peak
                                 # (the plate is 28.5 mm tall and leans forward to x = 15.5 at its top; no front wall, so
                                 # the camera ribbon, which leaves the upside-down camera upward, has free room)
HY = 35.2                        # outside half-width: the bracket's plate and side strips reach 32 mm from the centre
                                 # line, so they get 2 mm of room each side
HOLES = [(-4.0, -26.0), (-4.0, 26.0), (-96.0, -26.0), (-96.0, 26.0)]
FOOT_H = 5.0                     # bracket and scoop feet under the posts
POST_D, M2, NUT_AF, NUT_T = 7.0, 2.4, 4.3, 2.0
WIRE_Z = 20.0                    # servo plugs stand about 16 mm tall and their leads leave from the top
PLUG_Z = 15.0                    # barrel jack / USB-C slot height (the jack is 11 mm tall)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


outer = box(X_BACK, X_FRONT, -HY, HY, RIM, ROOF_Z).edges("|Z").edges("<X").fillet(5.0)
outer = outer.faces(">Z").edges("not >X").fillet(3.0)
inner = box(X_BACK + WALL, X_FRONT + 5, -HY + WALL, HY - WALL, RIM - 5, ROOF_Z - WALL).edges("|Z").edges("<X").fillet(5.0 - WALL)
inner = inner.faces(">Z").edges("not >X").fillet(3.0 - WALL)
hood = outer.cut(inner)

for sd in (-1, 1):
    y0, y1 = (HY - WALL - 1, HY + 1) if sd > 0 else (-HY - 1, -HY + WALL + 1)
    hood = hood.cut(box(-29.0, X_FRONT + 1, y0, y1, RIM - 1, WIRE_Z).edges("|Y").edges(">Z").fillet(3.0))   # front leg's leads (and the bracket's strip)
    hood = hood.cut(box(-50.0, -28.0, y0, y1, RIM - 1, PLUG_Z).edges("|Y").edges(">Z and <X").fillet(3.0))  # jack or USB-C plug
    hood = hood.cut(box(-95.0, -71.0, y0, y1, RIM - 1, WIRE_Z).edges("|Y").edges(">Z").fillet(3.0))        # back leg's leads
# The scoop's cross beam runs along the board's back edge, 2 to 8 mm behind it and up to 6.5 mm above the board top
# (found by intersecting with scoop_for_revD_tray.step): the back wall starts above it, across the whole width.
hood = hood.cut(box(X_BACK - 1, X_BACK + WALL + 6, -HY + WALL + 0.01, HY - WALL - 0.01, RIM - 1, 8.0))
hood = hood.cut(box(X_BACK - 1, X_BACK + WALL + 1, -9.0, 9.0, 7.0, 13.0).edges("|X").edges(">Z").fillet(2.5))    # power bank's USB cable

for x, y in HOLES:
    sd = 1 if y > 0 else -1
    post = cq.Workplane("XY").circle(POST_D / 2).extrude(ROOF_Z - WALL / 2 - FOOT_H).translate((x, y, FOOT_H))
    web = box(x - 0.8, x + 0.8, min(y, sd * (HY - WALL / 2)), max(y, sd * (HY - WALL / 2)), max(WIRE_Z, FOOT_H) + 1.0, ROOF_Z - WALL / 2)
    hood = hood.union(post).union(web)
    hood = hood.cut(cq.Workplane("XY").circle(M2 / 2).extrude(8.0).translate((x, y, FOOT_H - 0.1)))
    # nut slot, open toward the board's middle (reachable with tweezers before the cover goes on)
    hood = hood.cut(box(x - NUT_AF / 2, x + NUT_AF / 2, min(y, y - sd * 5), max(y, y - sd * 5), FOOT_H + 2.2, FOOT_H + 2.2 + NUT_T)
                    .union(box(x - NUT_AF / 2, x + NUT_AF / 2, y - NUT_AF / 2 - 0.1, y + NUT_AF / 2 + 0.1, FOOT_H + 2.2, FOOT_H + 2.2 + NUT_T)))

ring = cq.Workplane("XY").circle(POST_D / 2).circle(M2 / 2).extrude(FOOT_H)

assert hood.val().isValid() and len(hood.val().Solids()) == 1
cq.exporters.export(hood, "shell_revD.step")
cq.exporters.export(hood, "shell_revD.stl", tolerance=0.05, angularTolerance=0.2)
cq.exporters.export(ring, "shell_revD_ring.step")
cq.exporters.export(ring, "shell_revD_ring.stl", tolerance=0.02, angularTolerance=0.2)
vol = hood.val().Volume() / 1000.0
bb = hood.val().BoundingBox()
print(f"cover {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm, roof {ROOF_Z:.0f} mm above the board, room inside {ROOF_Z - WALL:.1f} mm, "
      f"{vol:.1f} cm3: {vol * 1.01:.0f} g in nylon PA12, {vol * 1.24:.0f} g in PLA")


def tris(wp, tol=0.2):
    v, f = wp.val().tessellate(tol)
    v = np.array([[p.x, p.y, p.z] for p in v])
    return v[np.array(f)]


fig = plt.figure(figsize=(16, 9))
light = np.array([0.4, -0.5, 0.75]); light /= np.linalg.norm(light)
board = box(-100, 0, -30, 30, -1.6, 0)
plate = box(8, 10.5, -32, 32, 0, 28.5).rotate((8, 0, 0), (8, 1, 0), 10)
feet = None
for x, y in HOLES:
    f = cq.Workplane("XY").circle(3.5).extrude(FOOT_H).translate((x, y, 0))
    feet = f if feet is None else feet.union(f)
for k, (el, az, name) in enumerate([(24, -55, "front left"), (22, 125, "back right"), (-30, -55, "from below"), (2, -90, "side")]):
    ax = fig.add_subplot(2, 2, k + 1, projection="3d")
    t = tris(hood)
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); nrm /= np.linalg.norm(nrm, axis=1)[:, None] + 1e-9
    cols = np.outer(0.45 + 0.55 * np.abs(nrm @ light), [0.80, 0.70, 0.55])
    ax.add_collection3d(Poly3DCollection(t, facecolors=np.clip(cols, 0, 1), edgecolors="none", alpha=1.0 if name == "from below" else 0.6))
    if name != "from below":
        for part, col in ((board, "#2f7d4f"), (plate, "#444444"), (feet, "#d9a441")):
            ax.add_collection3d(Poly3DCollection(tris(part), facecolors=col, edgecolors="none", alpha=0.9))
    ax.set_xlim(-115, 25); ax.set_ylim(-70, 70); ax.set_zlim(-50, 90)
    ax.set_box_aspect((140, 140, 140)); ax.view_init(el, az); ax.set_axis_off(); ax.set_title(name)
fig.suptitle(f"Rev D cover, draft: {bb.xlen:.0f} x {bb.ylen:.0f} x {bb.zlen:.0f} mm, roof {ROOF_Z:.0f} mm above the board, about {vol * 1.01:.0f} g in nylon. "
             "Board green, camera plate grey, bracket/scoop feet yellow.")
fig.tight_layout()
fig.savefig("shell_revD.png", dpi=110)
