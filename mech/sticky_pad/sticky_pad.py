"""Sticky pad for trash pickup, rev A (2026-12-04, Paul's idea): no roller. A flat pad carrying lint-roller
sheet hangs under the body; the robot crouches until the pad touches the floor, and the wrapper stays stuck
to it when the robot stands up again.

One printed piece, a U: two legs that screw to rev E's two "roller" holes (H9, H10: 2.2 mm for M2, on one line
across the board, 29.5 mm apart, 4 mm ahead of the board centre) and a flat pad joining them at the bottom,
wider than the legs. Four variants are generated to try (Paul 2026-12-04): pad underside 40 or 35 mm
below the main board's underside, pad 36 x 48 or 24 x 36 mm. The 35 mm ones carry a notch in the pad's rear edge.

Fastening: M2 x 10 screw from the top of the board (head on top; the lower hole is tight against C83 there),
through the board into the leg, M2 nut pushed into a side slot in the leg. No threads in the plastic.
The round boss that touches the board is 7 mm across: the nearest underside part is 5.1 mm from a hole centre.

Run: uv run --with cadquery --with matplotlib --with numpy python sticky_pad.py
Axes: x = forward, y = across the body, z = up; z = 0 is the main board's underside, origin midway between the holes."""
import math
import cadquery as cq
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HOLE_SPAN = 29.5                 # rev E H9 (154.0, 113.0) to H10 (154.0, 142.5)
PAD_T = 2.5                      # pad thickness; drop and pad size are per variant (see VARIANTS)
BOSS_D, BOSS_H = 7.0, 3.0        # round foot against the board
BLOCK = 8.0                      # square section of the leg's head, below the boss
HEAD_H = 7.0                     # height of that head (holds the nut slot)
LEG_X, LEG_Y = 8.0, 5.0          # leg section
M2_CLEAR = 2.3
NUT_AF, NUT_T = 4.0, 1.6
NUT_Z = BOSS_H + 1.0             # top of the nut slot, below the board underside
SCREW_REACH = 13.0               # depth of the screw hole below the board underside

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def build(drop, pad_x, pad_y):
    hy = HOLE_SPAN / 2
    part = (cq.Workplane("XY").box(pad_x, pad_y, PAD_T, centered=(True, True, False)).translate((0, 0, -drop))
            .edges("|Z").fillet(5.0))
    for s in (-1, 1):
        y = s * hy
        part = part.union(cq.Workplane("XY").circle(BOSS_D / 2).extrude(BOSS_H).translate((0, y, -BOSS_H)))
        part = part.union(box(-BLOCK / 2, BLOCK / 2, y - BLOCK / 2, y + BLOCK / 2, -BOSS_H - HEAD_H, -BOSS_H))
        part = part.union(box(-LEG_X / 2, LEG_X / 2, y - LEG_Y / 2, y + LEG_Y / 2, -drop + PAD_T, -BOSS_H - HEAD_H))
        # gussets fore and aft where the leg meets the pad, so pressing on the pad's edge does not bend the leg
        zt, zb = -drop + PAD_T + 12.0, -drop + PAD_T
        for d in (-1, 1):
            g = (cq.Workplane("XZ").polyline([(d * LEG_X / 2, zt), (d * (pad_x / 2 - 3.0), zb), (d * LEG_X / 2, zb)]).close()
                 .extrude(LEG_Y).translate((0, y + LEG_Y / 2, 0)))
            part = part.union(g)
        # screw hole from the board down, and the nut slot open to the outer side of the leg
        part = part.cut(cq.Workplane("XY").circle(M2_CLEAR / 2).extrude(SCREW_REACH).translate((0, y, -SCREW_REACH)))
        slot_w = NUT_AF + 0.3
        y0, y1 = (y - slot_w / 2, y + BLOCK / 2 + 1) if s > 0 else (y - BLOCK / 2 - 1, y + slot_w / 2)
        part = part.cut(box(-slot_w / 2, slot_w / 2, y0, y1, -NUT_Z - NUT_T - 0.3, -NUT_Z))
    if drop < 40.0:                    # tell-tale: the shorter version has a notch in the middle of the pad's rear edge
        part = part.cut(cq.Workplane("XY").circle(1.5).extrude(PAD_T).translate((-pad_x / 2, 0, -drop)))
    assert part.val().isValid() and len(part.val().Solids()) == 1, "not one solid"
    return part

# Variants to try (Paul 2026-12-04): two drops, two pad sizes. (drop, fore-aft, across)
VARIANTS = [(40.0, 36.0, 48.0), (40.0, 24.0, 36.0), (35.0, 36.0, 48.0), (35.0, 24.0, 36.0)]
parts = []
for drop, px, py in VARIANTS:
    p = build(drop, px, py)
    name = "sticky_pad_revA_drop%d_%dx%d" % (drop, px, py)
    cq.exporters.export(p, name + ".step")
    cq.exporters.export(p, name + ".stl", tolerance=0.01, angularTolerance=0.1)
    bb = p.val().BoundingBox()
    print("%-32s %.0f x %.0f x %.0f mm, pad underside %.0f mm below the board, about %.1f g in PETG" % (name, bb.xlen, bb.ylen, bb.zlen, -bb.zmin, p.val().Volume() * 1.27e-3))
    parts.append((name, p, drop, px, py))
print("screw for all: M2 x 10 from the top of the board, M2 nut in the side slot")

# ---- picture: the part alone and under a sketch of the board
def tris(shape, colour, tol=0.2):
    v, f = shape.val().tessellate(tol)
    P = np.array([[p.x, p.y, p.z] for p in v])
    return [(P[list(t)], colour) for t in f]
light = np.array([0.4, -0.5, 0.8]); light /= np.linalg.norm(light)
def draw(ax, parts, elev, azim, title, lim=38):
    polys, cols = [], []
    for tri, col in parts:
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        s = 0.55 + 0.45 * abs(float(np.dot(n / nn, light)))
        polys.append(tri); cols.append((col[0] * s, col[1] * s, col[2] * s, col[3] if len(col) > 3 else 1.0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=cols, edgecolors="none"))
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(-2 * lim + 12, 12); ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim); ax.set_title(title, fontsize=11); ax.set_axis_off()
ORANGE, GREEN, DARK = (1.0, 0.6, 0.15), (0.25, 0.5, 0.3, 0.45), (0.15, 0.15, 0.15)
# rev E board 100 x 60 with the holes 4 mm ahead of centre (x) and 0.25 mm off centre (y): board centre is at (-4, 2.25)
board = box(-54, 46, -27.75, 32.25, 0, 1.6)
mcu = box(-12.7, 4.7, -6.45, 10.95, 1.6, 3.0)                      # MCU on the top side, centre 4 mm behind the holes
fig = plt.figure(figsize=(16, 12))
for k, (name, p, drop, px, py) in enumerate(parts):
    ax = fig.add_subplot(3, 4, k + 1, projection="3d")
    draw(ax, tris(p, ORANGE), 22, -60, "drop %d mm, pad %d x %d" % (drop, px, py), lim=34)
    ax = fig.add_subplot(3, 4, k + 5, projection="3d")
    draw(ax, tris(p, ORANGE), -28, -60, "from below" + ("  (notch = 35 mm)" if drop < 40 else ""), lim=34)
    ax = fig.add_subplot(3, 4, k + 9, projection="3d")
    draw(ax, tris(p, ORANGE) + tris(board, GREEN) + tris(mcu, DARK), 6, -90, "under the main board, from the side", lim=58)
fig.suptitle("Sticky pad rev A, four variants to try: pad underside 40 or 35 mm below the main board, pad 36 x 48 or 24 x 36 mm.\n"
             "Orange = printed piece, green = main board, black = MCU. M2 x 10 screws from the top, nuts in the side slots.", fontsize=12)
fig.tight_layout(); fig.savefig("sticky_pad_revA.png", dpi=75)
