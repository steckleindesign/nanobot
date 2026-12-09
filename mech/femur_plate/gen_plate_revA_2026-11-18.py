"""Femur link for the MG90S leg: joins the knee horn to the foot horn without glue.

Two printed parts per leg, clamped with two M2 screws:
  cover  (outer side)  3.2 mm, arm-shaped pockets 1.65 mm deep on its inner face, hub holes through
  base   (servo side)  2.0 mm, plain plate with a hole for each horn hub
The horn arms are trapped between the two; torque goes through the pocket walls.

Run:  uv run --with cadquery --with matplotlib python gen_plate.py
Outputs STL + STEP per part per clearance variant, and plate_drawing.png.
"""
import math
import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---- horn, measured by Paul 2026-11-18 (typical black single-arm micro horn) ----
HUB_D = 7.0          # hub diameter
TIP_W = 3.5          # arm width at the tip (tip assumed round)
ARM_ROOT_W = 6.0     # arm width where it leaves the hub circle; straight taper to the tip
HORN_LEN = 15.5      # hub centre -> end of tip (19 mm overall minus the 3.5 mm hub radius)
ARM_T = 1.5          # arm thickness
HUB_T = 5.0          # hub height
HUB_PROUD = 0.5      # hub's outer (screw) face stands this far above the arm
# ---- link ----
AXIS_DIST = 40.0     # knee axis -> foot axis (Paul 2026-11-18; firmware FEMUR_LEN_MM is still 35)
SKEW_DEG = 0.0       # arms point straight at each other along the centre line
PLATE_W = 14.5
COVER_T = 3.2
POCKET_D = ARM_T + 0.15
BASE_T = 2.0
M2_CLEAR = 2.2       # cover
M2_PILOT = 1.7       # base: M2 screw cuts its own thread
SCREWS = [(AXIS_DIST / 2, -4.0), (AXIS_DIST / 2, 4.0)]   # in the gap between the two arm tips
CLEARANCES = [0.10, 0.20, 0.30]   # per side; variant n carries n edge notches


def hull(points):
    pts = sorted(set(points))
    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0]-h[-2][0])*(p[1]-h[-2][1]) - (h[-1][1]-h[-2][1])*(p[0]-h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h
    lo, up = half(pts), half(reversed(pts))
    return lo[:-1] + up[:-1]


def keyhole(c, at, ang_deg):
    """Arm outline grown by clearance c (the hub is a separate round hole), hub at `at`, arm along ang_deg."""
    r2 = TIP_W / 2 + c
    d = HORN_LEN - TIP_W / 2
    x0 = math.sqrt((HUB_D / 2) ** 2 - (ARM_ROOT_W / 2) ** 2) - 0.8   # start inside the hub circle
    pts = [(round(x0, 4), ARM_ROOT_W / 2 + c), (round(x0, 4), -ARM_ROOT_W / 2 - c)]
    for i in range(180):
        a = 2 * math.pi * i / 180
        pts.append((round(d + r2 * math.cos(a), 4), round(r2 * math.sin(a), 4)))
    ca, sa = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))
    return [(at[0] + x * ca - y * sa, at[1] + x * sa + y * ca) for x, y in hull(pts)]


def horn_outlines(c):
    return [keyhole(c, (0.0, 0.0), SKEW_DEG), keyhole(c, (AXIS_DIST, 0.0), 180.0 + SKEW_DEG)]


def blank(thick, n_notch):
    b = cq.Workplane("XY").center(AXIS_DIST / 2, 0).slot2D(AXIS_DIST + PLATE_W, PLATE_W).extrude(thick)
    for i in range(n_notch):
        b = b.cut(cq.Workplane("XY").center(AXIS_DIST / 2 - 3 + 3 * i, PLATE_W / 2).circle(0.8).extrude(thick))
    return b


def cover(c, n):
    p = blank(COVER_T, n)
    for poly in horn_outlines(c):
        p = p.cut(cq.Workplane("XY").polyline(poly).close().extrude(POCKET_D))
    # the hub stands HUB_PROUD above the arm, so it gets a full-size hole through the cover
    p = p.cut(cq.Workplane("XY").pushPoints([(0, 0), (AXIS_DIST, 0)]).circle(HUB_D / 2 + c).extrude(COVER_T))
    return p.cut(cq.Workplane("XY").pushPoints(SCREWS).circle(M2_CLEAR / 2).extrude(COVER_T))


def base(c, n):
    p = blank(BASE_T, n)
    p = p.cut(cq.Workplane("XY").pushPoints([(0, 0), (AXIS_DIST, 0)]).circle(HUB_D / 2 + c).extrude(BASE_T))
    return p.cut(cq.Workplane("XY").pushPoints(SCREWS).circle(M2_PILOT / 2).extrude(BASE_T))


def drawing(c):
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.2))
    th = [2 * math.pi * i / 200 for i in range(201)]
    def circ(ax, x, y, d, **k):
        ax.plot([x + d / 2 * math.cos(t) for t in th], [y + d / 2 * math.sin(t) for t in th], **k)
    def outline(ax):
        r = PLATE_W / 2
        xs = [r * math.cos(t) for t in th if math.cos(t) <= 0]
        ax.plot([0, AXIS_DIST], [r, r], "k"); ax.plot([0, AXIS_DIST], [-r, -r], "k")
        a = [math.pi / 2 + math.pi * i / 100 for i in range(101)]
        ax.plot([r * math.cos(t) for t in a], [r * math.sin(t) for t in a], "k")
        ax.plot([AXIS_DIST - r * math.cos(t) for t in a], [r * math.sin(t) for t in a], "k")
    for ax, name in zip(axs, ("cover, seen from the pocket side", "base (servo side)")):
        outline(ax)
        for x, y in SCREWS:
            circ(ax, x, y, M2_CLEAR if ax is axs[0] else M2_PILOT, color="tab:red")
        ax.set_aspect("equal"); ax.set_title(name); ax.set_xlabel("mm")
    for poly in horn_outlines(c):
        axs[0].fill([p[0] for p in poly], [p[1] for p in poly], color="0.8", ec="tab:blue")
    for x in (0, AXIS_DIST):
        circ(axs[0], x, 0, HUB_D + 2 * c, color="k")
        circ(axs[1], x, 0, HUB_D + 2 * c, color="k")
    axs[0].annotate("", (AXIS_DIST, -9), (0, -9), arrowprops=dict(arrowstyle="<->"))
    axs[0].text(AXIS_DIST / 2, -10.6, "%.0f mm between axes" % AXIS_DIST, ha="center")
    axs[0].set_ylim(-12, 9); axs[1].set_ylim(-12, 9)
    fig.suptitle("Femur plate draft: %.1f x %.1f mm, cover %.1f + base %.1f mm thick, pockets %.2f deep (grey), M2 screws (red)"
                 % (AXIS_DIST + PLATE_W, PLATE_W, COVER_T, BASE_T, POCKET_D))
    fig.tight_layout(); fig.savefig("plate_drawing.png", dpi=110)


if __name__ == "__main__":
    for n, c in enumerate(CLEARANCES, 1):
        tag = "c%02d" % round(c * 100)
        for name, part in (("cover", cover(c, n)), ("base", base(c, n))):
            solid = part.val()
            assert solid.isValid(), name
            cq.exporters.export(part, "femur_%s_%s.stl" % (name, tag), tolerance=0.01, angularTolerance=0.1)
            cq.exporters.export(part, "femur_%s_%s.step" % (name, tag))
            bb = solid.BoundingBox()
            print("%-5s %s  %.1f x %.1f x %.1f mm  volume %.0f mm3" % (name, tag, bb.xlen, bb.ylen, bb.zlen, solid.Volume()))
    # wall checks at the loosest fit
    c = CLEARANCES[-1]
    polys = horn_outlines(c)
    edge = PLATE_W / 2 - max(abs(p[1]) for poly in polys for p in poly)
    between = min(math.dist(p, q) for p in polys[0] for q in polys[1])
    screw = min(math.dist(p, s) for poly in polys for p in poly for s in SCREWS) - M2_CLEAR / 2
    print("thinnest walls at c=%.2f: pocket to plate edge %.2f, pocket to pocket %.2f, pocket to screw hole %.2f mm" % (c, edge, between, screw))
    drawing(CLEARANCES[1])
