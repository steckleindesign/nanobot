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
HORN_LEN = 16.5      # hub centre -> end of tip. Paul re-measured 2026-12-02: 20 mm overall (was taken as 19),
                     # same horn on MG90S and MG92B; minus the 3.5 mm hub radius. Explains the short rev A pockets.
ARM_T = 2.0          # arm thickness. Was 1.5 until rev D; Paul measured the arm 2 mm thick on 2026-12-09 (scoop notes)
HUB_T = 5.0          # hub height
HUB_PROUD = 0.5      # hub's outer (screw) face stands this far above the arm
# Rev B (2026-11-29): the rev A arm pockets were slightly too short for the horns in all three
# clearances (hub pockets fitted; Paul trimmed the horn tips). The pocket now runs on past the
# horn tip by TIP_EXTRA at the tip's own width. Torque still goes through the side walls and the
# 40 mm axis spacing is set by the hub holes, so spare length at the tip costs nothing.
# Rev C (2026-12-02): axes 35 mm apart (Paul: shorter link, horns still pointing straight at each
# other). The two tips are then 4 mm apart, so the tip runs are lengthened until the two pockets join
# into one channel (no thin sliver between them). The screws move out to y = +-4.75 and the plate
# widens to 16.5 mm so the nut pockets stay clear of that channel.
# Rev D (2026-12-11, Paul's fit check of the rev C print in PLA, 0.30 fit): the arm slot's WIDTH is fine, but it is
# too shallow, so the arm is only "almost fully in": pocket 0.5 mm deeper (ARM_T 1.5 -> 2.0, pocket 2.15). The cover
# stays 3.2 mm thick so the M2 x 5 screws still reach their nuts; 1.05 mm is left above the arm (was 1.55). The
# pocket was also 1 mm longer than the real arm: TIP_EXTRA back to 0, so it ends one clearance past the nominal tip
# and the two pockets no longer join (1.4 mm wall at the 0.30 fit). Only the cover changes; the base is as rev C.
TIP_EXTRA = 0.0      # extra pocket length beyond the nominal horn tip (rev B and C: 1.0)
ARM_EXTRA = 0.0      # extra arm pocket clearance per side on top of the hub clearance (not needed: width fits)
REV = "revD"
# ---- link ----
AXIS_DIST = 35.0     # knee axis -> foot axis (rev B was 40)
SKEW_DEG = 0.0       # arms point straight at each other along the centre line
PLATE_W = 16.5
COVER_T = 3.2
POCKET_D = ARM_T + 0.15
BASE_T = 2.0
M2_CLEAR = 2.2       # cover
M2_PILOT = 1.7       # rev A only: the M2 screw cut its own thread in the base
# Rev B fastening (Paul, 2026-11-29: no threading into the nylon, use nuts): M2 flat-head screw in a
# countersink on the base's servo-side face (flush, nothing sticks out toward the servo), M2 hex nut
# sunk into a pocket on the cover's outer face. Flats of the pocket face the plate edges.
NUT_AF, NUT_T = 4.0, 1.6        # M2 hex nut: across flats, thickness
NUT_POCKET_AF, NUT_POCKET_D = NUT_AF + 0.2, NUT_T + 0.1
CSK_D, CSK_ANGLE = 4.0, 90.0    # M2 flat-head screw
SCREWS = [(AXIS_DIST / 2, -4.75), (AXIS_DIST / 2, 4.75)]   # in the gap between the two arm tips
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
    cs = c + ARM_EXTRA
    r2 = TIP_W / 2 + cs
    d = HORN_LEN + c - r2            # the pocket ends c past the nominal tip, whatever the side clearance
    x0 = math.sqrt((HUB_D / 2) ** 2 - (ARM_ROOT_W / 2) ** 2) - 0.8   # start inside the hub circle
    pts = [(round(x0, 4), ARM_ROOT_W / 2 + cs), (round(x0, 4), -ARM_ROOT_W / 2 - cs)]
    for i in range(180):
        a = 2 * math.pi * i / 180
        pts.append((round(d + r2 * math.cos(a), 4), round(r2 * math.sin(a), 4)))
    ca, sa = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))
    return [(at[0] + x * ca - y * sa, at[1] + x * sa + y * ca) for x, y in hull(pts)]


def tip_run(c, at, ang_deg):
    """Rev B: a straight slot of the tip's own width running TIP_EXTRA past the nominal tip. Cut as a
    separate shape so the arm's taper, which sets the rotational fit, is exactly as in rev A."""
    r2 = TIP_W / 2 + c + ARM_EXTRA
    d = HORN_LEN + c - r2
    pts = []
    for i in range(180):
        a = 2 * math.pi * i / 180
        pts.append((round(d + r2 * math.cos(a), 4), round(r2 * math.sin(a), 4)))
        pts.append((round(d + TIP_EXTRA + r2 * math.cos(a), 4), round(r2 * math.sin(a), 4)))
    ca, sa = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))
    return [(at[0] + x * ca - y * sa, at[1] + x * sa + y * ca) for x, y in hull(pts)]


def horn_outlines(c):
    ends = [((0.0, 0.0), SKEW_DEG), ((AXIS_DIST, 0.0), 180.0 + SKEW_DEG)]
    return [keyhole(c, at, a) for at, a in ends] + [tip_run(c, at, a) for at, a in ends]


def blank(thick, n_notch):
    b = cq.Workplane("XY").center(AXIS_DIST / 2, 0).slot2D(AXIS_DIST + PLATE_W, PLATE_W).extrude(thick)
    for i in range(n_notch):
        b = b.cut(cq.Workplane("XY").center(AXIS_DIST / 2 - 9 + 3 * i, PLATE_W / 2).circle(0.8).extrude(thick))
    return b


def cover(c, n):
    p = blank(COVER_T, n)
    for poly in horn_outlines(c):
        p = p.cut(cq.Workplane("XY").polyline(poly).close().extrude(POCKET_D))
    # the hub stands HUB_PROUD above the arm, so it gets a full-size hole through the cover
    p = p.cut(cq.Workplane("XY").pushPoints([(0, 0), (AXIS_DIST, 0)]).circle(HUB_D / 2 + c).extrude(COVER_T))
    p = p.cut(cq.Workplane("XY").pushPoints(SCREWS).circle(M2_CLEAR / 2).extrude(COVER_T))
    nut = (cq.Workplane("XY").workplane(offset=COVER_T - NUT_POCKET_D).pushPoints(SCREWS)
           .polygon(6, NUT_POCKET_AF / math.cos(math.pi / 6)).extrude(NUT_POCKET_D))
    return p.cut(nut)


def base(c, n):
    p = blank(BASE_T, n)
    p = p.cut(cq.Workplane("XY").pushPoints([(0, 0), (AXIS_DIST, 0)]).circle(HUB_D / 2 + c).extrude(BASE_T))
    # countersunk from the z = 0 face: that face goes toward the servo
    return p.faces("<Z").workplane(centerOption="CenterOfBoundBox").transformed(rotate=(0, 0, 0)).pushPoints(
        [(x - AXIS_DIST / 2, -y) for x, y in SCREWS]).cskHole(M2_CLEAR, CSK_D, CSK_ANGLE)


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
            circ(ax, x, y, M2_CLEAR, color="tab:red")
        ax.set_aspect("equal"); ax.set_title(name); ax.set_xlabel("mm")
    for poly in horn_outlines(c):
        axs[0].fill([p[0] for p in poly], [p[1] for p in poly], color="0.8", ec="tab:blue")
    for x in (0, AXIS_DIST):
        circ(axs[0], x, 0, HUB_D + 2 * c, color="k")
        circ(axs[1], x, 0, HUB_D + 2 * c, color="k")
    axs[0].annotate("", (AXIS_DIST, -9), (0, -9), arrowprops=dict(arrowstyle="<->"))
    axs[0].text(AXIS_DIST / 2, -10.6, "%.0f mm between axes" % AXIS_DIST, ha="center")
    axs[0].set_ylim(-12, 9); axs[1].set_ylim(-12, 9)
    fig.suptitle("Femur plate " + REV + ": %.1f x %.1f mm, cover %.1f + base %.1f mm thick, pockets %.2f deep (grey), M2 flat-head screws + nuts (red)"
                 % (AXIS_DIST + PLATE_W, PLATE_W, COVER_T, BASE_T, POCKET_D))
    fig.tight_layout(); fig.savefig("plate_drawing_%s.png" % REV, dpi=110)


if __name__ == "__main__":
    for n, c in enumerate(CLEARANCES, 1):
        tag = "c%02d" % round(c * 100)
        for name, part in (("cover", cover(c, n)), ("base", base(c, n))):
            solid = part.val()
            assert solid.isValid(), name
            cq.exporters.export(part, "femur_%s_%s_%s.stl" % (REV, name, tag), tolerance=0.01, angularTolerance=0.1)
            cq.exporters.export(part, "femur_%s_%s_%s.step" % (REV, name, tag))
            bb = solid.BoundingBox()
            print("%-5s %s  %.1f x %.1f x %.1f mm  volume %.0f mm3" % (name, tag, bb.xlen, bb.ylen, bb.zlen, solid.Volume()))
    # wall checks at the loosest fit
    c = CLEARANCES[-1]
    polys = horn_outlines(c)
    edge = PLATE_W / 2 - max(abs(p[1]) for poly in polys for p in poly)
    between = AXIS_DIST - 2 * (HORN_LEN + TIP_EXTRA + c)   # negative: the two pockets join
    hx = NUT_POCKET_AF / 2 / math.cos(math.pi / 6)          # nut pocket: flats face the plate edges, corners along x
    nut = min(math.hypot(max(abs(p[0] - SCREWS[1][0]) - hx / 2, 0.0), max(SCREWS[1][1] - NUT_POCKET_AF / 2 - p[1], 0.0))
              for poly in polys for p in poly)              # to the nut pocket's inner flat (conservative)
    print("arm pocket: %.2f mm wide at the root, %.2f at the tip, %.2f deep, ends %.2f mm from the hub centre; hub hole %.2f mm; %.2f mm of cover left above the arm"
          % (ARM_ROOT_W + 2 * (c + ARM_EXTRA), TIP_W + 2 * (c + ARM_EXTRA), POCKET_D, HORN_LEN + TIP_EXTRA + c, HUB_D + 2 * c, COVER_T - POCKET_D))
    print("nut pocket to arm pocket %.2f mm, nut pocket to plate edge %.2f mm" % (nut, PLATE_W / 2 - SCREWS[1][1] - NUT_POCKET_AF / 2))
    screw = min(math.dist(p, s) for poly in polys for p in poly for s in SCREWS) - M2_CLEAR / 2
    print("thinnest walls at c=%.2f: pocket to plate edge %.2f, pocket to pocket %.2f, pocket to screw hole %.2f mm" % (c, edge, between, screw))
    drawing(CLEARANCES[1])
