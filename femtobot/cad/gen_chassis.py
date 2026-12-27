"""Femtobot one-piece chassis tray + motor clamp bar. First model for review, NOT ready to order.
OPEN (2026-12-04): every screw here goes into a 1.7 mm self-tapping pilot hole (4 Pi, 4 camera, 4 clamp, 2 lidar).
That predates Paul's rule of clearance holes and nuts for printed parts. Paul 2026-12-04: keep self-tapping here.

Run:  uv run --with cadquery --with matplotlib python gen_chassis.py
Out:  tray.step/.stl, clamp_bar.step/.stl, assembly.step (with dummy motors, wheels, Pi, camera,
      lidar, driver), render_top.png, render_under.png, render_tray.png

x = toward the lidar face, y = left, z = up, mm. Origin: camera end of the wheelbase, centre line, floor.
Measured: motor (30.5 long, 10 x 12 section, encoder board 19 x 12 x 5), Pi Zero (5 mm tall), gap 38 mm.
Measured by Paul 2026-12-04: wheel 32 dia x 7 wide, hub flush with the tyre, shaft runs the full 7 mm of the wheel,
3 mm between the gearbox face and the tyre, firm push fit; driver = Adafruit DRV8833 (25 x 17 x 3). All as modelled.
From memory / catalogue: Camera Module 3 (25 x 24, holes 21 x 12.5), TF-Luna depth 12.5 (datasheet),
Pi Zero holes 58 x 23.
Rev C (2026-12-25), for nylon: nothing thinner than 1.6 mm. Side walls 1.5 -> 1.7 (tray and clamp bar 0.4 mm wider, 1.3 mm
left to each tyre), bulkhead 1.5 -> 1.7 (towards the motors), camera standoffs 4 -> 5 mm, camera plate 1 mm deeper, LED tab
0.2 mm wider; the camera sits 0.5 mm higher and 0.5 mm towards +y. Motor, Pi, lidar, driver and clamp-screw positions unchanged.
Rev B files: mech/revB_2026-12-11_fitcheck_fixes/.
Rev B, from Paul's fit check of the PLA print (2026-12-11):
- Clamp bar ("cover"): the camera-end bar ran 1.65 mm into the camera plate and LED tab (the old check only tested
  the tray against bought parts), so its screw holes could not line up. The bar is 2 mm shorter at that end; holes
  and width unchanged. The second bar never clashed; it is the same part.
- Lidar end: the ear holes fit. The side cheeks used to run 13 mm past the mount wall alongside the lidar; they now
  stop flush with the wall (x = 87), so the print only provides the two screw pillars. The tether notch that was
  cut in the right cheek is gone with it: the tether needs a tie-down somewhere else.
The printed rev A files are kept in mech/order_makelab_2026-12-04/.
Differences from the 2D concept drawing: motors 12 mm apart (was 11) for a 1.7 mm rib between them, and
3 mm between gearbox and wheel (was 2) for the side wall, so the body is 56 mm wide (was 54).
"""
import math
import cadquery as cq

W = 56.0
WHEEL_D, WHEEL_W = 32.0, 7.0
AX_Z = WHEEL_D / 2
MOT_LEN, MOT_X, MOT_Z, ENC_LEN, ENC_OVER, GEAR_LEN = 30.5, 10.0, 12.0, 5.0, 9.0, 9.0
FACE_Y = W / 2 - WHEEL_W - 3.0            # gearbox face, 18
MOTORS = [(18.0, 1, -1), (30.0, -1, 1), (52.0, 1, -1), (64.0, -1, 1)]   # axle x, wheel side, encoder overhang direction
FIT = 0.15
HW = 19.7                                  # half width of the tray (rev C: was 19.5; side walls 1.7 mm)
DECK_Z0, DECK_Z1 = 22.0, 24.0              # deck sits on top of the motors
RIB_Z0 = 10.0
PI_X0, PI_Z0 = 13.5, 25.0
PI_HOLES = [(PI_X0 + 3.5, 11.5), (PI_X0 + 3.5, -11.5), (PI_X0 + 61.5, 11.5), (PI_X0 + 61.5, -11.5)]
PLATE_Y0 = -7.0                            # camera plate starts here (the first motor's encoder board passes beside it)
CAM_Y0, CAM_Y1, CAM_Z0 = -6.5, 18.5, 5.5   # rev C: camera 0.5 mm up and 0.5 mm towards +y, for 1.65 mm of plastic round its screw holes; camera board 25 x 24, mounted upside down so all four holes land on the plate
NOSE_X0, NOSE_X1 = 78.8, 100.0             # rev C: bulkhead 1.7 mm thick (was 1.5)
# TF-Luna, from Paul's photos and caliper 2026-11-19: 35 wide over the two side ears, about 21 tall including
# the connector step, ear holes 2 mm at 30.5 mm centres. Measured by Paul: body 26 wide, 13 deep, hole centres 9 above
# the underside. Body height 18.6 and the step size are scaled from the photos (+-1 mm). Connector on the top face, wires leave upward.
WALL_X0, WALL_X1 = 84.0, 87.0              # mount wall; the ears screw to its front face
LUNA_Z0 = 5.75                             # underside of the lidar body
LUNA_BODY = (WALL_X1, WALL_X1 + 13.0, -13.0, 13.0, LUNA_Z0, LUNA_Z0 + 18.6)
LUNA_STEP = (WALL_X1, WALL_X1 + 7.0, -9.25, 9.25, LUNA_Z0 + 18.6, LUNA_Z0 + 21.25)
EAR_Y, EAR_Z = 15.25, LUNA_Z0 + 9.0
DRV = (80.6, 83.6, -12.5, 12.5, 8.0, 25.0)        # measured by Paul: 25 x 17, just under 3 thick
BOSSES = [(18.0, -16.5), (30.0, 16.5), (52.0, -16.5), (64.0, 16.5)]
CLAMP_X0 = 13.2                            # rev B (was 11.2): clear of the camera plate, which ends at x = 12.85


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), centered=False).translate((min(x0, x1), min(y0, y1), min(z0, z1)))


def cyl_z(x, y, d, z0, z1):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((x, y, z0))


def cyl_x(y, z, d, x0, x1):
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, y, z))


def cyl_y(x, z, d, y0, y1):
    return cq.Workplane("XZ").circle(d / 2).extrude(-(y1 - y0)).translate((x, y0, z))


def tray():
    t = box(11, 80.5, -HW, HW, DECK_Z0, DECK_Z1)                              # deck
    for s in (1, -1):                                                         # side walls with shaft slots
        t = t.union(box(11, 71, s * (FACE_Y), s * HW, RIB_Z0, DECK_Z0))
    ribs = [(11.0, 12.85, PLATE_Y0, HW), (23.15, 24.85, -HW, HW), (35.15, 37.0, -HW, 7.0),
            (45.0, 46.85, -7.0, HW), (57.15, 58.85, -HW, HW), (69.15, 71.0, -HW, 7.0)]
    for x0, x1, y0, y1 in ribs:
        t = t.union(box(x0, x1, y0, y1, RIB_Z0 + 1, DECK_Z0))
    t = t.union(box(11.0, 12.85, PLATE_Y0, HW, CAM_Z0 - 0.5, DECK_Z0))        # camera plate (rib 1, deeper); rev C: its lower edge is 5.0 (was 6.0)
    for y in (CAM_Y0 + 2 + 21, CAM_Y0 + 2):                                    # camera standoffs, 3 mm long
        for z in (CAM_Z0 + 2, CAM_Z0 + 2 + 12.5):
            t = t.union(cyl_x(y, z, 5.0, 8.0, 11.0))                       # rev C: 5 mm (was 4)
    t = t.union(box(11.0, 12.85, -HW, -13.3, 6.0, DECK_Z0))                   # LED tab (rev C: 0.2 wider each side)
    for bx, by in BOSSES:                                                     # clamp screw bosses
        y0, y1 = (by - 3.8, HW) if by > 0 else (-HW, by + 3.8)   # inner face is the motor's end stop, 0.2 mm play
        t = t.union(box(bx - 3, bx + 4, y0, y1, RIB_Z0, DECK_Z0))
    for x, y in PI_HOLES:                                                     # Pi posts
        t = t.union(cyl_z(x, y, 5.5, DECK_Z1, PI_Z0))
    # nose: bulkhead, floor, roof, side walls, driver rail
    t = t.union(box(NOSE_X0, 80.5, -HW, HW, 6.0, 31.0))
    t = t.union(box(80.5, WALL_X1, -HW, HW, 6.0, 8.0))                        # floor under the driver only
    for s in (1, -1):
        t = t.union(box(80.5, WALL_X1, s * 17.8, s * HW, 6.0, 31.0))          # side cheeks, rev B: stop at the mount wall (they tie the pillars to the bulkhead)
        t = t.union(box(WALL_X0, WALL_X1, s * 10.0, s * 17.8, 8.0, 31.0))     # mount wall: two pillars, open between for the lidar's circuit board
    # ---- cuts ----
    for x, side, d in MOTORS:
        y0, y1 = sorted((side * (FACE_Y - 0.2), side * (HW + 0.1)))
        t = t.cut(box(x - 2.6, x + 2.6, y0, y1, RIB_Z0 - 0.1, AX_Z)).cut(cyl_y(x, AX_Z, 5.2, y0, y1))
    for y in (CAM_Y0 + 2 + 21, CAM_Y0 + 2):
        for z in (CAM_Z0 + 2, CAM_Z0 + 2 + 12.5):
            t = t.cut(cyl_x(y, z, 1.7, 7.9, 12.9))
    for z in (12.0, 19.0):                                                    # two 3 mm LEDs
        t = t.cut(cyl_x(-16.5, z, 3.1, 10.9, 12.95))
    for bx, by in BOSSES:
        t = t.cut(cyl_z(bx + 0.5, by, 1.7, RIB_Z0 - 0.1, RIB_Z0 + 8))
    for x, y in PI_HOLES:
        t = t.cut(cyl_z(x, y, 1.7, DECK_Z0 - 0.1, PI_Z0 + 0.1))
    t = t.cut(box(38.0, 44.0, -6.0, 6.0, DECK_Z0 - 0.1, DECK_Z1 + 0.1))       # wire window, middle of the deck
    t = t.cut(box(72.5, 77.5, -6.0, 6.0, DECK_Z0 - 0.1, DECK_Z1 + 0.1))       # wire window near the nose
    t = t.cut(box(NOSE_X0 - 0.1, 80.6, -10.0, 10.0, 10.0, 21.5))              # cable window, bulkhead
    for s in (1, -1):                                                         # M2 self-tapping pilots for the lidar ears
        t = t.cut(cyl_x(s * EAR_Y, EAR_Z, 1.7, WALL_X0 - 0.1, WALL_X1 + 0.1))
    t = t.cut(box(NOSE_X0 - 0.1, 80.6, -8.0, 8.0, 26.0, 31.1))                # lidar wires pass over the driver to the Pi
    return t


def clamp_bar():
    b = box(CLAMP_X0, 36.8, -HW, HW, 8.0, 10.0)
    for bx, by in BOSSES[:2]:
        b = b.cut(cyl_z(bx + 0.5, by, 2.2, 7.9, 10.1))
    return b


def dummies():
    """Simple stand-ins for the bought parts: (name, colour, solid)."""
    out = []
    for i, (x, side, d) in enumerate(MOTORS):
        face, back = side * FACE_Y, side * (FACE_Y - MOT_LEN)
        out.append(("motor%d" % i, "#c9a227", box(x - MOT_X / 2, x + MOT_X / 2, face, back + side * ENC_LEN, AX_Z - MOT_Z / 2, AX_Z + MOT_Z / 2)))
        xa, xb = (x - MOT_X / 2 - ENC_OVER, x + MOT_X / 2) if d < 0 else (x - MOT_X / 2, x + MOT_X / 2 + ENC_OVER)
        out.append(("enc%d" % i, "#2e7d32", box(xa, xb, back, back + side * ENC_LEN, AX_Z - MOT_Z / 2, AX_Z + MOT_Z / 2)))
        ya, yb = sorted((side * (W / 2 - WHEEL_W), side * W / 2))
        out.append(("wheel%d" % i, "#444444", cyl_y(x, AX_Z, WHEEL_D, ya, yb)))
        ya, yb = sorted((face, side * W / 2))
        out.append(("shaft%d" % i, "#999999", cyl_y(x, AX_Z, 3.0, ya, yb)))
    out.append(("pi", "#1565c0", box(PI_X0, PI_X0 + 65, -15, 15, PI_Z0, PI_Z0 + 1.6).union(box(PI_X0 + 6, PI_X0 + 59, -12, 12, PI_Z0 + 1.6, PI_Z0 + 5.0))))
    cam = box(7.0, 8.0, CAM_Y0, CAM_Y1, CAM_Z0, CAM_Z0 + 24).union(box(-0.5, 7.0, 1.0, 10.0, CAM_Z0 + 8, CAM_Z0 + 17))
    out.append(("camera", "#c62828", cam))
    luna = box(*LUNA_BODY).union(box(*LUNA_STEP))
    for s in (1, -1):
        ear = box(WALL_X1, WALL_X1 + 2.0, s * 12.9, s * 17.5, EAR_Z - 2.5, EAR_Z + 2.5).cut(cyl_x(s * EAR_Y, EAR_Z, 2.0, WALL_X1 - 0.1, WALL_X1 + 2.1))
        luna = luna.union(ear)
    out.append(("lidar", "#ef6c00", luna))
    out.append(("driver", "#6a1b9a", box(*DRV)))
    return out


def render(parts, name, elev, azim, title):
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import to_rgb
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(9, 6.5)); ax = fig.add_subplot(111, projection="3d")
    light = np.array([0.35, -0.5, 0.8]); light /= np.linalg.norm(light)
    faces, cols = [], []
    for _, colour, wp in parts:
        v, tri = wp.val().tessellate(0.15)
        v = np.array([(p.x, p.y, p.z) for p in v]); tri = np.array(tri)
        f = v[tri]
        n = np.cross(f[:, 1] - f[:, 0], f[:, 2] - f[:, 0]); ln = np.linalg.norm(n, axis=1); ln[ln == 0] = 1
        shade = 0.45 + 0.55 * np.abs((n / ln[:, None]) @ light)
        faces.append(f); cols.append(np.outer(shade, to_rgb(colour)))
    # one collection for everything, so matplotlib depth-sorts triangle by triangle
    ax.add_collection3d(Poly3DCollection(np.concatenate(faces), facecolors=np.concatenate(cols), edgecolors="none"))
    ax.set_xlim(-5, 105); ax.set_ylim(-55, 55); ax.set_zlim(-39, 71)
    ax.set_box_aspect((1, 1, 1), zoom=1.75); ax.view_init(elev=elev, azim=azim); ax.set_axis_off(); ax.set_title(title, fontsize=11)
    fig.savefig(name, dpi=120, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    t, c = tray(), clamp_bar()
    for name, part in (("tray", t), ("clamp_bar", c)):
        s = part.val(); assert s.isValid(), name
        cq.exporters.export(part, name + ".step"); cq.exporters.export(part, name + ".stl", tolerance=0.02, angularTolerance=0.1)
        bb = s.BoundingBox()
        print("%-9s %.1f x %.1f x %.1f mm, %.1f cm3, %d solid(s)" % (name, bb.xlen, bb.ylen, bb.zlen, s.Volume() / 1000, len(part.solids().vals())))
    c2 = c.translate((34, 0, 0))
    for n, bar in (("camera-end clamp bar", c), ("second clamp bar", c2)):      # the printed parts must not overlap each other
        i = t.intersect(bar)
        assert not i.solids().size() or i.val().Volume() < 0.01, "tray overlaps the " + n
    assert len(t.solids().vals()) == 1, "tray is not one piece"
    d = dummies()
    asm = cq.Assembly()
    for n, col, wp in [("tray", "#d9d9d9", t), ("clamp_a", "#9e9e9e", c), ("clamp_b", "#9e9e9e", c2)] + d:
        asm.add(wp, name=n, color=cq.Color(*[int(col[i:i + 2], 16) / 255 for i in (1, 3, 5)]))
    asm.save("assembly.step")
    # interference check: tray against every bought part
    for n, col, wp in d:
        v = t.intersect(wp).val().Volume() if t.intersect(wp).solids().size() else 0.0
        if v > 0.5 and not n.startswith("shaft"):
            print("  CLASH tray vs %s: %.1f mm3" % (n, v))
    allp = [("tray", "#d9d9d9", t), ("ca", "#9e9e9e", c), ("cb", "#9e9e9e", c2)] + d
    render(allp, "render_top.png", 32, -125, "Femtobot, camera end toward the viewer")
    render(allp, "render_face.png", 22, -40, "Femtobot, lidar face toward the viewer")
    render([("tray", "#d9d9d9", t)], "render_tray.png", -30, -120, "Tray alone, seen from underneath")
