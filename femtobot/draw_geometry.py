"""Concept geometry for the femtobot (under-appliance wheeled robot). All sizes in mm.
Run:  uv run --with matplotlib python draw_geometry.py   -> geom_top.svg, geom_side.svg, geom_front.svg
x = toward the lidar face, y = left, z = up. Origin: camera end, centre line, floor.

Motors: Adafruit 4638 (N20, 1:50, magnetic encoder). Measured by Paul 2026-11-19: 30.5 mm long
from gearbox face to the back; encoder board 19 x 12 mm, 5 mm deep with its connector. The board
overhangs the motor by 9 mm on one side, in the direction of the motor's 10 mm thickness, and the
cable leaves that way. So each motor lies on its narrow side (10 mm along the robot, 12 mm tall)
and its encoder board overhangs horizontally, away from the neighbouring motor.

Ends (Paul 2026-11-19): TF-Luna lidar at one end as the robot's "face"; camera at the other end,
which leads when the robot is on a mission.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

L, W = 100.0, 56.0                 # envelope
WHEEL_D, WHEEL_W = 32.0, 7.0      # Pololu 32 x 7 mm, 3 mm D bore (catalogue)
R = WHEEL_D / 2
MOT_LEN = 30.5                    # gearbox face -> back of encoder (measured)
MOT_X, MOT_Z = 10.0, 12.0         # motor on its narrow side: 10 along x, 12 tall
GEAR_LEN = 9.0
ENC_LEN = 5.0                     # encoder board + connector at the back end (measured)
ENC_OVER = 9.0                    # board overhang beyond the motor body (19 - 10)
HUB_GAP = 3.0                     # gearbox face -> wheel inner face
# (axle x, side: +1 = wheel on the left, overhang direction along x)
MOTORS = [(18.0, 1, -1), (30.0, -1, 1), (52.0, 1, -1), (64.0, -1, 1)]
BOARD = (11.0, 80.5, 19.5, 22.0, 2.0)       # x0, x1, half width, z bottom, thickness
PI = (13.5, 78.5, -15.0, 15.0, 25.0, 1.6, 3.4)  # x0, x1, y0, y1, z bottom, pcb, tallest part (5 mm total, measured)
CAM = (0.0, 8.0, -7.0, 18.0, 5.0, 29.0)    # Camera Module 3: 25 x 24 mm board, 11.5 deep, facing out of the camera end
LEDS = [(10.0, -16.5)]
DRV = (80.6, 83.6, -12.5, 12.5, 8.0, 25.0)   # Adafruit DRV8833 breakout, 25 x 17 x 3 mm (measured), upright
LUNA = (87.0, 100.0, -13.0, 13.0, 5.75, 24.35) # TF-Luna body 26 x 13 (measured), 18.6 tall (from photos); ears and connector step drawn separately
CAP = (41.0, 16.0, 4.0, 5.0)                # optional capacitor: x, z, radius, half length along y
GAP = 38.1                                  # measured clearance under fridge / stove (1.5 in)

C = dict(wheel="#444444", motor="#c9a227", gear="#8a6d1a", enc="#2e7d32", board="#2e7d32", pi="#1565c0",
         cam="#c62828", drv="#6a1b9a", cap="#00838f", luna="#ef6c00")


def dim(ax, p, q, text, off=(0, 0)):
    ax.annotate("", p, q, arrowprops=dict(arrowstyle="<->", lw=0.8, color="k"))
    ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, ha="center", va="center", fontsize=8)


def note(ax, text, at, txt, color="k", **k):
    ax.annotate(text, at, txt, fontsize=8, color=color, va="center", arrowprops=dict(arrowstyle="-", lw=0.6, color=color), **k)


def finish(fig, ax, name, xl, yl):
    ax.set_aspect("equal"); ax.set_xlim(*xl); ax.set_ylim(*yl); ax.axis("off")
    fig.savefig(name, bbox_inches="tight", pad_inches=0.05); plt.close(fig)


def rect(ax, x0, x1, y0, y1, **k):
    ax.add_patch(Rectangle((min(x0, x1), min(y0, y1)), abs(x1 - x0), abs(y1 - y0), **k))


def motor_y(side):
    face = side * (W / 2 - WHEEL_W - HUB_GAP)
    return face, face - side * MOT_LEN


def top():
    fig, ax = plt.subplots(figsize=(8.4, 5.6))
    rect(ax, 0, L, -W / 2, W / 2, fill=False, ls="--", lw=0.8, ec="0.4")
    for x, side, d in MOTORS:
        rect(ax, x - R, x + R, side * W / 2, side * (W / 2 - WHEEL_W), fc=C["wheel"], ec="k")
        face, back = motor_y(side)
        rect(ax, x - MOT_X / 2, x + MOT_X / 2, face, back, fc=C["motor"], ec="k", alpha=0.9)
        rect(ax, x - MOT_X / 2, x + MOT_X / 2, face, face - side * GEAR_LEN, fc=C["gear"], ec="k")
        xa, xb = (x - MOT_X / 2 - ENC_OVER, x + MOT_X / 2) if d < 0 else (x - MOT_X / 2, x + MOT_X / 2 + ENC_OVER)
        rect(ax, xa, xb, back, back + side * ENC_LEN, fc=C["enc"], ec="k", alpha=0.85)
        xw = xa if d < 0 else xb
        for k in range(3):
            yy = back + side * (1.2 + 1.3 * k)
            ax.plot([xw, xw + d * 3.0], [yy, yy], color="#b71c1c", lw=0.9)
        ax.plot([x, x], [face, side * W / 2], color="k", lw=2)
    x0, x1, hw, _, _ = BOARD
    rect(ax, x0, x1, -hw, hw, fill=False, ec=C["board"], lw=2)
    x0, x1, y0, y1 = PI[:4]
    rect(ax, x0, x1, y0, y1, fc=C["pi"], ec=C["pi"], alpha=0.16, lw=1.5)
    ax.text(46, -1.2, "Pi Zero 2 W, flat on top", color=C["pi"], fontsize=9, ha="center")
    x0, x1, y0, y1 = CAM[:4]
    rect(ax, x0, x1, y0, y1, fc=C["cam"], ec="k", alpha=0.6)
    ax.text((x0 + x1) / 2, (y0 + y1) / 2, "camera", rotation=90, ha="center", va="center", fontsize=8, color="w")
    for p in LEDS:
        ax.add_patch(Circle(p, 1.2, fc="#ffd600", ec="k"))
    x0, x1, y0, y1 = DRV[:4]
    rect(ax, x0, x1, y0, y1, fc=C["drv"], ec="k", alpha=0.75)
    x0, x1, y0, y1 = LUNA[:4]
    rect(ax, x0, x1, y0, y1, fc=C["luna"], ec="k", alpha=0.75)
    ax.text((x0 + x1) / 2, 0, "TF-Luna", rotation=90, ha="center", va="center", fontsize=8)
    for s in (1, -1):
        rect(ax, 87, 89, s * 13, s * 17.5, fc=C["luna"], ec="k")
        rect(ax, 84, 87, s * 10, s * 17.8, fc="0.75", ec="k")
    note(ax, "lidar screws to two pillars\nby its side ears", (86, 16), (106, 34))
    rect(ax, CAP[0] - CAP[2], CAP[0] + CAP[2], -CAP[3], CAP[3], fill=False, ec=C["cap"], ls="--", lw=1.2)
    note(ax, "optional capacitor", (41, 4.5), (41, 33), C["cap"], ha="center")
    note(ax, "motor driver board,\nupright", (82, -11), (106, -22), C["drv"])
    note(ax, "printed tray deck\n(motors clamped underneath)", (72, 19.5), (106, 22), C["board"])
    note(ax, "LED headlights", LEDS[0], (-30, -20))
    note(ax, "motor", (18, 4), (-30, 8))
    note(ax, "gearbox end", (18, 15), (-30, 16))
    note(ax, "encoder board,\ncable leaves sideways", (8, -10), (-30, -10))
    note(ax, "32 x 7 mm wheel", (22, -23.5), (-30, -27))
    dim(ax, (0, -32), (L, -32), "about %.0f mm" % L, off=(0, -2.2))
    dim(ax, (L + 4, -W / 2), (L + 4, W / 2), "%.0f" % W, off=(3, 0))
    dim(ax, (18, 31), (30, 31), "12", off=(0, 2))
    dim(ax, (18, 36), (52, 36), "34 between axles", off=(0, 2))
    ax.annotate("", (-30, 41), (-14, 41), arrowprops=dict(arrowstyle="->", lw=1.5))
    ax.text(-12, 41, "mission direction", fontsize=8, ha="left", va="center")
    ax.text(L + 9, 4, "lidar face", fontsize=8, ha="left")
    ax.text(47, 47, "Top view", fontsize=10, ha="center", weight="bold")
    finish(fig, ax, "geom_top.svg", (-34, 130), (-37, 50))


def side():
    fig, ax = plt.subplots(figsize=(8.4, 4.0))
    ax.plot([-8, 104], [0, 0], color="k", lw=1.5)
    ax.plot([-8, 104], [GAP, GAP], color="0.3", lw=1.5)
    ax.text(105, GAP, "underside of fridge, 38 mm (1.5 in)", fontsize=8, va="center")
    ax.text(105, 0, "floor", fontsize=8, va="center")
    ax.plot([-8, 104], [WHEEL_D, WHEEL_D], color="0.5", lw=0.7, ls=":")
    ax.text(105, WHEEL_D, "wheel tops, 32 mm (1.26 in)", fontsize=8, va="center")
    for x, s, d in MOTORS:
        if s < 0:
            ax.add_patch(Circle((x, R), R, fill=False, ec="0.5", ls="--", lw=1))
    for x, s, d in MOTORS:
        if s > 0:
            ax.add_patch(Circle((x, R), R, fc=C["wheel"], ec="k", alpha=0.35))
    for x, s, d in MOTORS:
        xa, xb = (x - MOT_X / 2 - ENC_OVER, x - MOT_X / 2) if d < 0 else (x + MOT_X / 2, x + MOT_X / 2 + ENC_OVER)
        rect(ax, xa, xb, R - MOT_Z / 2, R + MOT_Z / 2, fc=C["enc"], ec="k", alpha=0.6)
        rect(ax, x - MOT_X / 2, x + MOT_X / 2, R - MOT_Z / 2, R + MOT_Z / 2, fc=C["motor"], ec="k")
    x0, x1, _, zb, t = BOARD
    rect(ax, x0, x1, zb, zb + t, fc=C["board"], ec="k")
    x0, x1, _, _, zb, t, tall = PI
    rect(ax, x0, x1, zb, zb + t, fc=C["pi"], ec="k")
    rect(ax, x0 + 4, x1 - 4, zb + t, zb + t + tall, fc=C["pi"], ec="none", alpha=0.25)
    rect(ax, 87, 94, 24.35, 27.0, fc=C["luna"], ec="k", alpha=0.65)
    for key, part in (("cam", CAM), ("drv", DRV), ("luna", LUNA)):
        x0, x1, _, _, z0, z1 = part
        rect(ax, x0, x1, z0, z1, fc=C[key], ec="k", alpha=0.65)
    dim(ax, (-5, 0), (-5, WHEEL_D), "32", off=(-3, 0))
    dim(ax, (40.5, 0), (40.5, R - MOT_Z / 2), "10 clear", off=(0, -7.5))
    dim(ax, (99, WHEEL_D), (99, GAP), "6", off=(2.5, 0))
    note(ax, "Pi Zero 2 W", (30, 29), (22, 35.3), C["pi"])
    note(ax, "camera", (6, 27), (-10, 35.3), C["cam"])
    note(ax, "TF-Luna", (95, 22), (86, 35.3), C["luna"])
    ax.text(48, 44, "Side view (left wheels shaded, right wheels dashed, encoder boards green)", fontsize=10, ha="center", weight="bold")
    finish(fig, ax, "geom_side.svg", (-14, 158), (-4, 47))


def face():
    """Looking at the lidar end; the robot's left is on the right of the picture."""
    fig, ax = plt.subplots(figsize=(4.4, 3.6))
    ax.plot([-38, 38], [0, 0], color="k", lw=1.5)
    ax.plot([-38, 38], [GAP, GAP], color="0.3", lw=1.5)
    for s in (1, -1):
        rect(ax, s * W / 2, s * (W / 2 - WHEEL_W), 0, WHEEL_D, fc=C["wheel"], ec="k")
    _, _, hw, zb, t = BOARD
    rect(ax, -hw, hw, zb, zb + t, fc=C["board"], ec="k")
    _, _, y0, y1, zb, t, tall = PI
    rect(ax, y0, y1, zb, zb + t, fc=C["pi"], ec="k")
    rect(ax, y0 + 3, y1 - 3, zb + t, zb + t + tall, fc=C["pi"], ec="none", alpha=0.25)
    _, _, y0, y1, z0, z1 = LUNA
    rect(ax, y0, y1, z0, z1, fc=C["luna"], ec="k", alpha=0.85)
    rect(ax, -9.25, 9.25, z1, z1 + 2.65, fc=C["luna"], ec="k", alpha=0.85)
    for s in (1, -1):
        rect(ax, s * 13, s * 17.5, z0 + 6.5, z0 + 11.5, fc=C["luna"], ec="k", alpha=0.85)
        ax.add_patch(Circle((s * 15.25, z0 + 9), 1.0, fc="w", ec="k"))
    for yy in (-6.0, 6.0):
        ax.add_patch(Circle((yy, (z0 + z1) / 2), 5.0, fc="#222222", ec="k"))
        ax.add_patch(Circle((yy + 1.5, (z0 + z1) / 2 + 1.5), 1.6, fc="w", ec="none", alpha=0.7))
    dim(ax, (-W / 2, -5), (W / 2, -5), "%.0f mm" % W, off=(0, -2.5))
    ax.text(0, 43, "Lidar end, the robot's face", fontsize=9, ha="center", weight="bold")
    finish(fig, ax, "geom_front.svg", (-40, 40), (-10, 46))


if __name__ == "__main__":
    top(); side(); face()
    f, back = motor_y(1)
    print("motor back end to far wheel inner face: %.1f mm" % (back + W / 2 - WHEEL_W))
    print("envelope %.1f x %.0f; stack top %.1f of %.1f" % (L, W, PI[4] + PI[5] + PI[6], WHEEL_D))
    print("camera to rear motor: %.1f mm" % (MOTORS[0][0] - MOT_X / 2 - CAM[1]))
