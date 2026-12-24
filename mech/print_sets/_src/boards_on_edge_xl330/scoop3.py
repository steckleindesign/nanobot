"""Scoop for the XL330 set, third form (SCOOP CHANGE REVERSED, 2026-12-24 evening): a TRAY ONLY; a FRONT LEG sweeps things into it.
  scoop_tray     nose rail: saddle, spine, and a tray lying ahead of the nose: floor, a back wall (at the nose) and a front wall (far end),
                 and NO side walls: both long sides are mouths, each with a lip at the floor and a 45 deg ramp.
Why the mouths are at the sides: a front hip cannot turn its leg further in than about 6 deg short of straight ahead (the knee cradle
meets the tub), so a front foot never reaches the centre line ahead of the nose and cannot pull anything straight back over a front
lip. What a front leg can do is put its foot down outside a thing lying beside the tray and draw it INWARD, across the side lip.
The left leg serves the left mouth, the right leg the right one. The two walls stop the load fore and aft.
To pick up the robot lowers its body by g.SC_UP so that the tray lies on the floor; standing, the tray rides g.SC_UP above it.
Heights are above the tray's underside. Drawn in the chassis frame from the same `g` as tools6.py. Importing builds nothing."""
import cadquery as cq
import tools6 as T6
from tools6 import box, SAD

HW, WALL, FLR, WH = 21.0, 2.0, 2.0, 12.0     # tray: half width (as wide as a front foot can reach across, see boards_on_edge_xl330.py), walls, floor, wall height
LIP = 0.6                                    # each side edge of the floor, then a 45 deg ramp up to FLR
BRICK = (31.8, 15.8, 9.6)


def geo(g):
    x0 = g.NX + SAD - 3.0
    return x0, x0 + g.SC_L, g.FLOOR + g.SC_UP     # back wall's rear face, front wall's front face, underside


def tray(g):
    x0, xl, F = geo(g)
    k = box(x0, xl, -HW, HW, F, F + FLR).union(box(x0, x0 + WALL, -HW, HW, F, F + WH)).union(box(xl - WALL, xl, -HW, HW, F, F + WH))
    r = FLR - LIP
    for sy in (1, -1):                                                                        # side lips
        pts = [(sy * (HW - r), F + FLR + 0.01), (sy * (HW + 0.01), F + LIP), (sy * (HW + 0.01), F + FLR + 0.01)]
        k = k.cut(cq.Workplane("YZ").polyline(pts).close().extrude(xl - x0 - 2 * WALL + 0.02).translate((x0 + WALL - 0.01, 0, 0)))
    k = T6.saddle(g).union(k).union(T6.spine(g, F + 0.1))
    return T6.finish(k, g)


def inside(g, x, y, hx, hy):
    """Brick (centre x, y, half sizes) wholly on the flat floor between the walls?"""
    x0, xl, F = geo(g)
    return x0 + WALL <= x - hx and x + hx <= xl - WALL and abs(y) + hy <= HW - (FLR - LIP)
