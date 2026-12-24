"""Round 4 shared measures, so twenty designs can be compared. Import only; do not edit from a design folder.
Units mm, g. Objects are cadquery solids sitting on z = 0, centred on x = y = 0."""
import math
import numpy as np

SERVO_G, MICRO_G, BOARDS_G = 53.0, 13.4, 60.0      # BOARDS_G: both boards with parts, ASSUMED
MASS = {'brick': 2.3, 'small brick': 1.2, 'cap': 2.0, 'wrapper': 3.0}
RED, YELLOW, BLUE = (0.80, 0.08, 0.06), (0.95, 0.72, 0.05), (0.06, 0.25, 0.75)


def _studs(nx, ny):
    import cadquery as cq
    b = cq.Workplane('XY').box(8 * nx - 0.2, 8 * ny - 0.2, 9.6, centered=(True, True, False))
    return b.union(cq.Workplane('XY').workplane(offset=9.6).rarray(8, 8, nx, ny).circle(2.4).extrude(1.8))


def brick(): return _studs(4, 2)
def small_brick(): return _studs(2, 2)


def cap():
    import cadquery as cq
    return cq.Workplane('XY').circle(15).extrude(12).edges('>Z').fillet(1.5)


def wrapper():
    """Crumpled wrapper: plain rounded 50 x 35 x 20 block, a placeholder."""
    import cadquery as cq
    return cq.Workplane('XY').box(50, 35, 20, centered=(True, True, False)).edges().fillet(6)


def basket_numbers(length, width, depth, volume_ml=None):
    """Inside size -> dict(ml, bricks). Pass volume_ml when the basket is not a plain box."""
    ml = length * width * depth / 1000.0 if volume_ml is None else volume_ml
    return dict(ml=round(ml), bricks=int(ml * 0.45 / 5.73))


def com(items):
    """items: [(grams, (x, y, z)), ...] -> (total grams, centre of mass)."""
    m = np.array([i[0] for i in items], float)
    p = np.array([i[1] for i in items], float)
    return float(m.sum()), (m[:, None] * p).sum(0) / m.sum()


def balance_margin(c, feet):
    """Smallest distance in plan from the centre of mass c to the edges of the support polygon (feet as (x, y),
    any order, three or more). Positive = inside, negative = outside."""
    f = np.array([(q[0], q[1]) for q in feet], float)
    mid = f.mean(0)
    f = f[np.argsort(np.arctan2(f[:, 1] - mid[1], f[:, 0] - mid[0]))]
    out = []
    for a, b in zip(f, np.roll(f, -1, axis=0)):
        e = b - a
        out.append((e[0] * (c[1] - a[1]) - e[1] * (c[0] - a[0])) / math.hypot(*e))
    return float(min(out))


def insertion(path, target):
    """path: 4x4 poses of the moving coupling half (z = push axis), target: its seated 4x4 pose.
    Returns [(mm still to go, sideways mm, tilt deg, twist deg), ...] for comparing with the lead-in."""
    T, rows = np.linalg.inv(np.asarray(target, float)), []
    for P in path:
        R = T @ np.asarray(P, float)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        twist = math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))
        rows.append((abs(float(R[2, 3])), math.hypot(R[0, 3], R[1, 3]), tilt, twist))
    return rows
