"""Dimension lines for the assembly pictures (top view of a matplotlib 3D axis) and the caption with the heights."""
import numpy as np
def bounds(items): return np.array([np.min([m.bounds[0] for m, _ in items], axis=0), np.max([m.bounds[1] for m, _ in items], axis=0)])
def dims(ax, bb, ab, gap=16, col="#b00020", col2="#1a1a1a"):
    """bb = body bounds, ab = bounds of everything (2 x 3 arrays). Overall: below and right; body: above and left."""
    z = ab[1, 2] + 5
    def line(p, q, txt, off, c, va, ha, rot=0):
        ax.plot([p[0], q[0]], [p[1], q[1]], [z, z], color=c, lw=1.6, zorder=50)
        for e in (p, q):
            d = np.array([-(q[1] - p[1]), q[0] - p[0]], float); d = d / np.linalg.norm(d) * 5; ax.plot([e[0] - d[0], e[0] + d[0]], [e[1] - d[1], e[1] + d[1]], [z, z], color=c, lw=1.6, zorder=50)
        m = (np.array(p) + q) / 2 + off; ax.text(m[0], m[1], z, txt, color=c, fontsize=12, ha=ha, va=va, rotation=rot, zorder=60)
    (ax0, ay0), (ax1, ay1) = ab[0, :2], ab[1, :2]; (bx0, by0), (bx1, by1) = bb[0, :2], bb[1, :2]
    line((ax0, ay0 - gap), (ax1, ay0 - gap), "overall length %.0f" % (ax1 - ax0), (0, -6), col, "top", "center")
    line((ax1 + gap, ay0), (ax1 + gap, ay1), "overall width %.0f" % (ay1 - ay0), (6, 0), col, "center", "left", 90)
    line((bx0, ay1 + gap), (bx1, ay1 + gap), "body length %.0f" % (bx1 - bx0), (0, 6), col2, "bottom", "center")
    line((ax0 - gap, by0), (ax0 - gap, by1), "body width %.0f" % (by1 - by0), (-6, 0), col2, "center", "right", 90)
def caption(bb, ab, pose):
    return ("Body: %.0f long x %.0f wide x %.0f high.   Standing as drawn (%s): %.0f long x %.0f wide x %.0f high, underside %.0f mm above the floor.   All in mm."
            % (bb[1, 0] - bb[0, 0], bb[1, 1] - bb[0, 1], bb[1, 2] - bb[0, 2], pose, ab[1, 0] - ab[0, 0], ab[1, 1] - ab[0, 1], ab[1, 2] - ab[0, 2], bb[0, 2] - ab[0, 2]))
