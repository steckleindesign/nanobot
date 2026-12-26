"""Picture of the simple X330 walker standing, with its leads and main dimensions. Run: python picture.py"""
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.colors import to_rgb
from rig import *
from wires import tube, smooth
sys.path.insert(0, str(H.parent)); from dimlines import dims, bounds, caption
items = [(BODY["pan"], "#d8d2c4"), (BODY["lid"], "#c9c2b2"), (BODY["cam"], "#2e7d32"), (BODY["lens"], "#222222")]; body_n = 2
COL = dict(h101="#3a3a3a", s102="#3a3a3a", knee="#3b6fd4", horn_knee="#888888", link="#e8e3d6", foot="#3b6fd4", horn_foot="#888888", shin="#e8e3d6", boot="#444444")
leads = []
for leg in range(4):
    M = place(leg); A, B, C = frames(*STAND); sx, sy = (1, 1, -1, -1)[leg], (1, -1, 1, -1)[leg]
    for d, F in ((LEGA, A), (G1, B), (G2, C)):
        for n, m in d.items():
            if "screw" not in n: items.append((moved(m, M @ F), COL[n]))
    items += [(moved(MOUNT["hip_servo"], M), "#3b6fd4"), (moved(MOUNT["s101"], M), "#3a3a3a")]
    P = lambda F, p: (F @ np.append(np.array(p, float), 1))[:3]; kz = K.KZ0; AK = A @ MK      # leads: routes drawn by hand along the parts, NOT collision-tested
    px = S.PLUGX[0 if sx > 0 else 1]; xs = S.XF - S.WALL - 5.5 if sx > 0 else S.XR + S.WALL + 5.5; ys = sy * (S.YA - 9)
    w = [[(px, S.SHIFT + sy * 36.5, 10.3), (px, S.SHIFT + sy * 41, 11), (xs, ys, 20), (xs, ys, 34.5)] + [P(M, v) for v in ((-9, -17, 37.5), (-9, -11, 35), (-9, -8, 30))],
         [P(M, v) for v in [(-9, 8, 30), (-9, 9.5, 34), P(A, (18, 8, 17)), P(A, (30, -6, 15)), P(AK, (-4, -13.4, kz + 10.5)), P(AK, (-3.5, -10.4, kz + 8))]],
         [P(M, v) for v in [P(AK, (-3.5, -10.4, kz - 8)), P(AK, (-4, -13.4, kz - 10.5)), P(AK, (-3, -13.8, kz - 16)), P(B, (12, -13.6, -15.5)), P(B, (27, -13.8, -15)), P(B, (33.5, -13.4, -11.5)), P(B, (36, -10.4, -8))]]]
    leads += [(tube(smooth(q), 1.6), "#f08a00") for q in w]
bb, ab = bounds(items[:body_n]), bounds(items)
light = np.array([0.35, -0.5, 0.8]); light /= np.linalg.norm(light); cen = ab.mean(0); R_ = 175
fig = plt.figure(figsize=(21, 8))
for k, (el, az, ttl, zoom) in enumerate(((28, -58, "from the front left", 1.5), (16, 168, "from behind: opening for XT30, USB-C, switch, USB-C", 1.3), (90, -90, "from above (front at the right), mm", 1.25))):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d"); faces, cols = [], []
    for m, c in items + leads:
        f = m.vertices[m.faces]; n = np.cross(f[:, 1] - f[:, 0], f[:, 2] - f[:, 0]); ln = np.linalg.norm(n, axis=1); ln[ln == 0] = 1
        faces.append(f); cols.append(np.outer(0.45 + 0.55 * np.abs((n / ln[:, None]) @ light), to_rgb(c)))
    ax.add_collection3d(Poly3DCollection(np.concatenate(faces), facecolors=np.concatenate(cols), edgecolors="none"))
    ax.set_xlim(cen[0] - R_, cen[0] + R_); ax.set_ylim(cen[1] - R_, cen[1] + R_); ax.set_zlim(cen[2] - R_, cen[2] + R_); ax.set_box_aspect((1, 1, 1), zoom=zoom); ax.view_init(elev=el, azim=az); ax.set_axis_off(); ax.set_title(ttl, fontsize=12)
    if k == 2: dims(ax, bb, ab)
fig.suptitle("Simple X330 walker: rev F board in a plain box, hip servos across the front and rear walls, ROBOTIS frames (dark), rev F thigh / shin prints, Camera Module 3 in front.\nOrange = servo leads, one chain per leg (routes drawn by hand, not collision-tested)", fontsize=12)
fig.text(0.5, 0.03, caption(bb, ab, "hip 45, thigh up 20, shins plumb"), ha="center", fontsize=13)
fig.tight_layout(rect=(0, 0.06, 1, 0.95)); fig.savefig(str(OUT / "assembly.png"), dpi=80)
print(caption(bb, ab, "hip 45, thigh up 20, shins plumb"))
