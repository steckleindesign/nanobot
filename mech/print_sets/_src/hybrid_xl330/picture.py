"""Picture of the rev F robot from the print-set STEP files, with leads and main dimensions. Run: python picture.py"""
import sys, os; sys.path.insert(0, ".")
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.colors import to_rgb
from wires import *; from sreach import _O
import body, pathlib
sys.path.insert(0, str(pathlib.Path('.').resolve().parent)); from dimlines import dims, bounds, caption
ST = (45, -32.3, 57.7); st = lambda n: tm(cq.importers.importStep(str(_O / (n + ".step"))), .15)
it = [(st("pan"), "#d8d2c4"), (st("lid"), "#c9c2b2"), (st("tray"), "#e6e1d5"), (st("drawer"), "#bdb6a6")]
for pad in (body.led_pad(), body.led_pad().mirror("XZ")):
    it.append((tm(pad.translate((0.2, 0, 0)).intersect(body.d.box(60, 70, -45, 45, 39.2, 47.8)), .15), "#f2c200"))
body_n = len(it)
COL = dict(hip="#3b6fd4", knee="#3b6fd4", foot="#3b6fd4", micro="#6a2c91", shoe="#444444", fpad="#444444", boot="#444444")
leads = []
for leg in range(4):
    fr = frames(leg, *ST); my = np.diag([1, -1 if leg in (1, 2) else 1, 1, 1.]); H = T((1,1,-1,-1)[leg]*HX, (1,-1,1,-1)[leg]*HY, HB) @ RZ((0,0,180,180)[leg])
    for n, (f, m) in K.PARTS.items():
        if (leg < 2 and n in ("shin", "boot")) or (leg > 1 and n in CLAW): continue
        m = m.copy()
        if n in CLAW: m.apply_transform(np.diag([1, 1, -1, 1.]))
        if n in ("finger", "fpad"): m.apply_transform(openby(24, -1))
        m.apply_transform((H if f == "fixed" else fr[f]) @ my)
        it.append((m, COL.get(n, "#888888" if n.startswith("horn") else "#e8e3d6")))
    for n, (k, p) in leg_wires(leg, ST).items(): leads.append((tube(smooth(p), 1.6 if k != "claw" else 1.3), {"A": "#f08a00", "B": "#f08a00", "claw": "#c0108a"}[k]))
for n, (k, p) in fixed_wires().items(): leads.append((tube(smooth(p), 2.2), "#c00000"))
it.append((cbox((-33.5, 0, 6.8), (56, 72, 1.6)), "#0c4a22"))
for n in ("J1", "J2", "J3", "SW201"):
    x, y, a, b, h, sd = PARTS_B[n]; it.append((cbox((x, y, 7.6 + h/2), (a, b, h)), "#e0a000" if n == "J1" else "#9a9aa0"))
bb = bounds(it[:body_n]); ab = bounds(it); CAP = caption(bb, ab, 'the pose of the wiring pictures')
light = np.array([0.35, -0.5, 0.8]); light /= np.linalg.norm(light)
fig = plt.figure(figsize=(21, 7.5))
for k, (el, az, ttl, zoom, cen) in enumerate(((26, -52, "from the front left: orange = servo leads, pink = claw leads, yellow = LED pads", 1.6, (10, 0, 5)), (14, 172, "from behind: rear opening, red = power cable", 1.6, (-10, 0, 5)), (90, -90, "from above (front at the right), mm", 1.2, (10, 0, 5)))):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d"); faces, cols = [], []
    for m, c in it + leads:
        f = m.vertices[m.faces]; nn = np.cross(f[:, 1] - f[:, 0], f[:, 2] - f[:, 0]); ln = np.linalg.norm(nn, axis=1); ln[ln == 0] = 1
        faces.append(f); cols.append(np.outer(0.45 + 0.55 * np.abs((nn / ln[:, None]) @ light), to_rgb(c)))
    ax.add_collection3d(Poly3DCollection(np.concatenate(faces), facecolors=np.concatenate(cols), edgecolors="none"))
    R_ = 170; ax.set_xlim(cen[0]-R_, cen[0]+R_); ax.set_ylim(cen[1]-R_, cen[1]+R_); ax.set_zlim(cen[2]-R_, cen[2]+R_); ax.set_box_aspect((1, 1, 1), zoom=zoom); ax.view_init(elev=el, azim=az); ax.set_axis_off(); ax.set_title(ttl, fontsize=12)
    if k == 2: dims(ax, bb, ab)
fig.suptitle("Rev F robot from the print-set files of 2026-12-26: chained leg leads, LED pads on the lid, wider rear opening", fontsize=13)
fig.text(0.5, 0.03, CAP, ha="center", fontsize=13)
fig.tight_layout(rect=(0, 0.06, 1, 0.96)); fig.savefig(str(_O / "assembly.png"), dpi=80); print(CAP)
