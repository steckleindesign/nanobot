"""Overall dimensions of the hybrid, measured on the meshes; writes dimensions.png (top, front, side)."""
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from sreach import *; from reach import mesh, W0, ids
O = K.HERE.parents[1] / "hybrid_xl330"; st = lambda n: tm(cq.importers.importStep(str(O / (n + ".step"))))
body = [("pan", st("pan"), "#c46a4a"), ("lid", st("lid"), "#c46a4a"), ("drawer", st("drawer"), "#d08a6c"), ("tray", st("tray"), "#ecca98")]
body += [("cam", mesh(j, W0[j]), "#222222") for j in range(14) if NAMES[ids[j]] in ("cam_tool", "lens", "rim")]
def legs(belly):
    t = np.degrees(np.arcsin((70 - belly - KZ) / K.FEM)); out = []
    for leg in range(4):
        fr = frames(leg, 45, t, t + 90); hm = T((1,1,-1,-1)[leg]*HX, (1,-1,1,-1)[leg]*HY, HB) @ RZ((0,0,180,180)[leg])
        for n, (f, m) in K.PARTS.items():
            if (leg < 2 and n in ("shin", "boot")) or (leg > 1 and n in CLAW): continue
            m = m.copy()
            if n in CLAW: m.apply_transform(np.diag([1, 1, -1, 1.]))
            if n in ("finger", "fpad"): m.apply_transform(openby(24, -1))
            if leg in (1, 2): m.apply_transform(np.diag([1, -1, 1, 1.]))
            m.apply_transform(hm if f == "fixed" else fr[f]); out.append((n, m, "#3a3d42" if n in ("hip","knee","foot","micro","shoe","boot","fpad") else "#8b5a48"))
    return out
def ext(it): b = np.array([m.bounds for _, m, _ in it]); return b[:, 0].min(0), b[:, 1].max(0)
L = legs(41.4); A = body + L
for nm, it in (("whole", A), ("body+tray+camera", body), ("pan+lid", body[:2]), ("pan", body[:1]), ("tray", body[3:4]), ("drawer", body[2:3]), ("legs", L)):
    lo, hi = ext(it); print(nm, "size", (hi - lo).round(1), "lo", lo.round(1), "hi", hi.round(1))
z0 = ext(A)[0][2]
fig, ax = plt.subplots(1, 3, figsize=(19, 7.2), gridspec_kw=dict(width_ratios=[1.15, 1, 1.1]))
def view(a, i, j, k, sgn, title):
    P, C, D_ = [], [], []
    for n, m, c in A:
        t = m.triangles; nn = m.face_normals[:, k] * sgn; keep = nn > 0
        base = np.array(matplotlib.colors.to_rgb(c)); P += list(t[keep][:, :, [i, j]]); D_ += list(t[keep][:, :, k].mean(1) * sgn); C += [base * (.45 + .55 * v) for v in nn[keep]]
    o = np.argsort(D_); a.add_collection(PolyCollection([P[q] for q in o], facecolors=[C[q] for q in o], edgecolors="face", linewidths=.2)); a.set_aspect("equal"); a.axis("off"); a.set_title(title, fontsize=14)
def dim(a, p, q, off, txt, vert=False):
    p, q = (np.array(p, float), np.array(q, float))
    if vert: x = off; a.plot([p[0], x], [p[1]]*2, "k", lw=.5); a.plot([q[0], x], [q[1]]*2, "k", lw=.5); a.annotate("", (x, p[1]), (x, q[1]), arrowprops=dict(arrowstyle="<->")); a.text(x - 3, (p[1]+q[1])/2, txt, rotation=90, ha="right", va="center", fontsize=12)
    else: y = off; a.plot([p[0]]*2, [p[1], y], "k", lw=.5); a.plot([q[0]]*2, [q[1], y], "k", lw=.5); a.annotate("", (p[0], y), (q[0], y), arrowprops=dict(arrowstyle="<->")); a.text((p[0]+q[0])/2, y + 3, txt, ha="center", va="bottom", fontsize=12)
lo, hi = ext(A); pl, ph = ext(body[:1]); tl, th = ext(body[3:4]); f = lambda v: f"{v:.0f} mm"
view(ax[0], 0, 1, 2, 1, "Top (front is right)")
dim(ax[0], (lo[0], lo[1]), (hi[0], lo[1]), lo[1]-28, f(hi[0]-lo[0])); dim(ax[0], (lo[0], lo[1]), (lo[0], hi[1]), lo[0]-16, f(hi[1]-lo[1]), True)
dim(ax[0], (tl[0], th[1]), (th[0], th[1]), hi[1]+10, "tray " + f(th[0]-tl[0])); ax[0].set_xlim(lo[0]-45, hi[0]+10); ax[0].set_ylim(lo[1]-35, hi[1]+30)
view(ax[1], 1, 2, 0, 1, "Front"); ax[1].set_xlim(lo[1]-45, hi[1]+10); ax[1].set_ylim(z0-35, hi[2]+35)
dim(ax[1], (lo[1], z0), (hi[1], z0), z0-20, f(hi[1]-lo[1])); dim(ax[1], (lo[1], z0), (lo[1], hi[2]), lo[1]-14, f(hi[2]-z0), True); dim(ax[1], (pl[1], hi[2]-10), (ph[1], hi[2]-10), hi[2]+10, "body " + f(ph[1]-pl[1]))
view(ax[2], 0, 2, 1, -1, "Side (front is right)"); ax[2].set_xlim(lo[0]-45, hi[0]+10); ax[2].set_ylim(z0-35, hi[2]+35)
dim(ax[2], (lo[0], z0), (hi[0], z0), z0-20, f(hi[0]-lo[0])); dim(ax[2], (pl[0], 0), (pl[0], z0), -20, f(-z0) + " clear", True)
fig.tight_layout(); fig.savefig(O / "dimensions.png", dpi=95)
