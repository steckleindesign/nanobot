"""Concept pictures: Nanobot makes a single bed by hooking a cord to two loops on the duvet; a reel in its bedside dock pulls.
Cloth shapes come from cloth.py, the robot from dump_robot.py (the website's CAD-true model).
Run: python render.py <cloth.npz> <robot.pkl> <out dir> <width> <spp> [picture numbers]
"""
import sys, pickle, tempfile, pathlib, numpy as np, trimesh, mitsuba as mi
mi.set_variant("scalar_rgb")
from scipy.ndimage import zoom
from scipy.spatial import cKDTree
from PIL import Image, ImageDraw, ImageFont

BW, BL, BH, TH, NX, NY = 990.0, 1900.0, 520.0, 13.0, 48, 68
JL, JR = 7, NX - 8
C = np.load(sys.argv[1]); ROB = pickle.load(open(sys.argv[2], "rb")); OUT = pathlib.Path(sys.argv[3]); W = int(sys.argv[4]); H = int(W * 0.66); SPP = int(sys.argv[5])
E = np.array([-503.0, 530.0, BH + 16]); GUIDE = np.array([507.0, 530.0, BH + 24])
KIT = "#ff6a00"; DOCK = "#2b2f33"; CORD = 4.0      # drawn thicker than a real cord (about 2 mm) so it shows

def lin(h): return [float(int(h[i:i+2], 16) / 255) ** 2.2 for i in (1, 3, 5)]
def RZ(a): a = np.radians(a); M = np.eye(4); M[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]; return M
def T(x, y, z): M = np.eye(4); M[:3, 3] = (x, y, z); return M
def box(lo, hi): lo, hi = np.array(lo, float), np.array(hi, float); m = trimesh.creation.box(hi - lo); m.apply_translation((lo + hi) / 2); return m
def tube(pts, r):
    pts = np.asarray(pts, float); out = []
    for a, b in zip(pts[:-1], pts[1:]):
        if np.linalg.norm(b - a) > 1e-6: out.append(trimesh.creation.cylinder(r, segment=[a, b], sections=10))
    out += [trimesh.creation.icosphere(1, r).apply_translation(p) for p in pts]
    return trimesh.util.concatenate(out)
def ring(c, R, r, n=(0, 0, 1)):
    n = np.array(n, float) / np.linalg.norm(n); u = np.cross(n, (1, 0, 0) if abs(n[0]) < .9 else (0, 1, 0)); u /= np.linalg.norm(u); v = np.cross(n, u)
    a = np.linspace(0, 2 * np.pi, 25); return tube(np.array(c) + R * (np.cos(a)[:, None] * u + np.sin(a)[:, None] * v), r)
def pillow(q):
    x, y, z, rx, ry, rz, yaw = q; m = trimesh.creation.icosphere(4, 1.0); v = m.vertices
    v = np.c_[np.sign(v[:, 0]) * np.abs(v[:, 0]) ** .5, np.sign(v[:, 1]) * np.abs(v[:, 1]) ** .5, np.sign(v[:, 2]) * np.abs(v[:, 2]) ** .9]
    m = trimesh.Trimesh(v * (rx, ry, rz), m.faces, process=False); m.apply_transform(T(x, y, z) @ RZ(yaw)); return m
def duvet(P):
    Q = np.stack([zoom(P[..., k], 3, order=3) for k in range(3)], -1); ny, nx = Q.shape[:2]
    du = np.gradient(Q, axis=1); dv = np.gradient(Q, axis=0); n = np.cross(du, dv); n /= np.linalg.norm(n, axis=-1, keepdims=True) + 1e-9
    top, bot = Q + n * TH * .95, Q - n * TH * .95; idx = np.arange(ny * nx).reshape(ny, nx)
    a, b, c, d = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel()
    F = np.r_[np.c_[a, b, c], np.c_[a, c, d]]; o = ny * nx
    rim = np.r_[idx[0, :], idx[1:, -1], idx[-1, -2::-1], idx[-2:0:-1, 0]]; r2 = np.roll(rim, -1)
    FR = np.r_[np.c_[rim, r2 + o, r2], np.c_[rim, rim + o, r2 + o]]
    return trimesh.Trimesh(np.r_[top.reshape(-1, 3), bot.reshape(-1, 3)], np.r_[F, F[:, ::-1] + o, FR], process=False)
def surf(P, x, y):
    """Height of the top of whatever lies at (x, y): duvet or bare mattress."""
    F = P.reshape(-1, 3); i = cKDTree(F[:, :2]).query_ball_point([x, y], 48); z = F[i, 2].max() + TH if len(i) else 0
    return max(z, BH) if abs(x) < BW / 2 and abs(y) < BL / 2 else z
def lay(P, pts, lift=4.0):
    """A slack cord lying on the bed through the given plan points."""
    out = []
    for a, b in zip(pts[:-1], pts[1:]):
        a, b = np.array(a[:2], float), np.array(b[:2], float); n = max(2, int(np.linalg.norm(b - a) / 22))
        for f in np.linspace(0, 1, n, endpoint=False): q = a + (b - a) * f; out.append([q[0], q[1], surf(P, *q) + lift])
    out.append([pts[-1][0], pts[-1][1], surf(P, pts[-1][0], pts[-1][1]) + lift]); out = np.array(out)
    z = out[:, 2].copy()
    for k in range(len(z)): z[k] = out[max(0, k - 3):k + 4, 2].max()
    for _ in range(3): z = np.convolve(np.r_[z[0], z[0], z, z[-1], z[-1]], [.1, .2, .4, .2, .1], "valid")
    out[:, 2] = np.maximum(z, out[:, 2]); return out
def tip(pose):
    """Front-left claw tip in the robot's own coordinates."""
    V = np.vstack([v for n, v, f, c in ROB[pose] if n in ("finger", "fpad", "cshin", "cap") and v[:, 1].mean() > 0]); return V[V[:, 0].argmax()]
def robot(pose, x, y, z, yaw, lean=None):
    M = T(x, y, z) @ RZ(yaw); by = {}
    if lean is not None: M = M @ lean
    for n, v, f, c in ROB[pose]: by.setdefault(c, []).append(trimesh.Trimesh(v, f, process=False))
    out = []
    for c, ms in by.items(): m = trimesh.util.concatenate(ms); m.apply_transform(M); out.append((m, c, True))
    return out
def at_loop(P, loop, yaw, pose="reach"):
    """Robot placed so its front-left claw is at the loop, standing on whatever is under its centre."""
    t = tip(pose); c = np.array(loop[:2]) - (RZ(yaw)[:3, :3] @ t)[:2]; z = surf(P, *c)
    r = np.hypot(t[0], t[1]); a = np.clip(np.arctan2(z + t[2] - loop[2] - 14, r), -0.3, 0.3)           # lean the body so the claw comes down to the loop
    ax = np.array([-t[1], t[0], 0]) / r; lean = trimesh.transformations.rotation_matrix(a, ax)
    t2 = lean[:3, :3] @ t; c = np.array(loop[:2]) - (RZ(yaw)[:3, :3] @ t2)[:2]; z = surf(P, *c); w = (T(c[0], c[1], z) @ RZ(yaw) @ lean @ np.r_[t, 1])[:3]; print("lean", np.degrees(a).round(1), "claw to loop", np.linalg.norm(w - loop).round())
    return robot(pose, c[0], c[1], z, yaw, lean), c, w

def static():
    it = [(box((-BW/2 - 15, -BL/2 - 15, 90), (BW/2 + 15, BL/2 + 15, 275)), "#8d8377", True), (box((-BW/2, -BL/2, 275), (BW/2, BL/2, BH)), "#f3f1ea", True),
          (box((-BW/2 - 45, BL/2, 0), (BW/2 + 45, BL/2 + 55, 1020)), "#b79572", True)]
    for sx in (-1, 1):
        for sy in (-1, 1): it.append((box((sx * (BW/2 - 60) - 25, sy * (BL/2 - 60) - 25, 0), (sx * (BW/2 - 60) + 25, sy * (BL/2 - 60) + 25, 90)), "#5c5248", True))
    # dock: a shelf at mattress height on the -x side, with the cord reel in a housing at its head end
    it += [(box((-765, 225, BH - 14), (-503, 562, BH)), DOCK, True), (box((-765, 500, BH), (-503, 562, BH + 64)), DOCK, True), (box((-520, 225, 280), (-503, 562, BH - 14)), DOCK, True),
           (box((-760, 380, 0), (-742, 398, BH - 14)), DOCK, True), (ring(E + (4, 0, 0), 9, 2.6, (1, 0, 0)), KIT, False)]
    # guide on the far side: a post clamped to the bed with an open hook the cord lies in
    it += [(box((495, 520, 300), (512, 540, BH + 6)), DOCK, True), (tube([(505, 530, BH + 6), tuple(GUIDE)], 3.2), KIT, False), (ring(GUIDE + (0, 0, 9), 9, 2.6, (0, 1, 0)), KIT, False)]
    return it
def loops(P): return [(ring(P[NY - 1, j] + (0, 16, 2), 17, 3.4, (0.15, 0.2, 1)), KIT, False) for j in (JL, JR)]
def hook(p): return [(ring(np.array(p) + (0, 0, 2), 11, 2.8, (0.3, 0, 1)), "#ffd000", False)]

def cam_basis(org, tgt):
    f = np.array(tgt, float) - org; f /= np.linalg.norm(f); l = np.cross((0, 0, 1), f); l /= np.linalg.norm(l); u = np.cross(f, l); return f, l, u
def project(p, org, tgt, fov):
    f, l, u = cam_basis(np.array(org, float), tgt); d = np.array(p, float) - org; z = d @ f; k = (W / 2) / np.tan(np.radians(fov) / 2)
    return W / 2 - (d @ l) / z * k, H / 2 - (d @ u) / z * k

def shot(name, items, org, tgt, fov, labels, caption):
    td = tempfile.mkdtemp(); X = mi.ScalarTransform4f()
    sc = {"type": "scene", "integrator": {"type": "path", "max_depth": 5}, "e": {"type": "constant", "radiance": {"type": "rgb", "value": [.62, .62, .60]}},
          "k": {"type": "rectangle", "to_world": X.look_at(origin=[-1800, -2600, 4200], target=[0, 0, 400], up=[0, 0, 1]).scale(1300), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [7.2, 7.0, 6.6]}}},
          "f": {"type": "rectangle", "to_world": X.scale(9000), "b": {"type": "diffuse", "reflectance": {"type": "rgb", "value": lin("#cdbfa6")}}},
          "w": {"type": "rectangle", "to_world": X.translate([0, BL/2 + 56, 0]).rotate([1, 0, 0], 90).scale(9000), "b": {"type": "diffuse", "reflectance": {"type": "rgb", "value": lin("#e9e6df")}}},
          "s": {"type": "perspective", "fov": fov, "to_world": X.look_at(origin=list(map(float, org)), target=list(map(float, tgt)), up=[0, 0, 1]), "film": {"type": "hdrfilm", "width": W, "height": H}, "sampler": {"type": "independent", "sample_count": SPP}}}
    for i, (m, c, flat) in enumerate(items):
        f = f"{td}/{i}.ply"; q = trimesh.Trimesh(m.vertices, m.faces, process=False)
        if flat: q = trimesh.Trimesh(q.triangles.reshape(-1, 3), np.arange(len(q.faces) * 3).reshape(-1, 3), process=False)
        else: q.vertex_normals
        q.export(f, vertex_normal=not flat)
        sc[f"m{i}"] = {"type": "ply", "filename": f, "face_normals": bool(flat), "b": {"type": "twosided", "x": {"type": "diffuse", "reflectance": {"type": "rgb", "value": lin(c)}}}}
    png = f"{td}/o.png"; mi.util.write_bitmap(png, mi.render(mi.load_dict(sc)), write_async=False); im = Image.open(png).convert("RGB")
    d = ImageDraw.Draw(im); s = W / 1200
    try: fn = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", int(19 * s)); fb = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", int(24 * s))
    except OSError: fn = fb = ImageFont.load_default()
    for text, p, off in labels:
        x, y = project(p, org, tgt, fov); tx, ty = x + off[0] * s, y + off[1] * s; pad = 5 * s; bb = d.textbbox((tx, ty), text, font=fn)
        tx += max(0, 10 * s - bb[0]) - max(0, bb[2] - (W - 10 * s)); ty += max(0, 10 * s - bb[1]) - max(0, bb[3] - (H - 10 * s)); bb = d.textbbox((tx, ty), text, font=fn)
        ax = bb[0] - pad if bb[0] > x else bb[2] + pad if bb[2] < x else (bb[0] + bb[2]) / 2; ay = (bb[1] + bb[3]) / 2 if ax != (bb[0] + bb[2]) / 2 else (bb[3] + pad if bb[3] < y else bb[1] - pad); d.line([(x, y), (ax, ay)], fill="#101010", width=max(1, int(2 * s))); d.ellipse([x - 4 * s, y - 4 * s, x + 4 * s, y + 4 * s], fill="#101010")
        d.rectangle([bb[0] - pad, bb[1] - pad, bb[2] + pad, bb[3] + pad], fill="#ffffff", outline="#101010"); d.text((tx, ty), text, fill="#101010", font=fn)
    bar = Image.new("RGB", (W, int(58 * s)), "#14201c"); ImageDraw.Draw(bar).text((18 * s, 15 * s), caption, fill="#eef5f2", font=fb)
    o = Image.new("RGB", (W, H + bar.height)); o.paste(im, (0, 0)); o.paste(bar, (0, H)); o.save(OUT / name); print(name, flush=True)

PM, PD = C["pillows_messy"], C["pillows_made"]
def scene(P, pillows): return static() + [(duvet(P), "#7c97a6", False)] + loops(P) + [(pillow(q), "#fbfaf5", False) for q in pillows]
OVER = ((-2350, -2750, 2150), (-40, -60, 430), 30)
DOCKED = lambda: robot("stand", -636, 372, BH, 0)
jobs = [int(a) for a in sys.argv[6:]] or [1, 2, 3, 4, 5, 6]

if 1 in jobs:
    P = C["messy"]; L, R_ = P[NY - 1, JL], P[NY - 1, JR]
    shot("1_messy_bed.png", scene(P, PM) + DOCKED() + hook(E + (22, -6, 0)), *OVER,
         [("Bedside dock, with the cord reel", (-640, 530, BH + 64), (-40, -210)), ("Loop on the duvet's top edge", L, (-330, 40)), ("Second loop", R_, (60, -150)),
          ("Guide hook on the far side", GUIDE, (60, -110)), ("Nanobot", (-636, 372, BH + 60), (-150, 250))],
         "1. The bed is unmade. Nanobot waits on its dock, level with the mattress.")
if 2 in jobs:
    P = C["messy"]; L = P[NY - 1, JL]; rb, c, w = at_loop(P, L + (0, 16, 0), 205)
    cord = lay(P, [E, (-440, 470), (-425, -80), (-400, -420), (c[0] + 30, c[1] + 110), (L[0] + 60, L[1] + 70)]); cord = np.vstack([E, cord[1:], L + (0, 16, 6)])
    shot("2_hook_first_loop.png", scene(P, PM) + rb + [(tube(cord, CORD), KIT, False)] + hook(L + (0, 16, 5)) + [(tube([w, L + (0, 16, 5)], 3.0), "#ffd000", False)], L + (-560, -880, 560), L + (160, 190, 10), 34,
         [("Cord from the dock", cord[len(cord) // 2], (60, -130)), ("Loop sewn to the duvet", L + (0, 16, 4), (-300, 70)), ("Hook on a short stiff stem", (w + L) / 2, (90, 110))],
         "2. It carries the hook down the bed and clips it to the first loop.")
if 3 in jobs:
    P = C["pull1_mid"]; L = P[NY - 1, JL]
    shot("3_reel_pulls.png", scene(P, PM) + robot("stand", 150, 330, BH, 215) + [(tube([E, L + (0, 16, 6)], CORD), KIT, False)] + hook(L + (0, 16, 5)), *OVER,
         [("The reel in the dock pulls the cord", (E + L) / 2, (-200, 230)), ("Nanobot stands clear", (150, 330, BH + 70), (70, -150))],
         "3. The dock reels the cord in. The corner slides up to the pillows.")
if 4 in jobs:
    P = C["pull1"]; R_ = P[NY - 1, JR]; rb, c, w = at_loop(P, R_ + (0, 16, 0), -65)
    a = lay(P, [E, (-380, 528), (380, 528), GUIDE]); b = lay(P, [GUIDE, (478, 380), (R_[0] + 95, R_[1] + 150), (R_[0] + 30, R_[1] + 60)]); cord = np.vstack([E, a[1:-1], GUIDE + (0, 0, 9), b[1:], R_ + (0, 16, 6)])
    shot("4_second_loop.png", scene(P, PM) + rb + [(tube(cord, CORD), KIT, False)] + hook(R_ + (0, 16, 5)) + [(tube([w, R_ + (0, 16, 5)], 3.0), "#ffd000", False)], (1900, -1250, 1750), (120, 330, 500), 30,
         [("Cord runs across and round the guide hook", GUIDE + (0, 0, 9), (60, -120)), ("First corner is in place", P[NY - 1, JL], (-120, -170)), ("Hooking the second loop", R_ + (0, 16, 4), (80, 60))],
         "4. It walks the hook across, round the guide, and clips the second loop.")
if 5 in jobs:
    P = C["pull2"]; z = surf(P, 285, 455)
    shot("5_pillows.png", scene(P, PM) + robot("stand", 285, 455, z, 88) + hook(E + (22, -6, 0)), (1500, -1150, 1420), (120, 520, 520), 32,
         [("Both corners pulled up to the pillow line", P[NY - 2, 12], (-200, 150)), ("Nudging the pillows square", (285, 560, BH + 90), (80, -170))],
         "5. After the second pull it pushes the pillows square against the headboard.")
if 6 in jobs:
    P = C["done"]
    shot("6_made_bed.png", scene(P, PD) + DOCKED() + hook(E + (22, -6, 0)), *OVER, [("Cord fully wound in, nothing left on the bed", (-560, 531, BH + 64), (-60, -210))],
         "6. Bed made. Nanobot is back on its dock.")
