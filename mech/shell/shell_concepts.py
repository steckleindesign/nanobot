"""Body shell for the rev E robot: LOOK CONCEPTS ONLY, not for printing.
Four shapes for one thin cover that drops over rev E, the sensor deck, the Pi and the camera bracket (rev B),
with two eye holes for the AI Camera and the MLX90640. Each shape is sized by a fit check against the nominal
board stack (rev E 100 x 60, deck 22 mm above it, Pi on its 11 mm socket, camera boards on the rev B bracket),
so the proportions in the pictures are the real ones. NOT in the model: lidar, battery, scoop, cables.
Legs are schematic (20 / 40 / 40 mm links, spread stance).
Run: uv run --with mitsuba --with numpy --with pillow python shell_concepts.py [spp] [name ...]
  -> shell_<name>_34.png, shell_<name>_front.png, shell_<name>_top.png, shell_concepts.png (sheet)
Axes: x = forward (0 = board front edge), y = left (0 = centre line), z = up (0 = floor)."""
import sys, os, math
import numpy as np
import mitsuba as mi
mi.set_variant("llvm_ad_rgb" if os.environ.get("MI_LLVM") else "scalar_rgb")
from PIL import Image, ImageDraw, ImageFont

OUT = os.path.dirname(os.path.abspath(__file__))
TMP = os.environ.get("SHELL_TMP", "/tmp")
ZB = 54.0                      # rev E top face above the floor at the walking stance (schematic)
RIM = -3.0                     # shell's bottom edge, relative to the rev E top face
WALL, GAP = 1.0, 1.5           # printed wall, air gap to the parts
EYE_Y, EYE_Z = 14.5, 41.5      # camera centres: either side of the centre line, above the rev E top face
HIPS = [(-4.0, 26.0), (-4.0, -26.0), (-96.0, 26.0), (-96.0, -26.0)]

def srgb(h):                   # "#rrggbb" -> linear rgb
    c = np.array([int(h[i:i + 2], 16) / 255.0 for i in (1, 3, 5)])
    return [float(v) for v in np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)]

CHARCOAL, BLACK = "#2b2d31", "#0b0b0d"

# What must fit inside: boxes (x0, x1, half-width y, z0, z1), z relative to the rev E top face
def contents(back_top, cams_on_shell):
    c = [(-100, 0, 30.0, -1.6, 0.0),             # rev E
         (-100, 0, 32.5, 22.0, 23.6),            # deck (65 mm wide at the Pi tabs)
         (-100, -50, 30.0, 23.6, back_top),      # parts and jumpers on the back half of the deck
         (-47, -13, 32.5, 23.6, 39.0)]           # Pi on its socket
    if cams_on_shell:                            # camera boards screwed to bosses inside the shell's face
        c.append((3, 12, 30.0, 15.0, 39.5))
    else:                                        # the two camera boards on the rev B bracket's tilted plate
        c.append((3, 13, 27.5, 28.5, 53.5))
    return c

class Shell:
    """Superellipse plan (exponent n, blunt front / rounder back allowed) shrinking with height along a
    superellipse profile (exponent p); the back can be lower than the front (taper)."""
    def __init__(s, name, b, H, p, n_f, n_b, xc=-46.0, taper=0.0, back_top=36.0, eye=None):
        s.name, s.b, s.H, s.p, s.n_f, s.n_b, s.xc, s.taper = name, b, H, p, n_f, n_b, xc, taper
        s.eye_y, s.eye_z = eye or (EYE_Y, EYE_Z)
        pts = []
        for x0, x1, hy, z0, z1 in contents(back_top, eye is not None):
            for x in np.linspace(x0, x1, 9):
                for y in (-hy, 0.0, hy):
                    pts.append((x, y, z1))
        s.a_f = s.solve([q for q in pts if q[0] > xc], True)
        s.a_b = s.solve([q for q in pts if q[0] <= xc], False)

    def g(s, x):                                   # height factor: 1 at the front, 1 - taper at the back
        u = np.clip((-15.0 - x) / 105.0, 0.0, 1.0)
        return 1.0 - s.taper * (3 * u * u - 2 * u * u * u)

    def fits(s, q, a, front):
        x, y, z = q
        t = max((z + GAP + WALL - RIM) / (s.H * s.g(x)), 0.0)
        if t >= 1.0:
            return False
        sc = (1.0 - t ** s.p) ** (1.0 / s.p)
        A, B, n = a * sc - WALL - GAP, s.b * sc - WALL - GAP, (s.n_f if front else s.n_b)
        return A > 0 and B > 0 and (abs(x - s.xc) / A) ** n + (abs(y) / B) ** n <= 1.0

    def solve(s, pts, front):
        for a in np.arange(40.0, 120.0, 0.5):
            if all(s.fits(q, a, front) for q in pts):
                return float(a)
        raise SystemExit(f"{s.name}: contents do not fit ({'front' if front else 'back'}); raise b or H")

    def mesh(s, nth=1600, nt=520):
        psi = np.linspace(-math.pi, math.pi, 60001)
        c, sn = np.cos(psi), np.sin(psi)
        n = np.where(c > 0, s.n_f, s.n_b)
        a = np.where(c > 0, s.a_f, s.a_b)
        r = ((np.abs(c) / a) ** n + (np.abs(sn) / s.b) ** n) ** (-1.0 / n)
        px, py = r * c, r * sn
        arc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(px), np.diff(py)))])
        u = np.linspace(0, arc[-1], nth, endpoint=False)
        cx, cy = np.interp(u, arc, px), np.interp(u, arc, py)
        phi = np.linspace(0, math.pi / 2, nt // 2)
        t = np.unique(np.concatenate([np.sin(phi) ** (2 / s.p), np.linspace(0, 0.97, nt // 2)]))
        t[-1] = 1.0
        sc = (1.0 - t ** s.p) ** (1.0 / s.p)
        X = s.xc + np.outer(sc, cx)
        Y = np.outer(sc, cy)
        Z = ZB + RIM + np.outer(t, np.ones(nth)) * s.H * s.g(X)
        V = np.stack([X, Y, Z], -1).reshape(-1, 3)
        i = np.arange(len(t) - 1)[:, None] * nth
        j = np.arange(nth)[None, :]
        j1 = (j + 1) % nth
        F = np.concatenate([np.stack([i + j, i + j1, i + nth + j1], -1).reshape(-1, 3),
                            np.stack([i + j, i + nth + j1, i + nth + j], -1).reshape(-1, 3)])
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        N = np.zeros_like(V)
        for k in range(3):
            np.add.at(N, F[:, k], fn)
        N[-nth:] = (0, 0, 1)
        N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
        s.area_cm2 = float(np.linalg.norm(fn, axis=1).sum() / 2 / 100)
        s.rim = np.stack([s.xc + cx, cy], -1)
        return V, N, F

    def surface(s, y, zrel):                       # front surface point and outward normal at (y, height)
        x = s.xc + s.a_f
        for _ in range(60):                        # fixed point: height factor depends on x
            t = (zrel - RIM) / (s.H * s.g(x))
            sc = (1.0 - t ** s.p) ** (1.0 / s.p)
            x = s.xc + s.a_f * sc * (1.0 - (abs(y) / (s.b * sc)) ** s.n_f) ** (1.0 / s.n_f)
        return np.array([x, y, ZB + zrel])

    def top(s, x, y):                              # height of the outer surface above the floor at (x, y)
        front = x > s.xc
        a, n = (s.a_f, s.n_f) if front else (s.a_b, s.n_b)
        sc = min(((abs(x - s.xc) / a) ** n + (abs(y) / s.b) ** n) ** (1.0 / n), 1.0)
        return ZB + RIM + (1.0 - sc ** s.p) ** (1.0 / s.p) * s.H * s.g(x)

    def normal(s, y, zrel, e=0.4):
        p0 = s.surface(y, zrel)
        du = s.surface(y + e, zrel) - s.surface(y - e, zrel)
        dv = s.surface(y, zrel + e) - s.surface(y, zrel - e)
        nrm = np.cross(du, dv)
        return p0, nrm / np.linalg.norm(nrm)

def write_ply(path, V, N, F):
    used = np.unique(F)
    remap = -np.ones(len(V), dtype=np.int64)
    remap[used] = np.arange(len(used))
    F = remap[F]
    with open(path, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(used)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 "property float nx\nproperty float ny\nproperty float nz\n"
                 f"element face {len(F)}\nproperty list uchar int vertex_indices\nend_header\n").encode())
        f.write(np.hstack([V[used], N[used]]).astype("<f4").tobytes())
        rec = np.zeros(len(F), dtype=[("n", "u1"), ("v", "<i4", 3)])
        rec["n"], rec["v"] = 3, F
        f.write(rec.tobytes())

T = mi.ScalarTransform4f

def plastic(hexcol, alpha=0.22, gloss=False):
    if gloss:
        return {"type": "twosided", "bsdf": {"type": "plastic", "diffuse_reflectance": {"type": "rgb", "value": srgb(hexcol)}}}
    return {"type": "twosided", "bsdf": {"type": "roughplastic", "alpha": alpha,
                                         "diffuse_reflectance": {"type": "rgb", "value": srgb(hexcol)}}}

def frame(axis):                                   # rotation taking local +z to `axis`
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    up = [0, 0, 1] if abs(axis[2]) < 0.9 else [1, 0, 0]
    return T().look_at(origin=[0, 0, 0], target=[float(v) for v in axis], up=up)

def disk(c, axis, r, bsdf):
    return {"type": "disk", "to_world": T().translate([float(v) for v in c]) @ frame(axis) @ T().scale([r, r, 1]), "bsdf": bsdf}

def tube(p0, p1, r, bsdf):
    return {"type": "cylinder", "p0": [float(v) for v in p0], "p1": [float(v) for v in p1], "radius": float(r), "bsdf": bsdf}

def ball(c, r, bsdf, scale=None, rot=None):
    tr = T().translate([float(v) for v in c])
    if rot:
        tr = tr @ T().rotate(rot[0], rot[1])
    tr = tr @ T().scale([r, r, r] if scale is None else scale)
    return {"type": "sphere", "to_world": tr, "bsdf": bsdf}

def block(c, half, yaw, bsdf):
    return {"type": "cube", "to_world": T().translate([float(v) for v in c]) @ T().rotate([0, 0, 1], yaw) @ T().scale(half), "bsdf": bsdf}

def legs(scene):
    dark, mid = plastic("#26282c", 0.3), plastic("#3a3d42", 0.3)
    k = 0
    for hx, hy in HIPS:
        d = np.array([1.0 if hx > -50 else -1.0, 1.0 if hy > 0 else -1.0, 0.0]) / math.sqrt(2)
        yaw = math.degrees(math.atan2(d[1], d[0]))
        zk = ZB - 1.6 - 14.0
        hip = np.array([hx, hy, zk])
        knee = hip + 20 * d
        ankle = hip + 57 * d + np.array([0, 0, 9.0])
        foot = hip + 60 * d
        foot[2] = 5.0
        scene[f"hip{k}"] = block(hip - 4 * d, [11.5, 6.3, 13.5], yaw, dark)
        scene[f"knee{k}"] = block(knee + 4 * d, [11.5, 6.3, 6.3], yaw, dark)
        scene[f"fem{k}"] = tube(knee, ankle, 4.0, mid)
        scene[f"ank{k}"] = block(ankle, [6.3, 6.3, 11.5], yaw, dark)
        scene[f"tib{k}"] = tube(ankle, foot, 3.6, mid)
        scene[f"foot{k}"] = ball(foot, 5.0, dark)
        k += 1
    scene["board"] = block([-50, 0, ZB - 0.8], [50, 30, 0.8], 0, plastic("#1d3a2a", 0.3))

def eye(scene, sh, side, r_hole, liner, tag, lens_r=4.6, ring=None):
    """A real hole (the mesh is cut by the caller) with a liner tube, a dark well and a glossy lens."""
    p0, nrm = sh.normal(side * sh.eye_y, sh.eye_z)
    lin = plastic(liner, 0.25)
    scene[f"liner{tag}"] = tube(p0 + 0.7 * nrm, p0 - 7.0 * nrm, r_hole + 0.45, lin)
    scene[f"well{tag}"] = disk(p0 - 4.0 * nrm, nrm, r_hole + 0.3, plastic(BLACK, 0.4))
    scene[f"lens{tag}"] = ball(p0 - 5.2 * nrm, lens_r, plastic(BLACK, gloss=True))
    if ring:                                       # a raised coloured ring round the hole
        rr, col = ring
        scene[f"ringw{tag}"] = tube(p0 + 1.2 * nrm, p0 - 3.0 * nrm, rr, plastic(col, 0.25))
        scene[f"ringc{tag}"] = {"type": "disk", "to_world": T().translate([float(v) for v in p0 + 1.2 * nrm]) @ frame(nrm) @ T().scale([rr, rr, 1]),
                                "bsdf": plastic(col, 0.25)}
        scene[f"liner{tag}"] = tube(p0 + 1.25 * nrm, p0 - 7.0 * nrm, r_hole + 0.25, plastic(BLACK, 0.4))
        scene[f"well{tag}"] = disk(p0 + 1.22 * nrm, nrm, r_hole + 0.25, plastic(BLACK, 0.4))
        scene[f"lens{tag}"] = ball(p0 - 2.6 * nrm, lens_r, plastic(BLACK, gloss=True))
    return p0, nrm

SAGE = "#b9c9a8"
# name: (title, note, back colour, head colour, eye-ring colour, cameras on the shell)
BEETLES = {"beetle": ("Beetle", "dark head, coloured back that slopes down, centre seam", "#e2573d", CHARCOAL, "#e2573d", False),
           "beetle_sage": ("Beetle, sage + charcoal", "sage back and eye rings, charcoal head", SAGE, CHARCOAL, SAGE, False),
           "beetle_forest": ("Beetle, sage + forest", "deep green head: softer than charcoal", SAGE, "#3d5744", SAGE, False),
           "beetle_cream": ("Beetle, sage + cream", "light head, dark eye rings: the friendliest face", SAGE, "#f1ede4", CHARCOAL, False),
           "beetle_tan1": ("Sand + espresso", "light sand back, dark brown head", "#dcc8a6", "#3e2f24", "#dcc8a6", False),
           "beetle_tan2": ("Oat + caramel", "pale oat back, caramel head", "#e8dcc6", "#b58450", "#e8dcc6", False),
           "beetle_tan3": ("Camel + cream", "camel back, cream head, brown eye rings", "#c49b68", "#f2eadb", "#5a4332", False),
           "beetle_tan4": ("Tone on tone", "sand back, one shade darker head, cream eye rings", "#d9c4a0", "#bd9f72", "#f2eadb", False),
           "beetle_low": ("Beetle, low eyes", "cameras fixed to the shell: eyes lower and wider, roof 9 mm lower", SAGE, CHARCOAL, SAGE, True)}

def build(name):
    """-> (scene dict additions, Shell, text)"""
    sc = {}
    if name == "pebble":
        sh = Shell(name, b=41.0, H=66.0, p=6.0, n_f=5.0, n_b=4.5)
        body, r_hole = "#b9c9a8", 8.0
        title, sub = "Pebble", "one soft colour, two round eye holes"
    elif name == "visor":
        sh = Shell(name, b=40.0, H=63.0, p=8.0, n_f=6.0, n_b=5.0)
        body, r_hole = "#f2efe8", 6.2
        title, sub = "Visor", "white body, one dark band holds both eyes"
    elif name in BEETLES:
        title, sub, body, head_col, ring_col, low = BEETLES[name]
        if low:                                    # cameras on the shell: eyes lower and wider, lower roof
            sh = Shell(name, b=42.0, H=58.0, p=5.5, n_f=5.0, n_b=3.4, taper=0.20, back_top=33.0, eye=(17.5, 27.0))
        else:
            sh = Shell(name, b=42.0, H=67.0, p=5.5, n_f=5.0, n_b=3.4, taper=0.28, back_top=33.0)
        r_hole = 6.4
    elif name == "cub":
        sh = Shell(name, b=41.0, H=57.0, p=5.5, n_f=5.0, n_b=4.5, eye=(17.5, 27.0))
        body, r_hole = "#f0b84a", 7.2
        title, sub = "Cub", "two small ears; the one that reads as a pet"
    else:
        raise SystemExit("unknown concept " + name)
    V, N, F = sh.mesh()
    C = V[F].mean(axis=1)                          # face centres
    eyes = [sh.normal(sd * sh.eye_y, sh.eye_z) for sd in (1, -1)]
    cut_r = r_hole if name not in BEETLES else 9.6
    keep = np.ones(len(F), bool)
    for p0, nrm in eyes:                           # cut the eye holes
        d = C - p0
        perp = d - np.outer(d @ nrm, nrm)
        keep &= ~((np.linalg.norm(perp, axis=1) < cut_r) & (np.abs(d @ nrm) < 12))
    zrel = C[:, 2] - ZB
    dark = np.zeros(len(F), bool)
    if name == "visor":                            # band at eye height round the front, round ends on the sides
        zc, hb, x_end = EYE_Z, 11.0, -22.0
        dark = (np.abs(zrel - zc) < hb) & (C[:, 0] > x_end)
        dark |= ((C[:, 0] - x_end) ** 2 + (zrel - zc) ** 2 < hb * hb) & (np.abs(C[:, 1]) > 20)
    if name in BEETLES:
        head = C[:, 0] > (-12.0 + 0.30 * (zrel - 30.0))
        dark = head
        xs = sh.xc - sh.a_b + (sh.a_b + sh.xc * 0 - 6.0 - sh.xc) * 0 + (-(sh.xc - sh.a_b) - 6.0) * (1 - np.cos(np.linspace(0, math.pi / 2, 140)))
        seam_col = head_col if head_col not in ("#f1ede4", "#f2eadb") else ("#7f8f72" if body == SAGE else "#8a6a45")
        seam = np.array([[x, 0.0, sh.top(x, 0.0) - 0.25] for x in xs if x < -12.0 + 0.30 * (sh.top(x, 0.0) - ZB - 30.0) + 1.0])
        for i in range(len(seam) - 1):
            sc[f"seam{i}"] = tube(seam[i], seam[i + 1], 0.75, plastic(seam_col, 0.3))
            sc[f"seamj{i}"] = ball(seam[i], 0.75, plastic(seam_col, 0.3))
    for tag, sel, col in (("body", keep & ~dark, body), ("dark", keep & dark, head_col if name in BEETLES else "#17181b")):
        if sel.any():
            path = os.path.join(TMP, f"shell_{name}_{tag}.ply")
            write_ply(path, V, N, F[sel])
            sc[f"shell_{tag}"] = {"type": "ply", "filename": path,
                                  "bsdf": plastic(col, 0.18 if (tag == "dark" and name == "visor") else 0.24)}
    for i, sd in enumerate((1, -1)):
        if name == "visor":
            eye(sc, sh, sd, r_hole, "#17181b", i, lens_r=5.0)
        elif name in BEETLES:
            eye(sc, sh, sd, r_hole, CHARCOAL, i, ring=(9.4, ring_col))
        else:
            eye(sc, sh, sd, r_hole, body, i)
    if name == "cub":
        for i, sd in enumerate((1, -1)):
            xe, ye = sh.xc + sh.a_f - 36.0, sd * 23.0
            uu, vv = np.meshgrid(np.linspace(0, 2 * math.pi, 64, endpoint=False), np.linspace(0, math.pi, 33))
            P = np.stack([np.sin(vv) * np.cos(uu), np.sin(vv) * np.sin(uu), np.cos(vv)], -1).reshape(-1, 3)
            ax = np.array([4.5, 9.0, 12.0])
            ang = math.radians(-sd * 18.0)
            R = np.array([[1, 0, 0], [0, math.cos(ang), -math.sin(ang)], [0, math.sin(ang), math.cos(ang)]])
            Ve = (P * ax) @ R.T + np.array([xe, ye, sh.top(xe, ye) + 0.5])
            Ne = (P / ax) @ R.T
            Ne /= np.linalg.norm(Ne, axis=1, keepdims=True)
            ii = np.arange(32)[:, None] * 64
            jj = np.arange(64)[None, :]
            j2 = (jj + 1) % 64
            Fe = np.concatenate([np.stack([ii + jj, ii + j2, ii + 64 + j2], -1).reshape(-1, 3),
                                 np.stack([ii + jj, ii + 64 + j2, ii + 64 + jj], -1).reshape(-1, 3)])
            path = os.path.join(TMP, f"shell_ear{i}.ply")
            write_ply(path, Ve, Ne, Fe)
            sc[f"ear{i}"] = {"type": "ply", "filename": path, "bsdf": plastic(body, 0.24)}
    # dark plate closing the underside so the inside never shows
    rim = np.concatenate([[[sh.xc, 0.0]], sh.rim * 0.985 + np.array([sh.xc * 0.015, 0])])
    Vr = np.column_stack([rim, np.full(len(rim), ZB + RIM + 0.6)])
    k = np.arange(1, len(rim))
    Fr = np.stack([np.zeros_like(k), k, np.roll(k, -1)], -1)
    path = os.path.join(TMP, f"shell_{name}_floor.ply")
    write_ply(path, Vr, np.tile([0, 0, -1.0], (len(Vr), 1)), Fr)
    sc["under"] = {"type": "ply", "filename": path, "bsdf": plastic("#1b1c1f", 0.4)}
    L, W = sh.a_f + sh.a_b, 2 * sh.b
    grams = sh.area_cm2 * WALL / 10 * 1.24
    info = dict(title=title, sub=sub, L=L, W=W, H=sh.H, area=sh.area_cm2, g_pla=grams, g_nylon=grams / 1.24 * 1.01,
                front=sh.xc + sh.a_f, back=sh.xc - sh.a_b)
    return sc, sh, info

VIEWS = {"34": dict(origin=[400, -330, 250], target=[-38, 0, 52], fov=27),
         "front": dict(origin=[520, 0, 165], target=[-40, 0, 56], fov=21),
         "top": dict(origin=[-10, -170, 600], target=[-46, 0, 50], fov=27)}

def render(name, spp, views):
    parts, sh, info = build(name)
    return render_parts(name, parts, spp, views), info

def render_parts(name, parts, spp, views):
    out = {}
    for view in views:
        v = VIEWS[view]
        scene = {"type": "scene", "integrator": {"type": "path", "max_depth": 6},
                 "sensor": {"type": "perspective", "fov": v["fov"],
                            "to_world": T().look_at(origin=v["origin"], target=v["target"], up=[0, 0, 1]),
                            "film": {"type": "hdrfilm", "width": 960, "height": 720, "rfilter": {"type": "gaussian"}},
                            "sampler": {"type": "independent", "sample_count": spp}},
                 "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.62, 0.63, 0.66]}},
                 "key": {"type": "rectangle", "to_world": T().look_at(origin=[260, -420, 620], target=[-40, 0, 40], up=[0, 0, 1]) @ T().scale([260, 260, 1]),
                         "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [5.2, 5.0, 4.7]}}},
                 "floor": {"type": "rectangle", "to_world": T().scale([6000, 6000, 1]),
                           "bsdf": {"type": "diffuse", "reflectance": {"type": "rgb", "value": srgb("#d9d4cc")}}}}
        legs(scene)
        scene.update(parts)
        img = mi.render(mi.load_dict(scene))
        path = os.path.join(OUT, f"shell_{name}_{view}.png")
        mi.util.write_bitmap(path, img)
        out[view] = path
    return out

def sheet(results, fname="shell_concepts.png", cw=640, ch=480):
    def font(size, bold=False):
        for f in (("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"),):
            try:
                return ImageFont.truetype(f, size)
            except OSError:
                return ImageFont.load_default()
    pad, head = 18, 74
    names = list(results)
    label0 = "C" if all(n.startswith("beetle_") for n in names) else ""
    W = pad + len(names) * (cw + pad)
    Himg = pad + head + 3 * (ch + pad)
    im = Image.new("RGB", (W, Himg), "#f6f4f0")
    dr = ImageDraw.Draw(im)
    for i, n in enumerate(names):
        paths, info = results[n]
        x = pad + i * (cw + pad)
        dr.text((x + 4, pad), f"{label0 + str(i + 1) if label0 else chr(65 + i)}  {info['title']}", fill="#1c1c1c", font=font(26, True))
        dr.text((x + 4, pad + 40), f"{info['sub']}", fill="#555", font=font(15))
        dr.text((x + 4, pad + 58), f"{info['L']:.0f} x {info['W']:.0f} x {info['H']:.0f} mm, about {info['g_pla']:.0f} g in PLA at 1 mm wall",
                fill="#555", font=font(13))
        for r, view in enumerate(("34", "front", "top")):
            if view in paths:
                im.paste(Image.open(paths[view]).convert("RGB").resize((cw, ch), Image.LANCZOS), (x, pad + head + r * (ch + pad)))
    im.save(os.path.join(OUT, fname))

if __name__ == "__main__":
    args = sys.argv[1:]
    spp = int(args.pop(0)) if args and args[0].isdigit() else 96
    views = [a[2:] for a in args if a.startswith("v=")] or ["34", "front", "top"]
    names = [a for a in args if not a.startswith("v=") and a != "dims"] or ["pebble", "visor", "beetle", "cub"]
    results = {}
    if "dims" in args:
        for n in names:
            _, sh, i = build(n)
            print(f"{n}: {i['L']:.0f} x {i['W']:.0f} x {i['H']:.0f} mm, front {i['front']:.0f}, back {i['back']:.0f}, {i['g_pla']:.0f} g PLA")
        raise SystemExit
    for n in names:
        results[n] = render(n, spp, views)
        i = results[n][1]
        print(f"{n}: {i['L']:.0f} x {i['W']:.0f} x {i['H']:.0f} mm, front {i['front']:.0f}, back {i['back']:.0f}, "
              f"area {i['area']:.0f} cm2, {i['g_pla']:.0f} g PLA / {i['g_nylon']:.0f} g nylon at {WALL} mm", flush=True)
    if len(names) > 1:
        sheet(results, "shell_beetle_tan.png" if all(n.startswith("beetle_tan") for n in names) else
              "shell_beetle_variants.png" if all(n.startswith("beetle_") for n in names) else "shell_concepts.png")
