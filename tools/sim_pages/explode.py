"""The exploded view on the front page: the standing robot of site_model.py comes apart. Same light and colours as turntable.py, see-through background.
usage: explode.py OUTDIR N first-last[,step] WIDTH SPP [POSE]   (POSE: a still of site_render.py, stand-clay if left out)   -> OUTDIR/00.png (assembled) ... N-1 (apart), and labels.json: where each labelled part is in every picture (0..1)"""
import sys, pathlib, tempfile, time, json
ARGS = sys.argv[1:]
SRC = pathlib.Path.home() / "repos/nanobot/mech/print_sets/_src/hybrid_xl330"; sys.dont_write_bytecode = True; sys.path.insert(0, str(SRC)); sys.argv = sys.argv[:2]
import mitsuba as mi; mi.set_variant("scalar_rgb")
from site_render import *
OUT = pathlib.Path(ARGS[0]).resolve(); N = int(ARGS[1]); R_ = ARGS[2].split(","); A, B = map(int, R_[0].split("-")); STEP = int(R_[1]) if len(R_) > 1 else 1; W = int(ARGS[3]); SPP = int(ARGS[4])
OUT.mkdir(parents=True, exist_ok=True); X = mi.ScalarTransform4f; td = tempfile.mkdtemp(); parts = []; P = STILL[ARGS[5] if len(ARGS) > 5 else "stand-clay"][0]
# part: (x, y, z) it moves, when it starts and ends (0..1). Legs: outward mm, up mm
BODYM = {"tray": (0, 0, 172, 0, .5), "brick": (0, 0, 196, 0, .5), "lid": (0, 0, 118, .06, .56), "pi": (0, 0, 74, .14, .66), "ribbon": (0, 0, 74, .14, .66), "board": (0, 0, 34, .2, .72), "chip": (0, 0, 34, .2, .72), "conn": (0, 0, 34, .2, .72), "pan": (0, 0, -34, .2, .8),
         "drawer": (92, 0, -40, .12, .7), "cam_tool": (72, 0, 96, .1, .62), "lens": (84, 0, 96, .1, .66), "rim": (78, 0, 96, .1, .64)}
LEGM = {"hip": (34, -26, .3, .85), "horn_hip": (34, -44, .34, .9), "coxa": (52, 8, .3, .85), "knee": (52, 44, .34, .92), "horn_knee": (70, 44, .38, .95), "link": (88, 10, .32, .9), "foot": (92, -34, .36, .95), "horn_foot": (112, -34, .4, .97),
        "cshin": (134, -8, .36, .95), "shin": (128, -8, .36, .95), "cap": (134, 22, .42, 1), "micro": (112, 22, .42, 1), "shoe": (128, -36, .42, 1), "boot": (128, -34, .42, 1), "finger": (164, 2, .42, 1), "fpad": (164, -26, .46, 1)}
if P is not STILL["stand-clay"][0]: BODYM.update({"tray": (0, 0, 172, .12, .56), "brick": (0, 0, 196, .12, .56), "lid": (0, 0, 118, .18, .62)})   # the raised leg swings out of the way first
def ease(e, a, b): u = min(1, max(0, (e - a) / (b - a))); return u*u*u*(u*(6*u - 15) + 10)
REST = STILL["stand-clay"][0]["legs"][0]; UP = P["legs"][0]
def swung(e):                                              # leg 0 goes from its place in this pose to standing while the robot opens
    u = ease(e, 0, .34); return assembly(dict(P, legs=[tuple(a + (b - a)*u for a, b in zip(UP, REST))] + list(P["legs"][1:])))
leg = -1; box = {}; base = {}
for i, (k, n, m, c, M) in enumerate(swung(1)):
    if n == "hip": leg += 1
    q = world(m, M); q = trimesh.Trimesh(q.triangles.reshape(-1, 3), np.arange(len(q.faces)*3).reshape(-1, 3), process=False); f = f"{td}/{i}.ply"; q.export(f); body = n in BODYM; base[i] = np.linalg.inv(M)
    parts.append((f, lin(c[0]), n, -1 if body else leg)); box[(n, -1 if body else leg)] = q.bounds
def shift(n, l, e):
    if l < 0: x, y, z, a, b = BODYM[n]; s = ease(e, a, b); return np.array([x*s, y*s, z*s])
    o, z, a, b = LEGM[n]; s = ease(e, a, b); d = np.array([(1, 1, -1, -1)[l], (1, -1, 1, -1)[l]]) / 2**.5; return np.array([d[0]*o*s, d[1]*o*s, z*s])
def camera(e):                                             # a slow turn and a step back while it opens
    s = ease(e, 0, .72); az = np.radians(-35.5 + 21*ease(e, 0, 1)); el = np.radians(23.5 + 1*s); dist = 770 + 500*s; t = np.array([2 + 8*s, 0, 44 + 46*s]); return t + dist*np.array([np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)]), t, 33
def project(p, e):
    o, t, fov = camera(e); w = (t - o) / np.linalg.norm(t - o); r = np.cross(w, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, w); v = p - o; k = 1 / np.tan(np.radians(fov/2)); d = v @ w
    return [round(float(.5 + .5*k*(v @ r)/d), 4), round(float(.5 - .5*k*(v @ u)/d*4/3), 4)]
MARK = {"tray": ("tray", -1, (0, 0, 0)), "camera": ("cam_tool", -1, (1, 0, .8)), "pi": ("pi", -1, (0, -.3, 0)), "board": ("board", -1, (0, 0, 1)), "drawer": ("drawer", -1, (0, 0, 0)), "frame": ("pan", -1, (-1, -1, 0)), "servo": ("knee", 1, (0, 0, 0)), "claw": ("finger", 0, (0, 0, .2)), "lid": ("lid", -1, (-1, -1, 0))}
def mark(e): return {k: project(box[(n, l)].mean(0) + np.array(d)*(box[(n, l)][1] - box[(n, l)][0])/2 + shift(n, l, e), e) for k, (n, l, d) in MARK.items()}
json.dump([mark(v/(N - 1)) for v in range(N)], open(OUT / "labels.json", "w"))
for v in range(A, B + 1, STEP):
    t = time.time(); e = v/(N - 1); o, tg, fov = camera(e)
    sc = {"type": "scene", "integrator": {"type": "path", "max_depth": 6, "hide_emitters": True}, "e": {"type": "constant", "radiance": {"type": "rgb", "value": [.80, .80, .78]}},
          "k": {"type": "rectangle", "to_world": X().look_at(origin=[260, -320, 620], target=[0, 0, 0], up=[0, 0, 1]).scale(170), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.6, 4.5, 4.3]}}},
          "s": {"type": "perspective", "fov": fov, "to_world": X().look_at(origin=list(map(float, o)), target=list(map(float, tg)), up=[0, 0, 1]), "film": {"type": "hdrfilm", "width": W, "height": W*3//4, "pixel_format": "rgba"}, "sampler": {"type": "independent", "sample_count": SPP}}}
    now = swung(e)
    for i, (f, c, n, l) in enumerate(parts): sc[f"m{i}"] = {"type": "ply", "filename": f, "to_world": X().translate(list(map(float, shift(n, l, e)))) @ X(now[i][4] @ base[i]), "face_normals": True, "b": {"type": "twosided", "x": {"type": "diffuse", "reflectance": {"type": "rgb", "value": c}}}}
    a = np.array(mi.render(mi.load_dict(sc))); al = np.clip(a[..., 3:4], 0, 1); c = np.clip(a[..., :3] / np.maximum(al, 1e-4), 0, 1); c = np.where(c <= .0031308, 12.92*c, 1.055*c**(1/2.4) - .055)
    Image.fromarray((np.concatenate([c, al], 2)*255 + .5).astype("uint8"), "RGBA").save(OUT / f"{v:02d}.png"); print(v, round(time.time() - t, 1), "s", flush=True)
