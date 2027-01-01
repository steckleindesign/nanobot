"""The turning robot on the front page: N views in the studio look of site_render.py (same light, camera and floor; the robot turns).
usage: turntable.py OUTDIR N first-last WIDTH SPP [POSE [clear]]   (POSE: a still of site_render.py, clear: no floor, see-through background, always the stand-clay camera)   -> OUTDIR/00.webp ... ; view 0 is the same view as stand-clay.webp"""
import sys, pathlib, tempfile, time
ARGS = sys.argv[1:]
SRC = pathlib.Path.home() / "repos/nanobot/mech/print_sets/_src/hybrid_xl330"; sys.dont_write_bytecode = True; sys.path.insert(0, str(SRC)); sys.argv = sys.argv[:2]   # no jobs of its own
import mitsuba as mi; mi.set_variant("scalar_rgb")
from site_render import *
OUT = pathlib.Path(ARGS[0]).resolve(); N = int(ARGS[1]); A, B = map(int, ARGS[2].split("-")); W = int(ARGS[3]); SPP = int(ARGS[4])
POSE = ARGS[5] if len(ARGS) > 5 else "stand-clay"; CLEAR = "clear" in ARGS[6:]
P, fin, org, tgt, fov = STILL["stand-clay"]; P = STILL[POSE][0]; X = mi.ScalarTransform4f; td = tempfile.mkdtemp(); parts = []
for i, (k, n, m, c, M) in enumerate(assembly(P)):
    q = world(m, M); q = trimesh.Trimesh(q.triangles.reshape(-1, 3), np.arange(len(q.faces)*3).reshape(-1, 3), process=False); f = f"{td}/{i}.ply"; q.export(f); parts.append((f, lin(c[fin])))
OUT.mkdir(parents=True, exist_ok=True)
for v in range(A, B + 1):
    t = time.time(); T = X().rotate([0, 0, 1], -360 * v / N)
    sc = {"type": "scene", "integrator": {"type": "path", "max_depth": 6}, "e": {"type": "constant", "radiance": {"type": "rgb", "value": [.80, .80, .78]}},
          "k": {"type": "rectangle", "to_world": X().look_at(origin=[260, -320, 620], target=[0, 0, 0], up=[0, 0, 1]).scale(170), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.6, 4.5, 4.3]}}},
          "f": {"type": "rectangle", "to_world": X().translate([0, 0, -.15]).scale(4000), "b": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [.74, .74, .70]}}},
          "s": {"type": "perspective", "fov": fov, "to_world": X().look_at(origin=list(org), target=list(tgt), up=[0, 0, 1]), "film": {"type": "hdrfilm", "width": W, "height": W*3//4}, "sampler": {"type": "independent", "sample_count": SPP}}}
    for i, (f, c) in enumerate(parts): sc[f"m{i}"] = {"type": "ply", "filename": f, "to_world": T, "face_normals": True, "b": {"type": "twosided", "x": {"type": "diffuse", "reflectance": {"type": "rgb", "value": c}}}}
    if CLEAR:
        del sc["f"]; sc["integrator"]["hide_emitters"] = True; sc["s"]["film"]["pixel_format"] = "rgba"
        a = np.array(mi.render(mi.load_dict(sc))); al = np.clip(a[..., 3:4], 0, 1); c = np.clip(a[..., :3] / np.maximum(al, 1e-4), 0, 1); c = np.where(c <= .0031308, 12.92 * c, 1.055 * c ** (1/2.4) - .055)
        Image.fromarray((np.concatenate([c, al], 2) * 255 + .5).astype("uint8"), "RGBA").save(OUT / f"{v:02d}.png"); print(v, round(time.time() - t, 1), "s", flush=True); continue
    png = f"{td}/o.png"; mi.util.write_bitmap(png, mi.render(mi.load_dict(sc)), write_async=False); Image.open(png).convert("RGB").save(OUT / f"{v:02d}.png"); print(v, round(time.time() - t, 1), "s", flush=True)
