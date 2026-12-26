"""Website pictures from site_model.py. args: out dir, then jobs: still names or 'thumbs:a-b'"""
import sys, os, tempfile, mitsuba as mi; mi.set_variant("scalar_rgb")
from site_model import *; from PIL import Image
OUT = pathlib.Path(sys.argv[1])
def lin(h): return [float(int(h[i:i+2], 16)/255)**2.2 for i in (1, 3, 5)]
def shot(P, fin, org, tgt, fov, w, h, spp, name, hide=()):
    td = tempfile.mkdtemp(); X = mi.ScalarTransform4f()
    sc = {"type": "scene", "integrator": {"type": "path", "max_depth": 6}, "e": {"type": "constant", "radiance": {"type": "rgb", "value": [.80, .80, .78]}},
          "k": {"type": "rectangle", "to_world": X.look_at(origin=[260, -320, 620], target=[0, 0, 0], up=[0, 0, 1]).scale(170), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.6, 4.5, 4.3]}}},
          "f": {"type": "rectangle", "to_world": X.translate([0, 0, -.15]).scale(4000), "b": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [.74, .74, .70]}}},
          "s": {"type": "perspective", "fov": fov, "to_world": X.look_at(origin=list(org), target=list(tgt), up=[0, 0, 1]), "film": {"type": "hdrfilm", "width": w, "height": h}, "sampler": {"type": "independent", "sample_count": spp}}}
    for i, (k, n, m, c, M) in enumerate(assembly(P)):
        if n in hide: continue
        q = world(m, M); q = trimesh.Trimesh(q.triangles.reshape(-1, 3), np.arange(len(q.faces)*3).reshape(-1, 3), process=False); f = f"{td}/{i}.ply"; q.export(f)
        sc[f"m{i}"] = {"type": "ply", "filename": f, "face_normals": True, "b": {"type": "twosided", "x": {"type": "diffuse", "reflectance": {"type": "rgb", "value": lin(c[fin])}}}}
    png = f"{td}/o.png"; mi.util.write_bitmap(png, mi.render(mi.load_dict(sc)), write_async=False); Image.open(png).convert("RGB").save(OUT / name, quality=86, method=6); print(name, flush=True)
BY = {p["label"]: p for p in POSES}; ST = BY["Standing"]; DR = dict(ST, drawer=45.)
HERO = ((560, -400, 330), (2, 0, 42), 33)
STILL = {"stand-clay": (ST, 0, *HERO), "stand-sage": (ST, 1, *HERO), "tray-sage": (BY["Load the tray"], 1, (500, -300, 330), (8, 6, 58), 34), "tray-clay": (BY["Load the tray"], 0, (500, -300, 330), (8, 6, 58), 34),
         "drawer-clay": (DR, 0, (590, 60, 250), (25, 0, 42), 31), "inside-sage": (ST, 1, (330, -300, 500), (6, -4, 34), 38, ("tray", "lid"))}
VA = dict(Angle=((520, -290, 340), 33), Side=((40, -670, 225), 28), Front=((670, 0, 225), 28), Top=((1, 0, 800), 33))
for j in sys.argv[2:]:
    if j.startswith("thumbs"):
        a, b = map(int, j.split(":")[1].split("-"))
        for i in range(a, b):
            o, f = VA[POSES[i]["view"]]; shot(POSES[i], 0, o, (0, 0, 45), f, 480, 340, 48, f"poses/{i}.webp")
    else: q = STILL[j]; shot(q[0], q[1], q[2], q[3], q[4], 1200, 900, 110, j + ".webp", *q[5:])
