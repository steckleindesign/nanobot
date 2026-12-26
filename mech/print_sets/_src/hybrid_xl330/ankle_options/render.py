"""Pictures of the ankle options. args: option view out.png   (option: now | beside | straddle | bent | lip; view: stand | fold | sit)"""
import sys, os, tempfile, json
import mitsuba as mi; mi.set_variant("scalar_rgb")
from rig import *; from sreach import _O
opt, view, outp = sys.argv[1:4]
KW = dict(now={}, lip={}, beside=dict(mirror=True), straddle=dict(dz=-12, dx=-10), bent=dict(dz=-22, dx=-16, bend=45))[opt]
FOLD = dict(now=100, lip=100, beside=168, straddle=140, bent=148)[opt]
L = Leg(None if opt in ("now", "lip") else opt, **KW); bend = L.par.get("bend", 0)
NEW = (.95, .42, .05); BODY = (.56, .12, .06); TRAY = (.84, .58, .28); DARK = (.03, .03, .035); LEGC = (.30, .12, .08); SERVO = (.05, .05, .06)
slide = 58.0 if view == "fold" else 0.0; items = []
st = lambda n: tm(cq.importers.importStep(str(_O / (n + ".step"))))
def lip20():
    return cq.Workplane("XY").polyline([(58, -48), (66, -48), (80, -44), (98, -40), (98, 40), (80, 44), (66, 48), (58, 48)]).close().extrude(1.6)\
        .cut(cq.Workplane("XZ").polyline([(90, 1.6), (99, 0.6), (99, 3), (90, 3)]).close().extrude(60, both=True))\
        .union(cq.Workplane("XY").polyline([(62, 46.4), (80, 42.4), (98, 38.4), (98, 40), (80, 44), (62, 48)]).close().extrude(9))\
        .union(cq.Workplane("XY").polyline([(62, -46.4), (80, -42.4), (98, -38.4), (98, -40), (80, -44), (62, -48)]).close().extrude(9))
d = st("drawer"); d.apply_translation((slide, 0, 0))
items += [("b", st("pan"), BODY), ("b", st("lid"), BODY), ("d", d, (.70, .30, .18)), ("t", st("tray"), TRAY)]
if opt == "lip":
    m = tm(lip20()); m.apply_translation((0, 0, 0.3)); items.append(("lip", m, NEW))
for n, m in STAT.items():
    if n.startswith(("cam", "lens", "rim")): items.append((n, m, DARK))
if view == "sit": z0 = 0.0; t = -46; poses = [(-20, t, t, 24), (60, t, t, 24), (45, t, 20, 0), (45, t, 20, 0)]
else:
    t = -32; a = t + 90
    z0 = -L.low(45, t, a - bend); s = (45, t, a, 24)
    poses = [s] * 4
    if view == "fold": J = json.load(open(os.environ["SHELL_TMP"] + f"/ank/c_{opt}.json")); poses[0] = (*J["pose"], L.shut)
col = lambda n: NEW if (n == "cshin" and opt not in ("now", "lip")) else DARK if n in ("shoe", "fpad", "boot") else SERVO if n in ("knee", "foot", "hip", "micro", "horn_knee", "horn_foot", "horn_hip") else LEGC
def brick(c, rot=0): b = trimesh.creation.box((15.8, 31.8, 9.6)); b.apply_transform(trimesh.transformations.rotation_matrix(rot, (0, 0, 1))); b.apply_translation(c); return b
for leg in range(4):
    front = leg < 2; my = leg in (1, 2); Y = np.diag([1, -1, 1, 1.0])
    h, tt, aa, op = poses[leg]
    if front: aa = aa - (bend if not (view == "fold" and leg == 0) else 0)
    fr = list(frames(leg, h, tt, aa)); hm = T((1, 1, -1, -1)[leg] * HX, (1, -1, 1, -1)[leg] * HY, HB) @ RZ((0, 0, 180, 180)[leg])
    if front:
        P = dict(L.P); P.pop("brick"); fr.append(fr[2] @ ((Y @ L.op(op) @ Y) if my else L.op(op)))
        for n in ("hip", "horn_hip"): P[n] = ("fixed", K.PARTS[n][1])
    else:
        P = {n: (f, m) for n, (f, m) in K.PARTS.items() if n not in CLAW}
    for n, (f, m) in P.items():
        m = m.copy()
        if my and not (front and n in ("hip", "horn_hip")): m.apply_transform(Y)
        if (not front) and leg == 2 and False: pass
        m.apply_transform(hm if f == "fixed" else fr[f]); items.append((n, m, col(n)))
    if front and leg == 0 and view == "fold": items.append(("B", L.brick(h, tt, aa), (.75, .05, .03)))
if view == "sit": items += [("B", brick((104, -6, 4.8), -.4), (.75, .05, .03)), ("B", brick((30, 20, 6.5), .4), (.8, .45, .03))]
td = tempfile.mkdtemp(); sc = {"type": "scene", "integrator": {"type": "path", "max_depth": 4}, "e": {"type": "constant", "radiance": {"type": "rgb", "value": [.75, .74, .72]}},
 "k": {"type": "rectangle", "to_world": mi.ScalarTransform4f().look_at(origin=[250, 300, 600], target=[0, 0, 0], up=[0, 0, 1]).scale(160), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [5, 4.9, 4.6]}}},
 "f": {"type": "rectangle", "to_world": mi.ScalarTransform4f().translate([0, 0, -z0 - .2]).scale(3000), "b": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [.72, .70, .67]}}}}
org, tg, fov = dict(stand=((430, 400, 260), (30, 10, 5), 30), fold=((330, 400, 360), (70, 30, 35), 27), sit=((430, 250, 330), (55, 0, 5), 28))[view]
sc["s"] = {"type": "perspective", "fov": fov, "to_world": mi.ScalarTransform4f().look_at(origin=list(org), target=list(tg), up=[0, 0, 1]), "film": {"type": "hdrfilm", "width": 760, "height": 600}, "sampler": {"type": "independent", "sample_count": 48}}
for i, (n, m, c) in enumerate(items):
    p = f"{td}/{i}.ply"; m = trimesh.Trimesh(m.triangles.reshape(-1, 3), np.arange(len(m.faces) * 3).reshape(-1, 3), process=False); m.export(p)
    sc[f"m{i}"] = {"type": "ply", "filename": p, "face_normals": True, "b": {"type": "twosided", "x": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [v ** 2.2 for v in c] if n != "B" else list(c)}}}}
mi.util.write_bitmap(outp, mi.render(mi.load_dict(sc)))
