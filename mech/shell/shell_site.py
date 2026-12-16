"""Body shell, fifth round: looks taken from the concept pictures on the website. LOOK CONCEPTS ONLY, not for printing.
The website's two AI-generated pictures (tool bay, dock) show a low copper-brown body with a dark front visor, a
dark roof panel, side vents, a pull-out tray with an orange handle, legs in the body colour with black feet, and a
dark "screen" face with lit eyes. These four shapes carry those features onto bodies that pass the same fit check
as the earlier rounds (rev E, deck at 22 mm, Pi, camera boards; 2.5 mm for wall and air), so the proportions are
the real ones:
  shuttle  rounded low body, visor, roof panel, vents (cameras screwed to the shell, as in "Beetle, low eyes")
  copper   the Cab shape in copper with a visor set in the head
  screen   soft box with a gloss-black face, the two lenses ringed with light
  trunk    the Classic Cab made 36 mm longer at the back for a pull-out tray
NOT modelled or checked: leg sweep, lidar, battery, scoop, cables, how the tray or the lights would be built.
Run: SHELL_TMP=<dir> uv run --with mitsuba --with numpy --with scipy --with pillow python shell_site.py [spp] [name ...]
  -> shell_site_<name>_34.png / _front.png / _side.png and the sheet shell_site.png"""
import sys, os, math
import numpy as np
import mitsuba as mi
import shell_concepts as sc
import shell_edges as se
from shell_concepts import ZB, RIM, T, plastic, tube, disk, ball, block, write_ply, TMP, srgb
from shell_edges import Poly, Zr, ZL, BROW, EYE_Y, EYE_Z, SAND, ESPRESSO, CREAM

COPPER, COPPER_D, WALNUT, GRAPHITE, ORANGE, SILVER = "#8e4726", "#552a16", "#8d5a36", "#16171a", "#e27a2b", "#b4b7bb"
RUBBER = "#101012"

def lit(rgb):
    return {"type": "area", "radiance": {"type": "rgb", "value": [float(v) for v in rgb]}}

def legs(scene, link):
    """As sc.legs, with the printed links in the body colour, a bright collar at each joint and rubber feet."""
    dark, col, sil, rub = plastic("#202226", 0.3), plastic(link, 0.26), plastic(SILVER, 0.16), plastic(RUBBER, 0.45)
    for k, (hx, hy) in enumerate(sc.HIPS):
        d = np.array([1.0 if hx > -50 else -1.0, 1.0 if hy > 0 else -1.0, 0.0]) / math.sqrt(2)
        yaw = math.degrees(math.atan2(d[1], d[0]))
        hip = np.array([hx, hy, ZB - 1.6 - 14.0])
        knee, ankle, foot = hip + 20 * d, hip + 57 * d + np.array([0, 0, 9.0]), hip + 60 * d
        foot[2] = 5.0
        scene[f"hip{k}"] = block(hip - 4 * d, [11.5, 6.3, 13.5], yaw, dark)
        scene[f"knee{k}"] = block(knee + 4 * d, [11.5, 6.3, 6.3], yaw, dark)
        scene[f"fem{k}"] = tube(knee, ankle, 4.2, col)
        u = (ankle - knee) / np.linalg.norm(ankle - knee)
        scene[f"col{k}"] = tube(knee + 13.5 * u, knee + 17.0 * u, 4.9, sil)
        scene[f"ank{k}"] = block(ankle, [6.3, 6.3, 11.5], yaw, dark)
        scene[f"tib{k}"] = tube(ankle, foot + [0, 0, 6.0], 3.8, col)
        scene[f"boot{k}"] = tube(foot + [0, 0, 6.5], foot + [0, 0, -3.2], 5.4, rub)
        scene[f"sole{k}"] = ball(foot + [0, 0, -3.2], 5.4, rub, scale=[5.4, 5.4, 1.8])
    scene["board"] = block([-50, 0, ZB - 0.8], [50, 30, 0.8], 0, plastic("#1d3a2a", 0.3))

# ---------------------------------------------------------------- rounded body (the tool-bay picture)
def shuttle(name="shuttle", body=COPPER, seam_col=COPPER_D, dark=GRAPHITE, title="Shuttle",
            sub="the tool-bay picture's body: visor, roof panel, side vents", link=None, shape=None):
    sh = sc.Shell(name, **(shape or dict(b=43.0, H=58.0, p=4.6, n_f=4.4, n_b=3.2, taper=0.24, back_top=33.0, eye=(17.5, 27.0))))
    V, N, F = sh.mesh()
    C = V[F].mean(axis=1)
    x, y, z = C[:, 0], C[:, 1], C[:, 2] - ZB
    front = sh.xc + sh.a_f
    hole = np.zeros(len(F), bool)
    for sd in (1, -1):
        p0, nrm = sh.normal(sd * sh.eye_y, sh.eye_z)
        d = C - p0
        hole |= (np.linalg.norm(d - np.outer(d @ nrm, nrm), axis=1) < 6.2) & (np.abs(d @ nrm) < 12)
    zc, hb, xe = sh.eye_z, 10.5, front - 34.0                      # visor: a band round the nose, round ends on the sides
    visor = ((np.abs(z - zc) < hb) & (x > xe)) | (((x - xe) ** 2 + (z - zc) ** 2 < hb * hb) & (np.abs(y) > 20))
    roof = (((np.abs(x + 50.0) / 37.0) ** 4 + (np.abs(y) / 19.0) ** 4) < 1.0) & (z > 30.0)
    s = x + 0.45 * (z - 33.0)                                      # slanted slots high on each side, towards the back
    vent = (np.abs(y) > 30.0) & (np.abs(z - 33.0) < 5.5) & (s > -88.0) & (s < -41.0) & (((s + 88.0) % 5.2) < 2.3)
    seam = (np.abs(z - 9.5) < 0.45) & ~visor
    parts, done = {}, hole.copy()
    for tag, sel, col, alpha in (("visor", visor, dark, 0.07), ("roof", roof, dark, 0.07), ("vent", vent, "#0c0c0d", 0.5),
                                 ("seam", seam, seam_col, 0.3), ("body", np.ones(len(F), bool), body, 0.17)):
        pick = sel & ~done
        done |= pick
        path = os.path.join(TMP, f"site_{name}_{tag}.ply")
        write_ply(path, V, N, F[pick])
        parts[f"sh_{tag}"] = {"type": "ply", "filename": path, "bsdf": plastic(col, alpha)}
    for i, sd in enumerate((1, -1)):
        sc.eye(parts, sh, sd, 6.2, dark, i, lens_r=5.0)
    p0, nrm = sh.normal(0.0, sh.eye_z - 1.0)                        # status light between the lenses
    parts["status"] = {"type": "sphere", "to_world": T().translate([float(v) for v in p0 + 0.1 * nrm]) @ T().scale([1.5, 1.5, 1.5]),
                       "emitter": lit([0.3, 5.0, 1.2])}
    rim = np.concatenate([[[sh.xc, 0.0]], sh.rim * 0.985 + np.array([sh.xc * 0.015, 0])])
    Vr = np.column_stack([rim, np.full(len(rim), ZB + sc.RIM + 0.6)])
    k = np.arange(1, len(rim))
    path = os.path.join(TMP, f"site_{name}_floor.ply")
    write_ply(path, Vr, np.tile([0, 0, -1.0], (len(Vr), 1)), np.stack([np.zeros_like(k), k, np.roll(k, -1)], -1))
    parts["under"] = {"type": "ply", "filename": path, "bsdf": plastic("#1b1c1f", 0.4)}
    g = sh.area_cm2 * 0.1 * 1.24
    return parts, dict(title=title, sub=sub, L=sh.a_f + sh.a_b, W=2 * sh.b, H=sh.H, g_pla=g, ok=True), link or body

# ---------------------------------------------------------------- bodies with edges
def lens(parts, p0, n, tag, ring=None, glow=None):
    p0, n = np.asarray(p0, float), np.asarray(n, float)
    if glow is not None:                                           # a lit ring round the lens
        parts[f"glow{tag}"] = {"type": "disk", "to_world": T().translate([float(v) for v in p0 + 0.25 * n]) @ sc.frame(n) @ T().scale([8.3, 8.3, 1]),
                               "emitter": lit(glow)}
        parts[f"well{tag}"] = disk(p0 + 0.32 * n, n, 6.7, plastic(sc.BLACK, 0.4))
        parts[f"lens{tag}"] = ball(p0 + (0.32 + 0.85 - 4.6) * n, 4.6, plastic(sc.BLACK, gloss=True))
    else:
        se.eye(parts, p0, n, tag, ring)

def edges(name, title, note, pieces, envelopes, facep, extra, ring=None, glow=None):
    """pieces: (Poly, edge radius, lift, colour, roughness). As se.build, with the roughness per piece."""
    ok = se.fits(envelopes, name)
    parts, area, allv = {}, 0.0, []
    for i, (poly, r, lift, col, alpha) in enumerate(pieces):
        V, N, F, a = se.solid(poly, r, lift)
        if any(poly is e for e, _ in envelopes):
            c = V[F].mean(axis=1)
            buried = np.zeros(len(F), bool)
            for other, _ in envelopes:
                if other is not poly:
                    A, D = other.arrays()
                    buried |= ((c @ A.T - D) < -0.3).all(axis=1)
            cr = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
            area += float(np.linalg.norm(cr[~buried], axis=1).sum() / 200)
            allv.append(V)
        path = os.path.join(TMP, f"site_{name}_{i}.ply")
        write_ply(path, V, N, F)
        parts[f"piece{i}"] = {"type": "ply", "filename": path, "bsdf": plastic(col, alpha)}
    for i, sd in enumerate((1, -1)):
        p0, n = facep.enter(np.array([300.0, sd * EYE_Y, Zr(EYE_Z)]), np.array([-1.0, 0, 0]))
        lens(parts, p0, n, i, ring, glow)
    parts.update(extra)
    allv = np.vstack(allv)
    ext = allv.max(0) - allv.min(0)
    ext[2] = allv[:, 2].max() - se.Z0
    return parts, dict(title=title, sub=note, L=ext[0], W=ext[1], H=ext[2], g_pla=area * 0.1 * 1.24, ok=ok)

def slats(extra, tag, xs, z0, z1, hy, col="#0c0c0d", lean=0.0):
    for k, x in enumerate(xs):
        for sd in (1, -1):
            extra[f"{tag}{k}{sd}"] = {"type": "cube", "bsdf": plastic(col, 0.5),
                                      "to_world": T().translate([x, sd * hy, Zr((z0 + z1) / 2)]) @ T().rotate([0, 1, 0], lean) @ T().scale([1.0, 0.35, (z1 - z0) / 2])}

def copper():
    body, head, pieces, env = se.cab_blocks(COPPER, COPPER)
    pieces = [(p, r, lift, col, 0.17) for p, r, lift, col in pieces]
    visor = Poly([15.0, 0.0, ZB + 41.0]).box(10, 60, 28.0, Zr(28.0), Zr(54.0)).cut(BROW, [20.2, 0, Zr(EYE_Z)])
    pieces.append((visor, 2.2, 0, GRAPHITE, 0.07))
    extra = {}
    slats(extra, "vent", [-92 + 5.5 * k for k in range(9)], 24, 36, 36.6, lean=-18.0)
    extra["roof"] = block([-56, 0, Zr(43.1)], [34, 21, 0.3], 0, plastic(GRAPHITE, 0.07))
    p0, n = visor.enter(np.array([300.0, 0.0, Zr(EYE_Z - 1.0)]), np.array([-1.0, 0, 0]))
    extra["status"] = {"type": "sphere", "to_world": T().translate([float(v) for v in p0]) @ T().scale([1.4, 1.4, 1.4]), "emitter": lit([0.3, 5.0, 1.2])}
    parts, info = edges("copper", "Copper Cab", "the Cab you liked, in the website's copper, visor set in the head", pieces, env, visor, extra,
                        ring=(8.2, "#2a2c30"))
    return parts, info, COPPER

def screen():
    base = Poly().box(-104, 20.5, 36.5, ZL, Zr(57.5))
    face = Poly([16.5, 0.0, ZB + 36.0]).box(11, 21.1, 33.0, Zr(13.0), Zr(55.0))
    extra = {"roof": block([-46, 0, Zr(57.6)], [26, 18, 0.3], 0, plastic(GRAPHITE, 0.07))}
    parts, info = edges("screen", "Screen face", "the dock picture's robot: gloss-black face, lenses ringed with light",
                        [(base, 7.0, 0, WALNUT, 0.19), (face, 4.0, 0, GRAPHITE, 0.06)], [(base, 7.0)], face, extra, glow=[0.9, 3.4, 4.6])
    return parts, info, WALNUT

def trunk():
    body = Poly().box(-140, 7, 36.5, ZL, Zr(43))
    head = (Poly([2.0, 0.0, ZB + 40.0]).box(-16, 60, 31.5, Zr(22), Zr(58)).cut(BROW, [19.5, 0, Zr(EYE_Z)])
            .cut([-1, 0, 1], [-16 + 9.0, 0, Zr(58)]))
    extra = {}
    for sd in (1, -1):                                             # tray front on each side of the added length, orange pull
        extra[f"tray{sd}"] = block([-122, sd * 36.7, Zr(21)], [14.5, 0.6, 14.0], 0, plastic(ESPRESSO, 0.24))
        extra[f"pull{sd}"] = block([-122, sd * 38.0, Zr(24)], [7.5, 1.0, 1.7], 0, plastic(ORANGE, 0.25))
    extra["gap"] = block([-105.2, 0, Zr(20)], [0.35, 36.6, 23.0], 0, plastic(se.BROWN, 0.3))
    parts, info = edges("trunk", "Trunk", "Classic Cab, 36 mm longer at the back for a pull-out tray (orange pull)",
                        [(body, 2.0, 0, SAND, 0.24), (head, 2.0, 0, ESPRESSO, 0.24)], [(body, 2.0), (head, 2.0)], head, extra, ring=(9.4, SAND))
    return parts, info, se.CAMEL

def shuttle_tan():
    return shuttle("shuttle_tan", SAND, se.CAMEL, ESPRESSO, "Shuttle, sand", "the same body in the tan and espresso of the Classic Cab", se.CAMEL)

DESIGNS = {"shuttle": shuttle, "shuttle_tan": shuttle_tan, "copper": copper, "screen": screen, "trunk": trunk}
VIEWS = {"34": dict(origin=[400, -330, 250], target=[-45, 0, 50], fov=27),
         "front": dict(origin=[520, 0, 165], target=[-40, 0, 56], fov=21),
         "side": dict(origin=[-10, -640, 120], target=[-55, 0, 50], fov=19)}

def render(name, parts, link, spp, views):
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
                         "emitter": lit([5.2, 5.0, 4.7])},
                 "floor": {"type": "rectangle", "to_world": T().scale([6000, 6000, 1]),
                           "bsdf": {"type": "diffuse", "reflectance": {"type": "rgb", "value": srgb("#d9d4cc")}}}}
        legs(scene, link)
        scene.update(parts)
        path = os.path.join(sc.OUT, f"shell_site_{name}_{view}.png")
        mi.util.write_bitmap(path, mi.render(mi.load_dict(scene)), write_async=False)
        out[view] = path
    return out

if __name__ == "__main__":
    args = sys.argv[1:]
    spp = int(args.pop(0)) if args and args[0].isdigit() else 96
    dims = "dims" in args
    views = [a[2:] for a in args if a.startswith("v=")] or ["34", "front", "side"]
    names = [a for a in args if not a.startswith("v=") and a != "dims"] or list(DESIGNS)
    results = {}
    for n in names:
        parts, info, link = DESIGNS[n]()
        print(f"{n}: {info['L']:.0f} x {info['W']:.0f} x {info['H']:.0f} mm, {info['g_pla']:.0f} g PLA at 1 mm, fit {'ok' if info['ok'] else 'FAILS'}", flush=True)
        if not dims:
            p = render(n, parts, link, spp, views)
            results[n] = ({"34": p.get("34"), "front": p.get("front"), "top": p.get("side")}, info)
            results[n] = ({k: v for k, v in results[n][0].items() if v}, info)
    if len(results) > 1:
        sc.sheet(results, "shell_site.png", cw=560, ch=420)
