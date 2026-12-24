"""The sheet of r4_tail_basket. Called by r4_tail_basket.py with its globals. Pictures: the code frame lifted to the floor, tail towards +X."""
import os, math
import numpy as np
from PIL import Image, ImageDraw
from geo import *
import heap_boxes as hb
def fill(n, seed):                   # bricks in the basket, code frame; the sloped floor is a tilted block
    a = math.atan2(ZS2 - ZB, PLAN[-1][0] - XS)
    R = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])
    h = np.array([45.0, 60.0, 25.0])
    c = np.array([XS, 0, ZB + BW]) + R @ np.array([35.0, 0, -25.0 + 0.4])
    return hb.mats(hb.heap(inset(PLAN, BW + 0.4), ZB + BW, lambda x: rim_z(x) - 3.0, n, seed=seed, blocks=[(c, R, h)], tries=400))
def draw(G, N, spp):
    R, s, files, info, pts = (G[k] for k in ("R", "s", "files", "info", "PTS"))
    want = [int(a[1:]) for a in sys.argv if a[0] == "p" and a[1:].isdigit()] or [1, 2, 3, 4]
    os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
    for n in ("tub", "deck", "basket", "rack", "mast", "rake", "brush", "cshin", "cap", "finger", "shoe", "fpad", "coxa", "link", "shin", "boot"):
        cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
    COL = dict(COLOURS)
    lc.ROUGH.update(basket=0.3, rack=0.3, rake=0.3, brush=0.3, mast=0.3)
    CK = ("b_red", "b_yellow", "b_blue")
    B = max((fill(26, sd) for sd in (3, 8, 11)), key=len)
    load = [(CK[i % 3], M) for i, M in enumerate(B)]
    print("bricks drawn", len(load), flush=True)
    half = load[:-3]
    cam = lambda t, v, dist, fov=24: dict(cam=at(t, v, dist), target=t, fov=fov)
    def px(c, p, size):
        o, t = np.array(c["cam"], float), np.array(c["target"], float)
        f = (t - o) / np.linalg.norm(t - o); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r)
        v, k = np.asarray(p, float) - o, size[0] / 2 / math.tan(math.radians(c["fov"] / 2))
        return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ np.cross(r, f)) / (v @ f)
    def label(dr, xy, txt, size=17, line=None):
        f = lc.font(size, True); w = dr.textlength(txt, font=f); x, y = xy[0] - w / 2, xy[1]
        if line:
            dr.line([(xy[0], y + size / 2), tuple(line)], fill="#1a1a1a", width=2)
            dr.ellipse((line[0] - 4, line[1] - 4, line[0] + 4, line[1] + 4), fill="#1a1a1a")
        dr.rounded_rectangle((x - 6, y - 3, x + w + 6, y + size + 5), 5, fill="#ffffff")
        dr.text((x, y), txt, fill="#1a1a1a", font=f)
    T0 = Tr(0, 0, -FLOOR); sh = R["shift"]; TS = Tr(sh[0], sh[1], -FLOOR); st = stance(sh)
    put = lambda T, it: [(n, T @ M) for n, M in it]
    gb = R["grasp"]["brick"]; Mob = sc.obj_matrix(gb); path = [tuple(p) for p in R["path"]]
    S1, S2, S3 = (1040, 780), (1040, 500), (520, 420)
    def key(c):                       # the key light must not stand between camera and robot when looking from +X +Y
        t, d = np.array(c["target"], float), np.array(c["cam"], float) - np.array(c["target"], float)
        side = np.array([-d[1], d[0], 0]) / np.linalg.norm(d[:2])
        o = t + side * 300 + np.array([0, 0, 560]) + 0.10 * d
        return {"key": {"type": "rectangle", "to_world": lc.T().look_at(origin=[float(v) for v in o], target=[float(v) for v in t], up=[0, 0, 1]) @ lc.T().scale([200, 200, 1]), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [5.0, 4.9, 4.7]}}}}
    shot = lambda n, it, c_, size=S1, ghost=(): lc.shot(f"{PRE}_{n}.png", files, it, colours=COL, floor=0.0, spp=spp, size=size, ghost=ghost, extra=key(c_), **c_)
    def stack(big, small, texts, out):
        im = Image.new("RGB", (1040, 780), "#f6f4f0"); im.paste(big, (0, 0))
        for i, p in enumerate(small):
            im.paste(Image.open(p).convert("RGB").resize((342, 276), Image.LANCZOS), (i * 349, 504))
        dr = ImageDraw.Draw(im, "RGBA")
        for i, txt in enumerate(texts): label(dr, (i * 349 + 171, 752), txt, 15)
        p = os.path.join(TMP, out); im.save(p); return p
    r1, r2, r3, r4_ = (os.path.join(TMP, f"{PRE}_r{q}.png") for q in (1, 2, 3, 4))
    rf = tuple(R["rake_floor"][1])
    ell = lambda *a: mv(Tr(XH, YH, 0) @ Rz(SPLAY), np.array([a], float))[0]
    if 1 in want:
        tip = mv(TS @ leg_mats(*rf)["shin"], np.array([[0, 0, ZHEAD - 8]]))[0]
        lit = [("b_yellow", Tr(tip[0] + 22, tip[1] + 14, 0) @ Rz(30)), ("b_blue", Tr(228, 30, 0) @ Rz(-50)), ("s_red", Tr(212, -12, 0) @ Rz(15)), ("b_red", Tr(222, -52, 0) @ Rz(70))]
        shot("r1", put(TS, scene(st, FL=rf, tool_l="held") + load) + lit, cam((52, 16, 48), (0.74, 0.50, 0.66), 1130))
    if 2 in want:
        gn = {}
        for n in CLAW_FIXED + CLAW_MOVING + ("brick",):
            gn[n] = "g_" + n; files["g_" + n], COL["g_" + n] = files[n], COL[n]
        idx = (0, 3, 6)
        trail = [(gn[n], M) for i in idx for n, M in claw_items(TS, path[i], False) if n in gn]
        ob = lambda p: TS @ leg_mats(*p)["shin"] @ Mob
        c2 = cam((84, 22, 88), (0.98, -0.30, 0.52), 1080); top = path[10]; fine_to = path[:11]
        big = Image.open(shot("r2a", put(TS, scene(st, ("brick", Mob), FL=top) + half) + trail + [("brick", ob(path[i])) for i in idx], c2, S2, tuple(gn.values()))).convert("RGB")
        dr = ImageDraw.Draw(big, "RGBA")
        fine = [path[0]] + [q for a, b in zip(fine_to, fine_to[1:]) for q in [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for t in np.linspace(0, 1, 7)[1:]]]
        dr.line([px(c2, mv(ob(p), np.array([[0, 0, 5]]))[0], S2) for p in fine], fill="#d0170fc0", width=4)
        label(dr, (200, 466), "4  brick over the basket, claw opens")
        c3 = [cam((66, 0, 40), (0.02, 0.0, 1.0), 1060), cam((128, 70, 34), (0.95, -0.42, 0.42), 520), cam((100, 40, 84), (0.98, -0.30, 0.45), 820)]
        sm = [shot("r2b", put(TS, scene(st) + half) + [("brick", ob(path[0]))], c3[0], S3), shot("r2c", put(TS, scene(st, ("brick", Mob), FL=path[0]) + half), c3[1], S3),
              shot("r2d", put(TS, scene(st, ("brick", Mob), FL=path[5]) + half), c3[2], S3)]
        im1 = Image.open(sm[0]).convert("RGB"); dr = ImageDraw.Draw(im1, "RGBA")
        o = both(PLAN); o = [tuple(np.array(a) + (np.array(b) - np.array(a)) * t) for a, b in zip(o, o[1:] + o[:1]) for t in np.linspace(0, 1, 12, endpoint=False)]
        old = [px(c3[0], (x, y, rim_z(x) - FLOOR), S3) for x, y in o]
        for i in range(0, len(old), 8): dr.line(old[i:i + 5], fill="#d0170f", width=4)
        P0, P1 = np.array(px(c3[0], (40, 0, 72), S3)), np.array(px(c3[0], (40 + 3 * sh[0], 3 * sh[1], 72), S3))
        u = (P1 - P0) / np.linalg.norm(P1 - P0); v = np.array([-u[1], u[0]])
        dr.line([tuple(P0), tuple(P1 - 14 * u)], fill="#d0170f", width=7); dr.polygon([tuple(P1), tuple(P1 - 20 * u + 12 * v), tuple(P1 - 20 * u - 12 * v)], fill="#d0170f")
        im1.save(sm[0])
        stack(big, sm, (f"1  body shifts {N['shift']:.0f} mm, feet stay", "2  rear claw shuts on it", "3  leg lifts, swings in"), f"{PRE}_r2.png")
    if 3 in want:
        dk = [tuple(p) + (OPEN,) for p in R["dock"]]
        c4 = cam((36, 14, 104), (-0.25, 0.95, 0.42), 760)
        big = Image.open(shot("r3a", put(TS, scene(st, FL=dk[0]) + half), c4, S2)).convert("RGB")
        dr = ImageDraw.Draw(big, "RGBA")
        w = lambda M, p: px(c4, mv(TS @ M, np.array([p], float))[0], S2)
        label(dr, (800, 40), "rake's handle", 16, w(M_DOCK, (-8, 14, -70)))
        label(dr, (610, 40), "open claw", 16, w(leg_mats(*dk[0])["finger"], (-8, 12, -68)))
        label(dr, (160, 466), "1  open claw slides on")
        sm = [shot("r3b", put(TS, scene(st, FL=DOCK + (HOLD,), tool_l="held") + half), cam((10, 30, 100), (-0.25, 0.95, 0.42), 480), S3),
              shot("r3c", put(TS, scene(st, FL=tuple(R["lift"][14]), tool_l="held") + half), cam((36, 14, 122), (-0.25, 0.95, 0.36), 840), S3),
              shot("r3d", put(TS, scene(st, FL=rf, tool_l="held") + half) + [("b_yellow", Tr(*(mv(TS @ leg_mats(*rf)["shin"], np.array([[0, 0, ZHEAD - 8]]))[0][:2] + 16), 0) @ Rz(30))], cam((120, 70, 40), (0.55, 0.95, 0.45), 640), S3)]
        stack(big, sm, ("2  finger shuts on the handle", "3  ankle lifts it out", "4  rake pulls a brick in"), f"{PRE}_r3.png")
    if 4 in want:
        P = lambda x, y, z: Tr(x, y, z - FLOOR)
        ap = [(n, P(0, 0, 0)) for n in ("tub", "rail_tail", "rail_front")] + [(n, P(0, 0, 40)) for n in ("board", "board2", "pillars")] + [("deck", P(0, 0, 72)), ("rack", P(0, 0, 88)), ("mast", P(14, 0, 88)), ("camera", P(26, 0, 88))]
        ap += [("rake", P(0, 0, 118) @ M_DOCK), ("brush", P(0, 0, 118) @ FR_M @ M_DOCK), ("bristles", P(0, 0, 118) @ FR_M @ M_DOCK)]
        ap += [(n, P(46, 0, 0) @ M) for n, M in [("basket", I4)] + load]
        Lm = leg_mats(*WALK); D = lambda x, y, z: P(-125 + x, 62 + y, z) @ Tr(XH, YH, 0) @ Rz(100) @ Tr(-XH, -YH, 0)
        ap += [(n, D(0, 0, 0) @ Lm["fixed"]) for n in ("hip", "horn_hip")] + [("coxa", D(0, 0, 52) @ Lm["coxa"])] + [(n, D(0, 0, 100) @ Lm["coxa"]) for n in ("knee", "horn_knee")]
        ap += [("link", D(-78, -10, 20) @ Lm["thigh"])] + [(n, D(-78, -10, 72) @ Lm["thigh"]) for n in ("foot", "horn_foot")]
        C = D(-10, 70, 0) @ Lm["shin"]
        ap += [("cshin", C), ("shoe", C), ("cap", C @ Tr(0, -20, 0)), ("micro", C @ Tr(0, -46, 0)), ("finger", C @ Tr(-40, 0, 0)), ("fpad", C @ Tr(-34, 0, 0))]
        shot("r4", ap, cam((12, 40, 92), (0.42, 0.90, 0.46), 1230))
    if want != [1, 2, 3, 4] and not all(os.path.exists(p) for p in (r1, r2, r3, r4_)): return
    t = N["tips"]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Tail basket: a hopper behind the rear hips, filled by claws on the rear legs",
             [f"Basket {N['ml']:.0f} ml, about {N['bricks']} loose LEGO 2x4 ({N['full']:.0f} g), slides up off the tail by hand. Front claws cannot reach it ({N['best']:.0f} of {N['need']:.0f} mm), so the robot backs up to a brick.",
              f"Standing {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['size'][2]:.0f} mm, {N['height']:.0f} mm with the camera mast; {N['mass']/1000:.2f} kg. The basket ends {N['past']:.0f} mm behind the rear feet; a full one needs {N['shift']-N['shift0']:.0f} mm more body shift for a pick.",
              f"Load that tips it: {t['all']['tip']/1000:.0f} kg on four feet, {R['tip_pick']:.0f} g while a rear claw picks (body shifted {N['shift']:.0f} mm). Tool swap checked as geometry only."],
             [(r1, f"The tail end, {len(load)} bricks in the basket, a rear claw working the rake\nLid free of the basket: tool rack with the brush, mast with a camera (placeholder) looking back"),
              (r2, "Pick: floor to basket with a rear claw\nSee-through: the claw on its way. Dashed: the basket before the body shift (arrow drawn 3x)"),
              (r3, "Tool swap, by itself: a rear claw reaches over its own hip to the lid\nIt cannot walk while a claw holds something"),
              (r4_, "Pulled apart: basket off its rail, mast, tool rack, lid, boards, tub, one claw leg\nThe nose rail (far end) stays free")],
             [("tub", COL["tub"]), ("lid", COL["deck"]), ("mast", COL["mast"]), ("basket", COL["basket"]), ("rack, rails", COL["rack"]), ("tools", COL["rake"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]),
              ("finger", COL["finger"]), ("micro servo", COL["micro"]), ("rubber", COL["shoe"]), ("leg servos", COL["hip"])], cols=2)
    print("sheet written")
