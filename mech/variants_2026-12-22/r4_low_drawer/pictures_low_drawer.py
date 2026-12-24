"""Pictures of r4_low_drawer (called by r4_low_drawer.py)."""
import os
import numpy as np
from PIL import Image, ImageDraw

def render(d, s, files, info, q, spp):
    lc, Tr, Rz = d.lc, d.Tr, d.Rz
    zs, zb = -q["st"]["floor"], -d.ZBEL                                    # chassis origin above the floor: standing, sitting
    zc = -q["cr"]["floor"]
    A = d.AL_P
    def cam(t, v, dist):
        v = np.asarray(v, float); return tuple(np.asarray(t, float) + dist * v / np.linalg.norm(v))
    def shot(name, its, t, v, dist, size, fov=24, extra=None, floor=0.0):
        return lc.shot("ld_" + name + ".png", files, its, cam=cam(t, v, dist), target=t, fov=fov, colours=d.COL, floor=floor, spp=spp, size=size, extra=extra)
    load = d.bricks_in_drawer()
    inside = lambda P: [(n, P @ M) for n, M in load]
    def panel(name, cells, labels):                                        # cells: [(path, x, y)]
        im = Image.new("RGB", (1040, 780), "#ffffff"); dr = ImageDraw.Draw(im)
        for p, x, y in cells: im.paste(Image.open(p).convert("RGB"), (x, y))
        for (x, y, t) in labels:
            w = dr.textlength(t, font=lc.font(21, True)); dr.rounded_rectangle((x, y, x + w + 20, y + 34), 6, fill="#ffffff"); dr.text((x + 10, y + 4), t, fill="#161616", font=lc.font(21, True))
        o = os.path.join(d.TMP, name); im.save(o); return o
    SIT = Tr(0, 0, zb)
    # 1 hero
    th = -12.0; T = d.tool_M(th, d.al_sweep(th)); legs = q["work"](th, d.al_sweep(th))
    floorb = [("brick_r", Tr(186, -6, 0) @ Rz(70)), ("brick_y", Tr(108, -4, 0) @ Rz(20)), ("brick_b", Tr(152, -34, 0) @ Rz(-35))]
    t = (34, -8, 6)
    r1 = shot("p1", d.items(legs, T, (0, 0, zb)) + inside(SIT) + floorb, t, (0.92, -0.12, 0.70), 1130, (1040, 780))
    # 2 pick: three moments from above-front, then under the sofa from the side
    cells = []
    for i, th in enumerate((-15.0, -48.0, d.TH_P)):
        T = d.tool_M(th, d.al_sweep(th)); its = d.items(q["work"](th, d.al_sweep(th)), T, (0, 0, zb))
        its += [(n, SIT @ M) for n, M in [("brick_b", m) for _, m in load[:3]]]
        its += [(n, SIT @ d.obj_on_blade(s, "brick", y, th, (15.8, 31.8))) for n, y in (("brick_r", -26.0), ("brick_y", 14.0))]
        cells.append((shot(f"p2{i}", its, (76, 0, 8), (-0.34, -0.30, 1.0), 620, (345, 380)), i * 347 + (1 if i == 2 else 0), 0))
    th = 4.0; T = d.tool_M(th, d.al_sweep(th))
    its = d.items(q["work"](th, d.al_sweep(th)), T, (0, 0, zb)) + inside(SIT) + [("brick_r", SIT @ d.obj_on_blade(s, "brick", -34, th, (15.8, 31.8))), ("brick_b", Tr(205, -10, 0)), ("brick_y", Tr(232, -50, 0) @ Rz(30))]
    its += [("sofa", Tr(-10, 130, 0)), ("sofaleg", Tr(345, -240, 0)), ("sofaleg", Tr(345, 300, 0))]
    t0, v0, D0 = np.array((78, 0, 36.0)), np.array((0.12, -1.0, 0.045)), 1060
    lamp = {"lamp": {"type": "rectangle", "to_world": lc.T().look_at(origin=[230, -1250, 70], target=[110, 0, 20], up=[0, 0, 1]) @ lc.T().scale([260, 60, 1]), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [9, 9, 9]}}}}
    ps = shot("p2s", its, tuple(t0), v0, D0, (1040, 396), fov=26, extra=lamp)
    ims = Image.open(ps).convert("RGB"); dr = ImageDraw.Draw(ims)
    C = np.array(cam(t0, v0, D0)); f = t0 - C; f /= np.linalg.norm(f); rt = np.cross(f, [0, 0, 1]); rt /= np.linalg.norm(rt); u = np.cross(rt, f); k = 520 / np.tan(np.radians(13))
    px = lambda p: (520 + k * np.dot(np.array(p) - C, rt) / np.dot(np.array(p) - C, f), 198 - k * np.dot(np.array(p) - C, u) / np.dot(np.array(p) - C, f))
    for x, y, h in ((-116, -60, 48.5), (268, -60, 60.0)):
        a, b = px((x, y, 0)), px((x, y, h)); dr.line((a, b), fill="#d01020", width=3)
        for c_ in (a, b): dr.line(((c_[0] - 9, c_[1]), (c_[0] + 9, c_[1])), fill="#d01020", width=3)
        dr.rounded_rectangle((b[0] + 7, (a[1] + b[1]) / 2 - 13, b[0] + 62, (a[1] + b[1]) / 2 + 14), 4, fill="#ffffff"); dr.text((b[0] + 12, (a[1] + b[1]) / 2 - 12), f"{h:g}", fill="#d01020", font=lc.font(20, True))
    ims.save(ps); cells.append((ps, 0, 384))
    im2 = panel("ld_panel2.png", cells, [(8, 8, "1  sweep"), (355, 8, "2  to the lip"), (703, 8, "3  in, door shut"), (8, 392, "Under a sofa edge 60 mm up: 48.5 mm high while it sweeps")])
    # 3 swap: come down, lift engaged / swing out
    cells = []
    for i, (th, al, tool) in enumerate(((d.TH_P, d.al_lift(22.0), None), (d.TH_P, A, None), (-38.0, d.al_sweep(-38.0), 1))):
        T = d.tool_M(th, al) if tool else None
        its = d.items(q["work"](th, al), T, (0, 0, zb)) + inside(SIT)
        if i < 2: its = [(n, M) for n, M in its if not (n in d.G_FIX + d.G_COXA + d.G_LINK + d.G_FOOT and np.asarray(M)[1, 3] < -30 and np.linalg.det(np.asarray(M)[:3, :3]) < 0)]
        t, v, dist = ((66, -30, 14), (0.42, -1.0, 0.50), 400) if i < 2 else ((66, 0, 10), (0.80, -0.62, 0.70), 900)
        cells.append((shot(f"p3{i}", its, t, v, dist, (519, 440) if i < 2 else (1040, 336)), (0, 521, 0)[i], (0, 0, 444)[i]))
    im3 = panel("ld_panel3.png", cells, [(8, 8, "1  leg above the parked door"), (529, 8, "2  straight down, coupled"), (8, 452, "3  hip swings out: the door is now the sweeper")])
    # 4 pulled apart
    P = Tr(0, 0, zs); up = lambda n, z, x=0: (n, P @ Tr(x, 0, z)); ap = []
    ap += [up("pan", 0), up("rail_tail", 0, -14), up("board", 0), up("pillars", 0), up("board2", 0), up("lid", 62), up("screws", 80), up("camera", 74)]
    ap += [up("drawer", 0, 92), up("sweeper", 0, 142), up("lipstrip", 0, 142)] + [(n, P @ Tr(92, 0, 0) @ M) for n, M in load]
    for n in d.SIDE:
        if n != "front left": ap += [(k, P @ d.leg_mats(n, (45, 0, 0))["fix"]) for k in d.G_FIX]
    M = P @ Tr(d.XH, d.YH, 0) ; ap += [(k, M) for k in d.G_FIX]
    M = P @ Tr(d.XH, d.YH, 0) @ Rz(62.0)
    for ns, dx in ((("coxa",), 24), (("knee", "horn_knee"), 62), (("link",), 96), (("foot", "horn_foot"), 134), (("shin", "rail_shin", "boot"), 166)): ap += [(k, M @ Tr(dx, 0, 0)) for k in ns]
    ap += [("socket", M @ Tr(166, -26, 0))]
    ap += [(k, Tr(70, -165, 0) @ Rz(-60) @ Tr(-d.fl.XA0, 0, -d.fl.FZ)) for k in ("shin", "rail_shin", "g_palm", "g_base", "g_servo", "g_finger", "g_pad")]
    r4 = shot("p4", ap, (66, 62, 34), (0.86, 0.06, 0.62), 1380, (1040, 780))
    im = lc.sheet(os.path.join(d.HERE, "r4_low_drawer.png"), "Round 4: low drawer. It sits down like a dustpan and wipes bricks into itself",
        ["Walks crouched at 53.5 mm, sits and collects at 48.5 mm, stands at 72 mm. Drawer 252 ml, 19 loose 2x4 bricks, slides out forwards, emptied by hand. About 1130 g without battery.",
         "The hip stack is broken: every servo lies flat, so legs no longer reach over the back as arms. The sweeper is also the drawer's door, and the leg takes it by itself. CAD only, nothing built."],
        [(r1, "The robot sitting, sweeper on the front left leg, bricks in the drawer\nThe drawer's floor is the belly; its front lip lies on the floor."),
         (im2, "Floor to drawer: one hip turn, all at the same height\nThe blade ends as the closed door. Sofa view: to scale, from the side."),
         (im3, "The leg takes the sweeper by itself\n15 mm straight down onto a tapered dovetail. In 1 and 2 the front right leg is left out of the picture."),
         (r4, "Pulled apart\nPan, lid, boards; drawer; sweeper door; one leg. Left: the leg gripper, fitted by hand.")],
        [("pan, lid", d.COL["pan"]), ("drawer", d.COL["drawer"]), ("sweeper = door", d.COL["sweeper"]), ("hip bracket", d.COL["coxa"]), ("thigh", d.COL["link"]), ("shin", d.COL["shin"]),
         ("socket, tool rails", d.COL["socket"]), ("leg gripper", d.COL["g_finger"]), ("servos", d.COL["hip"]), ("boards", d.COL["board2"])], cols=2)
    a = Image.open(im); a.resize((1100, int(a.height * 1100 / a.width)), Image.LANCZOS).save(os.path.join(d.TMP, "view.png"))
    print("sheet written")
