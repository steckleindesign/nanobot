# Pictures and sheet of r4_boards_on_edge; run by r4_boards_on_edge.py after its checks (shares its names).
from PIL import Image, ImageDraw
os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
for n in ("tub", "cap_f", "cap_r", "cover", "cover2", "basket", "handle", "rake", "wand", "blade", "lip"):
    cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
at = d.at
lc.ROUGH.update({n: 0.16 for n in CK + ("brick", "small brick", "o_cap")}, basket=0.3, handle=0.3, blade=0.3, lip=0.5, cover=0.3, cover2=0.3, rake=0.25)
nh = min(bn["bricks"], len(BR))
load = [(CK[i % 3], M) for i, M in enumerate(BR[:nh])]
half = load[: nh * 2 // 3]
def cam(t, v, dist): return dict(cam=at(t, v, dist), target=t, fov=24)
def px(c_, p, size):
    o, t = np.array(c_["cam"], float), np.array(c_["target"], float)
    f = (t - o) / np.linalg.norm(t - o)
    r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r)
    u, v = np.cross(r, f), np.asarray(p, float) - o
    k = size[0] / 2 / math.tan(math.radians(12))
    return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)
def label(dr, xy, txt, size=17, fill="#1a1a1a"):
    f = lc.font(size, True)
    w = dr.textlength(txt, font=f)
    x, y = xy[0] - w / 2, xy[1]
    dr.rounded_rectangle((x - 6, y - 3, x + w + 6, y + size + 5), 5, fill="#ffffffe0")
    dr.text((x, y), txt, fill=fill, font=f)
def callout(dr, p, xy, txt, size=16):
    dr.line([p, (xy[0], xy[1] + 10)], fill="#1a1a1a", width=2)
    dr.ellipse((p[0] - 4, p[1] - 4, p[0] + 4, p[1] + 4), fill="#1a1a1a")
    label(dr, xy, txt, size)
shot = lambda n, it, c_, size=(1040, 780), ghost=(): lc.shot(f"{PRE}_{n}.png", files, it, **c_, colours=COL, ghost=ghost, floor=0.0, spp=spp, size=size)
sv = E["shift"] * np.array(E["nrm"])
T0, TS = Tr(0, 0, -FLOOR), Tr(sv[0], sv[1], -FLOOR)
only = os.environ.get("ONLY", "1234")
# 1 hero
litter = [("b_yellow", Tr(182, 20, 0) @ Rz(25)), ("b_blue", Tr(196, 74, 0) @ Rz(-50)), ("small brick", Tr(150, -14, 0) @ Rz(10)), ("b_red", Tr(200, -44, 0) @ Rz(80)), ("wrapper", Tr(40, 128, 0) @ Rz(20)), ("o_cap", Tr(96, 158, 0))]
if "1" in only:
    shot("r1", robot(load=load) + litter, cam((42, 14, 40), (0.72, 0.62, 0.74), 960))
# 2 pick
gb = G["brick"]
Mob, pb = d.obj_matrix(gb), path_of(gb, 13)
ob = lambda fl, T_: T_ @ Tr(XH, YH, 0) @ Rz(fl[0]) @ d.M_shin(fl[1], fl[2]) @ Mob
if "2" in only:
    gn = {}
    for n in d.CLAW_FIXED + d.CLAW_MOVING:
        gn[n] = "g_" + n
        files["g_" + n], COL["g_" + n] = files[n], COL[n]
    gh = tuple(gn.values())
    gi = (0, 3, 6)
    trail = [(gn[n], M) for i in gi for n, M in d.claw_items(TS, pb[i], False) if n in gn]
    S2, S3 = (1040, 500), (520, 420)
    c2 = cam((35, 25, 104), (0.95, -0.55, 0.50), 1240)
    a1 = shot("r2a", robot(qs, pb[-1], ("brick", Mob), dx=sv[0], dy=sv[1], load=half) + trail + [("brick", ob(pb[i], TS)) for i in gi], c2, S2, gh)
    c3 = [cam((5, 0, 40), (-0.02, 0.0, 1.0), 1010), cam((100, 60, 38), (0.95, -0.30, 0.38), 420), cam((75, 40, 95), (0.95, -0.55, 0.45), 960)]
    f1 = robot(qs, WALK, None, dx=sv[0], dy=sv[1], load=half) + [("brick", ob(pb[0], TS))]
    small = [shot("r2bcd"[:2] + "bcd"[i], f, c3[i], S3) for i, f in enumerate((f1, robot(qs, pb[0], ("brick", Mob), dx=sv[0], dy=sv[1], load=half), robot(qs, pb[5], ("brick", Mob), dx=sv[0], dy=sv[1], load=half)))]
    big = Image.open(a1).convert("RGB")
    dr = ImageDraw.Draw(big, "RGBA")
    dr.line([px(c2, mv(ob(p, TS), np.array([[0, 0, 5]]))[0], S2) for p in path_of(gb, 60)], fill="#d0170fc0", width=4)
    label(dr, (200, 464), "4  brick over the basket, claw opens")
    im1 = Image.open(small[0]).convert("RGB")
    dr = ImageDraw.Draw(im1, "RGBA")
    old = [px(c3[0], (x, y, RIM - FLOOR), S3) for x, y in poly_in(0.0)]
    for i in range(0, len(old), 8):
        dr.line(old[i:i + 5], fill="#d0170f", width=4)
    A_, B_ = np.array(px(c3[0], (0, 0, RIM - FLOOR), S3)), np.array(px(c3[0], (3 * sv[0], 3 * sv[1], RIM - FLOOR), S3))
    u = (B_ - A_) / np.linalg.norm(B_ - A_); v = np.array([-u[1], u[0]])
    dr.line([tuple(A_), tuple(B_ - 14 * u)], fill="#d0170f", width=7)
    dr.polygon([tuple(B_), tuple(B_ - 20 * u + 12 * v), tuple(B_ - 20 * u - 12 * v)], fill="#d0170f")
    im1.save(small[0])
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(big, (0, 0))
    for i, p in enumerate(small):
        im.paste(Image.open(p).convert("RGB").resize((342, 276), Image.LANCZOS), (i * 349, 504))
    dr = ImageDraw.Draw(im, "RGBA")
    for i, txt in enumerate((f"1  body shifts {E['shift']} mm, feet stay", "2  claw shuts on the brick", "3  leg lifts and folds back")):
        label(dr, (i * 349 + 171, 750), txt, 15)
    im.save(os.path.join(TMP, f"{PRE}_r2.png"))
# 3 swap: four frames
if "3" in only:
    SZ = (520, 390)
    cs = cam((42, 30, 112), (-0.05, 0.80, 0.80), 540)
    cf = cam((85, 62, 50), (0.95, 0.42, 0.42), 800)
    k = dict(dx=sv[0], dy=sv[1], load=half)
    use_ = (SPLAY, UA, UP, PHG)
    tip = mv(TS @ d.leg_mats(*use_)["shin"], np.array([[-11.0, -9.0, -TIB - 20.0]]))[0]
    frames = [(robot(qs, (OUT + 6,) + OFF_ + (PHG + 14,), **k), cs, "1  open claw reaches back to the parked rake"),
              (robot(qs, (THD, AD, PSID, PHG), tool="rake", docked=None, **k), cs, "2  hip turns 26 deg in, claw shuts on the handle"),
              (robot(qs, (OUT, AD, PSID, PHG), tool="rake", docked=None, **k), cs, "3  same hip turns back: rake slides out of the dock"),
              (robot(qs, use_, tool="rake", docked=None, **k) + [("b_blue", Tr(tip[0] - 14, tip[1] - 14, 0) @ Rz(SPLAY + 90)), ("b_red", Tr(tip[0] - 34, tip[1] + 8, 0) @ Rz(20))], cf, "4  rake down, pulling bricks in")]
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    for i, (it, c_, txt) in enumerate(frames):
        p = Image.open(shot(f"r3{i}", it, c_, SZ)).convert("RGB")
        dr = ImageDraw.Draw(p, "RGBA")
        if i == 2:                                                         # the tongue's arc
            arc = [px(c_, mv(TS, np.array([[XH - RC * math.cos(math.radians(t)), YH - RC * math.sin(math.radians(t)) , ZC_ + 8]]))[0], SZ) for t in np.linspace(OUT, THD - 14, 20)]
            dr.line(arc, fill="#d0170f", width=4)
            q0, q1 = np.array(arc[0]), np.array(arc[1]); u = (q0 - q1) / np.linalg.norm(q0 - q1); v = np.array([-u[1], u[0]])
            dr.polygon([tuple(q0 + 14 * u), tuple(q0 + 9 * v), tuple(q0 - 9 * v)], fill="#d0170f")
        label(dr, (260, 362), txt, 15)
        im.paste(p.resize((517, 387), Image.LANCZOS), ((i % 2) * 523, (i // 2) * 393))
    im.save(os.path.join(TMP, f"{PRE}_r3.png"))
# 4 pulled apart (left) and cut open (right)
if "4" in only:
    H_ = Tr(XH, YH, 0) @ Rz(SPLAY)
    ap = [(n, T0) for n in ("tub", "rail_nose", "cap_r", "cover2", "board2", "parts2")] + [("cap_f", T0 @ Tr(0, 0, 22)), ("blade", T0 @ Tr(28, 0, -4)), ("lip", T0 @ Tr(28, 0, -4))]
    ap += [(n, T0 @ Tr(0, 50, 0)) for n in ("board", "parts")] + [("cover", T0 @ Tr(0, 104, 0)), ("rake", T0 @ Tr(-10, 104, 50) @ M_DOCK)]
    U = T0 @ Tr(0, 0, 104)
    ap += [("basket", U), ("pivots", U), ("handle", U @ b.M_handle(90))] + [(n, U @ M) for n, M in load]
    Hr = FR_M @ H_                                                         # front right leg pulled off
    Pl = T0 @ Tr(58, -12, 0)
    ap += [(n, Pl @ Hr @ Rz(45)) for n in ("hip", "horn_hip")] + [("coxa", Pl @ Hr @ Tr(6, 0, 28))] + [(n, Pl @ Hr @ Tr(10, 0, 62)) for n in ("knee", "horn_knee")]
    Mt = Pl @ Hr @ Tr(46, 0, 30) @ d.M_thigh(A0)
    ap += [("link", Mt), ("foot", Mt @ Tr(0, 0, 36)), ("horn_foot", Mt @ Tr(0, 0, 36))]
    Mc = Pl @ Hr @ Tr(66, 0, 0) @ d.M_shin(A0, PSI0)
    ap += [(n, Mc) for n in ("cshin", "shoe", "cap", "micro")] + [(n, Mc @ Tr(-24, 0, 0)) for n in ("finger", "fpad")]
    SA, SB = (560, 780), (472, 780)
    ca = cam((38, -8, 88), (0.86, 0.60, 0.50), 1250)
    pa = Image.open(shot("r4a", ap, ca, SA)).convert("RGB")
    dr = ImageDraw.Draw(pa, "RGBA")
    for p, xy, txt in (((0, 50, 192), (150, 40), "basket lifts out with its load"), ((30, 88, 50), (330, 660), "board on edge"), ((-20, 156, 50), (450, 610), "cover, roof and dock")):
        callout(dr, px(ca, p, SA), xy, txt, 14)
    XC = 6.0
    for n in ("tub", "cover", "cover2", "basket", "handle", "parts", "parts2"):
        w = s[n].intersect(box(-300, XC, -300, 300, -200, 300))
        b.reg(files, info, pts, "cut_" + n, w)
        COL["cut_" + n] = COL[n]
    keep = [(n, M) for n, M in load if (M @ np.append(np.zeros(3), 1))[0] < XC - 9]
    ct = [("cut_" + n, T0) for n in ("tub", "cover", "cover2", "basket", "handle", "parts", "parts2")] + [("board", T0), ("board2", T0), ("cap_r", T0)] + [(n, T0 @ M) for n, M in keep]
    ct += d.stock_items(T0 @ RL_M, WALK[:3]) + d.stock_items(T0 @ RR_M, WALK[:3])
    cb = cam((0, 0, 60), (0.92, 0.20, 0.52), 500)
    pb_ = Image.open(shot("r4b", ct, cb, SB)).convert("RGB")
    dr = ImageDraw.Draw(pb_, "RGBA")
    F_ = -FLOOR
    label(dr, (236, 14), "cut across the middle", 17)
    callout(dr, px(cb, (45, YB1, 20 + F_), SB), (392, 610), "board on edge", 15)
    callout(dr, px(cb, (45, -YB1, 20 + F_), SB), (80, 610), "board on edge", 15)
    callout(dr, px(cb, (XC, 47, RT + 0.5 + F_), SB), (380, 110), "roof and collar", 15)
    callout(dr, px(cb, (XC, 0, ZB + 0.8 + F_), SB), (236, 672), f"basket floor {ZB + WT + F_:.0f} mm above the floor", 15)
    callout(dr, px(cb, (XC, -HYC + 1, RIM - 1 + F_), SB), (92, 130), "rim = hip tops", 15)
    label(dr, (236, 720), f"{RIM - ZB - WT:.0f} mm deep, {ml:.0f} ml", 17)
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(pa, (0, 0)); im.paste(pb_, (568, 0))
    im.save(os.path.join(TMP, f"{PRE}_r4.png"))
P4 = [os.path.join(TMP, f"{PRE}_r{i}.png") for i in (1, 2, 3, 4)]
if all(os.path.exists(p) for p in P4):
    yes, no = [NAME.get(o, o) for o in OBJ if ok[o]], [NAME.get(o, o) for o in OBJ if not ok[o]]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Boards on edge in the side walls, so the basket sinks through the whole body",
             [f"Basket: {ml:.0f} ml, {ml/212:.1f} x the stock-chassis basket (212 ml); {bn['bricks']} LEGO 2x4 by the volume rule; {RIM-ZB-WT:.0f} mm deep, rim level with the hip tops ({rim:.0f} mm). Mass {M0/1000:.2f} kg, 14 servos, {gp:.0f} g printed, body {bhi[0]-blo[0]-179:.0f} mm longer than stock.",
              f"Pick to basket {'checked' if yes else 'FAILED'} for: {', '.join(yes) or 'nothing'}{'; NOT: ' + ', '.join(no) if no else ''}. Body shifts {E['shift']} mm first; balance margin {min(allm):.0f} mm on three feet. Hips swing {SPLAY-h0:.0f} deg forward, {h1-SPLAY:.0f} back (stock 51 / 115).",
              f"Swaps the claw's tool by itself in one dock on the left pod: {'clear in geometry' if swok else 'FAILED, see the check'}. The parked rake stands {hit[2]-legtop:.0f} mm above the hip tops. Connectors and servo holes assumed; leads not drawn."],
             [(P4[0], f"Hero: {nh} bricks sunk between the two boards\nRake parked in the dock on the left pod, sweep blade on the nose"),
              (P4[1], "Pick: floor to basket with the front left claw\nSee-through: the claw earlier on its way. Dashed: the mouth before the shift (arrow drawn 3x)"),
              (P4[2], "Swap: the claw takes the rake by itself\nOnly the hip turns while the tongue is in the slot; putting it back is the same in reverse"),
              (P4[3], "Pulled apart, and cut open across the middle\nCover, board and wall share four screws a side; bricks meet the collar and the roof, not a board")],
             [("chassis", COL["tub"]), ("covers", COL["cover"]), ("basket", COL["basket"]), ("boards", COL["board"]), ("handle", COL["handle"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]),
              ("finger", COL["finger"]), ("micro servo", COL["micro"]), ("rubber", COL["shoe"]), ("rails", COL["rail_nose"]), ("tools", COL["rake"]), ("leg servos", COL["hip"]), ("LEGO", COL["b_red"])], cols=2)
    im = Image.open(os.path.join(HERE, f"{SLUG}.png"))
    im.resize((1100, round(im.height * 1100 / im.width)), Image.LANCZOS).save(os.path.join(TMP, "small.png"))
    print("sheet written")
