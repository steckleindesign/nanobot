# Pictures and sheet of r4_sorting_bins; run by r4_sorting_bins.py after its checks (shares its names).
from PIL import Image, ImageDraw
os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
for n in ("tub", "cap_f", "cap_r", "cover", "cover2", "bin_l", "bin_r", "hand_l", "hand_r", "flap", "bar", "wand", "brush"):
    cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
SKY, FLAPC, SERVO = "#7fb2e5", "#e8437a", "#1668ff"
COL = dict(b.COL, cover="#e2ded4", cover2="#e2ded4", cap_f="#b3aea3", cap_r="#b3aea3", parts="#e8e4d8", parts2="#e8e4d8", board="#1f7a45", board2="#1f7a45", bin_l="#f7f3e8", bin_r="#8fa3ad",
           hand_l="#2c3644", hand_r="#2c3644", piv_l="#8d9095", piv_r="#8d9095", flap=FLAPC, fservo=SERVO, micro=SERVO, bar="#f0b429", wand=SKY, brush=SKY, magtip="#c9ced6", bristle="#3b2f2a",
           w_silver="#c4cad2", w_green="#3fae5a", w_purple="#b06ad0", tissue="#fbfbf8", cap_o="#f08a24", cap_g="#1f9a8a", screw="#8d9095")
lc.ROUGH.update({n: 0.16 for n in CK + ("brick", "small brick", "cap_o", "cap_g")}, bin_l=0.3, bin_r=0.3, hand_l=0.3, hand_r=0.3, flap=0.25, cover=0.3, cover2=0.3, wand=0.3, brush=0.3, bar=0.3, w_silver=0.12, w_green=0.15, w_purple=0.15, tissue=0.6)
b.reg(files, info, pts, "screw", cq.Workplane("XY").circle(1.5).extrude(9).union(cq.Workplane("XY").circle(3).extrude(2)).rotate((0, 0, 0), (0, 1, 0), 90).translate((0, 0, 3)))
def cam(t, v, dist): return dict(cam=d.at(t, v, dist), target=t, fov=24)
def px(c_, p, size):
    o, t = np.array(c_["cam"], float), np.array(c_["target"], float)
    f = (t - o) / np.linalg.norm(t - o)
    r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r)
    u, v = np.cross(r, f), np.asarray(p, float) - o
    k = size[0] / 2 / math.tan(math.radians(12))
    return size[0] / 2 + k * (v @ r) / (v @ f), size[1] / 2 - k * (v @ u) / (v @ f)
def label(dr, xy, txt, size=17, fill="#1a1a1a", bg_="#ffffff"):
    f = lc.font(size, True)
    w = dr.textlength(txt, font=f)
    x, y = xy[0] - w / 2, xy[1]
    dr.rounded_rectangle((x - 6, y - 3, x + w + 6, y + size + 5), 5, fill=bg_)
    dr.text((x, y), txt, fill=fill, font=f)
def callout(dr, p, xy, txt, size=16):
    dr.line([p, (xy[0], xy[1] + size / 2)], fill="#1a1a1a", width=2)
    dr.ellipse((p[0] - 4, p[1] - 4, p[0] + 4, p[1] + 4), fill="#1a1a1a")
    label(dr, xy, txt, size)
def arrow(dr, P, w=6, col="#d0170f"):
    P = [np.array(p, float) for p in P]
    u = (P[-1] - P[-2]) / np.linalg.norm(P[-1] - P[-2]); v = np.array([-u[1], u[0]])
    dr.line([tuple(p) for p in P[:-1]] + [tuple(P[-1] - 2.5 * w * u)], fill=col, width=w)
    dr.polygon([tuple(P[-1]), tuple(P[-1] - 3.4 * w * u + 2 * w * v), tuple(P[-1] - 3.4 * w * u - 2 * w * v)], fill=col)
shot = lambda n, it, c_, size=(1040, 780), ghost=(): lc.shot(f"{PRE}_{n}.png", files, it, **c_, colours=COL, ghost=ghost, floor=0.0, spp=spp, size=size)
opn = lambda p: Image.open(p).convert("RGB")
sv = E["shift"] * np.array(E["nrm"])
T0, TS = Tr(0, 0, -FLOOR), Tr(sv[0], sv[1], -FLOOR)
only = os.environ.get("ONLY", "1234")
load = lego + trash
part = lego[: len(lego) * 3 // 4] + trash[: max(3, len(trash) * 2 // 3)]
k_ = dict(T=TS, extra=part)
gb, gw = G["brick"], G["wrapper"]
Mob, Mow = d.obj_matrix(gb), d.obj_matrix(gw)
files["wrap"], COL["wrap"], lc.ROUGH["wrap"] = os.path.join(TMP, f"{PRE}_wrap.ply"), COL["w_silver"], 0.12
_V, _F = crumple((35, 50, 20), 3)                                      # the held wrapper: same box, turned as b.obj_solids turns it
lc.write_flat(files["wrap"], _V, _F)
# 1 hero
if "1" in only:
    c1 = cam((46, 6, 38), (0.78, 0.26, 0.90), 1240)
    litter = [("b_red", Tr(196, 78, 0) @ Rz(25)), ("w_green", Tr(206, 6, 0) @ Rz(-30)), ("b_blue", Tr(150, 118, 0) @ Rz(70)), ("cap_o", Tr(190, -58, 0))]
    p1 = opn(shot("r1", robot(extra=load, lean=0.0) + litter, c1))
    dr = ImageDraw.Draw(p1)
    P = lambda x, y, z: px(c1, (x, y, z - FLOOR), (1040, 780))
    callout(dr, P(-20, 52, RIM - 6), (850, 60), "LEGO bin", 22)
    callout(dr, P(-20, -52, RIM - 6), (200, 60), "TRASH bin", 22)
    callout(dr, P(40, 0, ZPIV + FL - 2), (420, 14), "sorting flap", 18)
    p1.save(os.path.join(TMP, f"{PRE}_p1.png"))
# 2 pick
if "2" in only:
    pb = path_of(gb, OWN)
    ob = lambda fl: TS @ CL(fl) @ Mob
    gn = {}
    for n in d.CLAW_FIXED + d.CLAW_MOVING:
        gn[n] = "g_" + n
        files["g_" + n], COL["g_" + n] = files[n], COL[n]
    gi, S2, S3 = (0, 3, 6), (1040, 500), (520, 420)
    trail = [(gn[n], M) for i in gi for n, M in d.claw_items(TS, pb[i], False) if n in gn]
    c2 = cam((38, 30, 112), (0.95, -0.50, 0.55), 1330)
    big = opn(shot("r2a", robot(qs, pb[-1], ("brick", Mob), dock=False, **k_) + trail + [("brick", ob(pb[i])) for i in gi], c2, S2, tuple(gn.values())))
    dr = ImageDraw.Draw(big, "RGBA")
    dr.line([px(c2, mv(ob(p), np.array([[0, 0, 5]]))[0], S2) for p in path_of(gb, OWN, 60)], fill="#d0170fc0", width=4)
    label(dr, (190, 466), "4  brick over the LEGO bin, claw opens", 16)
    c3 = [cam((5, 0, 40), (-0.02, 0.0, 1.0), 1080), None, cam((85, 45, 100), (0.95, -0.55, 0.45), 1060)]
    q0 = pb[0]
    Mh = TS @ CL(q0)
    tg = mv(Mh, np.array([[-3, 0, -42.0]]))[0]
    ax = Mh[:3, 1]                                                     # look at the claw from the open side of its housing
    c3[1] = dict(cam=d.at(tuple(tg), -ax * 0.9 + np.array([0.25, 0.1, 0.22]), 330), target=tuple(tg), fov=24)
    see = [("s_" + n if n in ("cshin", "cap") else n, M) for n, M in d.claw_items(TS, q0, False, ("brick", Mob))]
    for n in ("cshin", "cap"):
        files["s_" + n], COL["s_" + n] = files[n], COL[n]
    f = [shot("r2b", robot(qs, WALK, dock=False, **k_) + [("brick", ob(q0))], c3[0], S3), shot("r2c", see, c3[1], S3, ("s_cshin", "s_cap")),
         shot("r2d", robot(qs, pb[6], ("brick", Mob), dock=False, **k_), c3[2], S3)]
    sm = [opn(p) for p in f]
    dr = ImageDraw.Draw(sm[0])
    for sy in (1, -1):
        old = [px(c3[0], (x, sy * y, RIM - FLOOR), S3) for x, y in mouth_pts(0.0)]
        for i in range(0, len(old), 12):
            dr.line(old[i:i + 7], fill="#d0170f", width=3)
    arrow(dr, [px(c3[0], (0, 0, RIM - FLOOR), S3), px(c3[0], (3 * sv[0], 3 * sv[1], RIM - FLOOR), S3)], 7)
    dr = ImageDraw.Draw(sm[1])
    callout(dr, px(c3[1], mv(Mh, np.array([[(d.XS0 + d.XS1) / 2 + 3, d.YB0, d.PZ]]))[0], S3), (150, 40), "gripper servo", 24)
    callout(dr, px(c3[1], mv(Mh, np.array([[-9.5, -d.JW, -62.0]]))[0], S3), (110, 250), "finger", 20)
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(big, (0, 0))
    for i, p in enumerate(sm):
        im.paste(p.resize((342, 276), Image.LANCZOS), (i * 349, 504))
    dr = ImageDraw.Draw(im)
    for i, txt in enumerate((f"1  body shifts {E['shift']} mm, feet stay", "2  servo in the claw shuts it", "3  leg lifts and folds back")):
        label(dr, (i * 349 + 171, 750), txt, 15)
    im.save(os.path.join(TMP, f"{PRE}_p2.png"))
# 3 sorting (top) and swap (bottom)
if "3" in only:
    SA, SW = (720, 660), (520, 420)
    u, nn = np.array([0, math.sin(math.radians(FLEAN)), math.cos(math.radians(FLEAN))]), None
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    cs = cam((6, -10, 112), (0.66, -0.10, 1.0), 640)
    P = lambda x, y, z: px(cs, (x + sv[0], y + sv[1], z - FLOOR), SA)
    few = [v for v in part if not (v[0] in PRETTY or "cap" in v[0])] + trash[:4]
    kk = dict(T=TS, extra=few, dock=False)
    ql, qf = tuple(gb["drop"][OWN]["q"]), tuple(gw["drop"][FAR]["q"])
    cl_, cf_ = gb["drop"][OWN]["centre"], gw["drop"][FAR]["centre"]
    a1 = opn(shot("r3a", robot(qs, ql + (gb["phi"] + 20,), lean=-FLEAN, **kk) + [("brick", Tr(0, 0, -9) @ TS @ CL(ql) @ Mob)], cs, SA))
    dr = ImageDraw.Draw(a1)
    arrow(dr, [P(cl_[0], cl_[1], cl_[2] - 14), P(cl_[0], cl_[1] + 2, 26)], 8)
    label(dr, (360, 12), "LEGO: flap leans right", 26)
    label(dr, (360, 616), "brick falls into the LEGO bin", 24)
    files["g_wrap"], COL["g_wrap"] = files["wrap"], COL["w_silver"]
    hs = [np.array(r[1]) for r in H["wrapper"]]
    a2 = opn(shot("r3b", robot(qs, qf + (gw["phi"] + 20,), lean=FLEAN, **kk) + [("wrap", TS @ hs[len(hs) // 2])], cs, SA))
    dr = ImageDraw.Draw(a2)
    s0, s1 = hs[len(hs) // 2][:3, 3], hs[-1][:3, 3]
    arrow(dr, [P(s0[0], s0[1], s0[2] + 16), P(s1[0], s1[1] - 4, s1[2] + 12), P(s1[0], s1[1] - 20, s1[2] - 14)], 8)
    label(dr, (360, 12), "Trash: flap leans left", 26)
    label(dr, (360, 616), "wrapper slides into the TRASH bin", 24)
    for i, p in enumerate((a1, a2)):
        im.paste(p.resize((517, 474), Image.LANCZOS), (i * 523, 0))
    dkp, ap = [tuple(p) for p in dk], S["approach"]
    idx = [i for i, x in enumerate(S["approach_dx"]) if x is not None]
    pick = min(idx, key=lambda i: abs(S["approach_dx"][i] - 16))
    wk = tuple(work[2])
    kw = dict(T=TS, extra=part)
    dd = np.array([XH - 67.35, WIDE, 0])
    cc_ = lambda t, v, dist: cam(tuple(np.array(t, float) + dd + [sv[0] + 14, sv[1] + 14, 0]), v, dist)
    w0 = mv(TS @ CL(wk) @ MT, np.array([[60.0, -20.0, 0.0]]))[0]
    scr = [("screw", Tr(w0[0] + x, w0[1] + y, 0) @ Rz(r)) for x, y, r in ((26, -22, 20), (34, -2, 80), (18, -36, 130), (44, -20, 50), (38, 18, 0), (50, 4, 100))]
    f = [shot("r3c", robot(qs, tuple(ap[pick]), **kw), cc_((112, 20, 38), (0.92, -0.50, 0.12), 430), SW), shot("r3d", robot(qs, dkp[14], tool=True, **kw), cc_((112, 20, 38), (0.92, -0.50, 0.12), 430), SW),
         shot("r3e", robot(qs, wk, tool=True, **kw) + scr, cc_((112, 58, 30), (0.86, -0.42, 0.50), 520), SW)]
    dr = ImageDraw.Draw(im)
    for i, p in enumerate(f):
        im.paste(opn(p).resize((342, 276), Image.LANCZOS), (i * 349, 504))
    label(dr, (520, 478), "Swap: a claw takes a tool from the nose dock", 16)
    for i, txt in enumerate(("1  open claw swings in", "2  shuts, pulls the tool down", "3  magnet bar picks up screws")):
        label(dr, (i * 349 + 171, 750), txt, 15)
    im.save(os.path.join(TMP, f"{PRE}_p3.png"))
# 4 pulled apart, and cut across
if "4" in only:
    SA, SB_ = (600, 780), (432, 780)
    H_ = Tr(XH, YH, 0) @ Rz(SPLAY)
    ap = [(n, T0) for n in ("tub", "rail_nose", "cap_r", "cover2", "board2", "parts2", "bin_r", "piv_r", "hand_r")] + [(n, T0 @ M) for n, M in trash]
    ap += [("cap_f", T0 @ Tr(6, 0, 46)), ("fservo", T0 @ Tr(6, 0, 18)), ("flap", T0 @ Tr(0, 0, 62))]
    ap += [(n, T0 @ Tr(0, 44, 0)) for n in ("board", "parts")] + [("cover", T0 @ Tr(0, 92, 0))]
    ap += [(n, T0 @ Tr(44, 0, -6) @ M) for n, M in tool_items() if n == "bar"] + [(n, T0 @ Tr(52, 0, -26) @ M) for n, M in tool_items() if n != "bar"]
    U = T0 @ Tr(0, 34, 128)
    ap += [("bin_l", U), ("piv_l", U), ("hand_l", U @ M_handle(90))] + [(n, U @ M) for n, M in lego]
    Pl = T0 @ Tr(50, -40, 0)
    Hr = FR_M @ H_
    ap += [(n, Pl @ Hr) for n in ("hip", "horn_hip")] + [("coxa", Pl @ Hr @ Tr(6, 0, 30))] + [(n, Pl @ Hr @ Tr(10, 0, 66)) for n in ("knee", "horn_knee")]
    Mt_ = Pl @ Hr @ Tr(46, 0, 34) @ d.M_thigh(A0)
    ap += [("link", Mt_), ("foot", Mt_ @ Tr(0, 0, 38)), ("horn_foot", Mt_ @ Tr(0, 0, 38))]
    Mc = Pl @ Hr @ Tr(66, 0, 2) @ d.M_shin(A0, PSI0)
    ap += [(n, Mc) for n in ("cshin", "shoe")] + [(n, Mc @ Tr(0, -30, 0)) for n in ("micro",)] + [(n, Mc @ Tr(0, -46, 0)) for n in ("cap",)] + [(n, Mc @ Tr(-26, 0, 0)) for n in ("finger", "fpad")]
    ca = cam((56, -16, 84), (0.86, 0.50, 0.52), 1330)
    pa = opn(shot("r4a", ap, ca, SA))
    dr = ImageDraw.Draw(pa)
    Q = lambda M, p: px(ca, mv(M, np.array([p], float))[0], SA)
    callout(dr, Q(U, (0, HYC, RIM - 6)), (470, 30), "LEGO bin lifts out", 15)
    callout(dr, Q(T0, (-40, -50, RIM)), (110, 180), "trash bin", 15)
    callout(dr, Q(T0 @ Tr(0, 0, 62), (40, 0, ZPIV + 20)), (110, 240), "flap", 15)
    callout(dr, Q(T0 @ Tr(6, 0, 18), (90, 0, ZPIV)), (110, 300), "flap servo", 15)
    callout(dr, Q(Mc @ Tr(0, -30, 0), (0, -10, d.PZ)), (110, 720), "gripper servo", 15)
    callout(dr, Q(T0 @ Tr(0, 44, 0), (0, YB1, 20)), (400, 650), "board on edge", 15)
    callout(dr, Q(T0 @ Tr(44, 0, -6), (130, 0, 0)), (330, 720), "tool dock", 15)
    XC = 34.0
    def cut(n, M=I4):
        w = tf(s[n], M).intersect(box(-300, XC, -300, 300, -200, 300))
        b.reg(files, info, pts, "cut_" + n, w)
        COL["cut_" + n] = COL[n]
        return ("cut_" + n, T0)
    keep = [(n, T0 @ M) for n, M in load if (M @ np.array([0, 0, 0, 1.0]))[0] < XC - (18 if "b_" in n else 26)]
    ct = [cut(n) for n in ("tub", "cover", "cover2", "bin_l", "bin_r", "hand_l", "hand_r", "parts", "parts2", "board", "board2")] + [cut("flap", M_flap(FLEAN)), ("cap_r", T0)] + keep
    ct += d.stock_items(T0 @ RL_M, WALK[:3]) + d.stock_items(T0 @ RR_M, WALK[:3])
    cb = cam((XC, 0, 66), (0.92, 0.0, 0.40), 440)
    pb_ = opn(shot("r4b", ct, cb, SB_))
    dr = ImageDraw.Draw(pb_)
    P = lambda y, z: px(cb, (XC, y, z - FLOOR), SB_)
    label(dr, (216, 14), "cut across the bins", 17)
    callout(dr, P(18, ZPIV + 18), (216, 120), "flap: 40 deg slide", 15)
    callout(dr, P(35, RIM - 30), (340, 190), "LEGO", 18)
    callout(dr, P(-35, RIM - 30), (90, 190), "TRASH", 18)
    callout(dr, P(YB0 + 0.8, 10), (350, 600), "board on edge", 14)
    callout(dr, P(-YB0 - 0.8, 10), (84, 600), "board on edge", 14)
    label(dr, (216, 700), f"{RIM - ZB - WT:.0f} mm deep, {ml:.0f} ml each", 16)
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(pa, (0, 0)); im.paste(pb_, (608, 0))
    im.save(os.path.join(TMP, f"{PRE}_p4.png"))
P4 = [os.path.join(TMP, f"{PRE}_p{i}.png") for i in (1, 2, 3, 4)]
if all(os.path.exists(p) for p in P4):
    lst = lambda k: ", ".join(NAME.get(o, o) for o in OBJ if ok[k][o]) or "nothing"
    bad = lambda k: "; NOT " + ", ".join(NAME.get(o, o) for o in OBJ if not ok[k][o]) if not all(ok[k].values()) else ""
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Two bins, LEGO left and trash right, and a flap that sorts each drop",
             [f"Two lift-out bins, {ml:.0f} ml each, {RIM-ZB-WT:.0f} mm deep; {bn['bricks']} LEGO 2x4 by the volume rule. Rim level with the hips, {rim:.0f} mm up. {M1/1000:.2f} kg, 15 servos, {gp:.0f} g printed, 28 mm wider than stock.",
              f"Left claw into its own bin: {lst(OWN)}{bad(OWN)}. Over the flap into the other bin: {lst(FAR)}{bad(FAR)}. Right claw: mirror image.",
              f"Body shifts {E['shift']} mm, margin {min(mp, mt):.0f} mm on three feet. Tool swap by the claw itself: {'clear in geometry' if swok else 'only partly'}. How things tumble off the flap is not simulated. Servo holes assumed, leads not drawn."],
             [(P4[0], f"Hero: {len(lego)} bricks in one bin, {len(trash)} pieces of trash in the other\nClaw legs in front; magnet bar and brush bar docked under the nose"),
              (P4[1], "Pick: floor to bin with the front left claw\n2: housing see-through, the blue servo inside turns the finger. Dashed: before the shift (arrow 3x)"),
              (P4[2], "Sort and swap: the same claw fills either bin\nIt always lets go on its own side; the flap decides. Tool: magnet bar out of its socket"),
              (P4[3], "Pulled apart, and cut open across the bins\nEach bin lifts out by its own handle, with the flap upright")],
             [("chassis", COL["tub"]), ("LEGO bin", COL["bin_l"]), ("trash bin", COL["bin_r"]), ("flap", FLAPC), ("small servos", SERVO), ("boards", COL["board"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]),
              ("finger", COL["finger"]), ("rubber", COL["shoe"]), ("tool dock", COL["bar"]), ("tools", SKY), ("leg servos", COL["hip"])], cols=2)
    im = Image.open(os.path.join(HERE, f"{SLUG}.png"))
    im.resize((1100, round(im.height * 1100 / im.width)), Image.LANCZOS).save(os.path.join(TMP, "small.png"))
    print("sheet written")
