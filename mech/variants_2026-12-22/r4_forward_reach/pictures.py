# Pictures and sheet of r4_forward_reach; run by report.py (shares its names). ONLY=<digits> renders some panels again.
from PIL import Image, ImageDraw
import r4_boards_on_edge as rb       # its brick dropping
os.makedirs(os.path.join(HERE, "step"), exist_ok=True)
for n in ("tub", "campod", "cap_f", "cap_r", "cover", "cover2", "basket", "handle", "cshin", "cap", "finger", "coxa", "link", "link_f", "shin", "rake", "wand", "pads", "shoe", "fpad", "spad"):
    cq.exporters.export(s[n], os.path.join(HERE, "step", f"{SLUG}_{n}.step"))
at = d.at
lc.ROUGH.update({n: 0.16 for n in CK + ("brick", "small brick", "o_cap")}, basket=0.3, handle=0.3, cover=0.3, cover2=0.3, rake=0.25, wand=0.25, campod=0.2, camera=0.08, ball=0.6, bag=0.2, pads=0.5)
BR = [np.array(m) for m in cached("pack", lambda: rb.pack(60))]
def in_notch(M):
    P = mv(M, pts["b_red"])
    return P[:, 1].min() < -NOTCH[2] + 2 and P[:, 0].max() > NOTCH[0] - 3 and P[:, 0].min() < NOTCH[1] + 3
BR = [M for M in BR if not in_notch(M)]
nh = min(bn["bricks"], len(BR))
load = [(CK[i % 3], M) for i, M in enumerate(BR[:nh])]
half = load[: nh * 2 // 3]
def cam(t, v, dist, fov=24): return dict(cam=at(t, v, dist), target=t, fov=fov)
def px(c_, p, size):
    o, t = np.array(c_["cam"], float), np.array(c_["target"], float)
    f = (t - o) / np.linalg.norm(t - o)
    r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r)
    u, v = np.cross(r, f), np.asarray(p, float) - o
    k = size[0] / 2 / math.tan(math.radians(c_["fov"] / 2))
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
shot = lambda n, it, c_, size=(1040, 780), ghost=(), extra=None: lc.shot(f"{PRE}_{n}.png", files, it, **c_, colours=COL, ghost=ghost, floor=0.0, spp=spp, size=size, extra=extra)
rgb = lambda p: Image.open(p).convert("RGB")
out_ = lambda i: os.path.join(TMP, f"{PRE}_r{i}.png")
sv = E["shift"] * np.array(E["nrm"])
T0, TS, TZ = Tr(0, 0, -FLOOR), Tr(sv[0], sv[1], -WORK), Tr(0, 0, -SIT)
only = os.environ.get("ONLY", "123456")
litter = [("b_yellow", Tr(236, 36, 0) @ Rz(25)), ("b_blue", Tr(250, -30, 0) @ Rz(-50)), ("small brick", Tr(292, 14, 0) @ Rz(10)), ("b_red", Tr(274, 78, 0) @ Rz(80)), ("o_cap", Tr(226, -78, 0))]
gb = G["brick"]
Mob, pb = d.obj_matrix(gb), path_of(gb)
use_ = (TH_USE, UA, UP, PHG)
if "1" in only:
    im = rgb(shot("r1", robot(dict(qs, FL=use_), tool="rake", docked=(None, "wand"), P=TS, load=load) + litter, cam((92, 2, 40), (0.86, 0.40, 0.66), 1180)))
    im.save(out_(1))
if "2" in only:
    S2, S3 = (1040, 500), (520, 420)
    gn = {}
    for n in d.CLAW_FIXED + d.CLAW_MOVING:
        gn[n] = "g_" + n
        files["g_" + n], COL["g_" + n] = files[n], COL[n]
    ob = lambda fl, T_: T_ @ H_F @ Rz(fl[0]) @ d.M_shin(fl[1], fl[2]) @ Mob
    gi = (0, 3, 6)
    trail = [(gn[n], M) for i in gi for n, M in d.claw_items(TS, pb[i], False) if n in gn] + [("brick", ob(pb[i], TS)) for i in gi]
    c2 = cam((72, -4, 84), (0.42, 0.80, 0.74), 1300)
    big = rgb(shot("r2a", robot(dict(qs, FL=pb[-1]), ("brick", Mob), P=TS, load=half) + trail, c2, S2, tuple(gn.values())))
    dr = ImageDraw.Draw(big, "RGBA")
    ts_ = np.linspace(0, 1, 60)
    qa, qe = np.array(pb[0]), np.array(pb[-1])
    dr.line([px(c2, mv(ob(tuple(qa + (qe - qa) * t), TS), np.array([[0, 0, 5.0]]))[0], S2) for t in ts_], fill="#d0170fc0", width=4)
    label(dr, (760, 466), "4  brick over the middle of the basket, claw opens")
    c3 = [cam((52, 0, 40), (-0.02, 0.0, 1.0), 1020), cam((168, 14, 38), (0.75, 0.62, 0.36), 480), cam((110, 20, 85), (0.75, 0.75, 0.38), 1050)]
    f1 = robot(qs, P=TS, load=half) + [("brick", ob(pb[0], TS))]
    small = [rgb(shot("r2" + "bcd"[i], f, c3[i], S3)) for i, f in enumerate((f1, robot(dict(qs, FL=pb[0]), ("brick", Mob), P=TS, load=half), robot(dict(qs, FL=pb[5]), ("brick", Mob), P=TS, load=half)))]
    dr = ImageDraw.Draw(small[0], "RGBA")
    old = [px(c3[0], (x, y, RIM - WORK), S3) for x, y in g0.poly_in(0.0)]
    for i in range(0, len(old), 8):
        dr.line(old[i:i + 5], fill="#d0170f", width=4)
    A_, B_ = np.array(px(c3[0], (0, 0, RIM - WORK), S3)), np.array(px(c3[0], (3 * sv[0], 3 * sv[1], RIM - WORK), S3))
    u = (B_ - A_) / np.linalg.norm(B_ - A_); v = np.array([-u[1], u[0]])
    dr.line([tuple(A_), tuple(B_ - 14 * u)], fill="#d0170f", width=7)
    dr.polygon([tuple(B_), tuple(B_ - 20 * u + 12 * v), tuple(B_ - 20 * u - 12 * v)], fill="#d0170f")
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(big, (0, 0))
    for i, p in enumerate(small):
        im.paste(p.resize((342, 276), Image.LANCZOS), (i * 349, 504))
    dr = ImageDraw.Draw(im, "RGBA")
    for i, txt in enumerate((f"1  body shifts {E['shift']} mm, feet stay", "2  claw shuts on the brick", "3  leg lifts and folds back")):
        label(dr, (i * 349 + 171, 750), txt, 15)
    im.save(out_(2))
if "3" in only:
    SZ = (520, 390)
    cs, cf = cam((40, 34, 112), (0.12, 0.80, 0.72), 620), cam((130, 20, 50), (0.75, 0.70, 0.46), 960)
    k = dict(P=TS, load=half)
    M_ = TS @ leg_mats(*use_)["shin"]
    tip = mv(M_, np.array([[-11.0, -9.0, -TIB - 20.0]]))[0]
    frames = [(robot(dict(qs, FL=(OUT + 4,) + OFF_ + (PHG + 14,)), **k), cs, "1  open claw reaches back to the parked rake"),
              (robot(dict(qs, FL=(THD, AD, PSID, PHG)), tool="rake", docked=(None, "wand"), **k), cs, f"2  hip turns {OUT-THD:.0f} deg in, claw shuts on the handle"),
              (robot(dict(qs, FL=(OUT, AD, PSID, PHG)), tool="rake", docked=(None, "wand"), **k), cs, "3  same hip turns back: rake slides out"),
              (robot(dict(qs, FL=use_), tool="rake", docked=(None, "wand"), **k) + [("b_blue", Tr(tip[0] + 2, tip[1] - 34, 0) @ Rz(100)), ("b_red", Tr(tip[0] - 26, tip[1] + 6, 0) @ Rz(20))], cf, "4  rake down in front of the camera")]
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    for i, (it, c_, txt) in enumerate(frames):
        p = rgb(shot(f"r3{i}", it, c_, SZ))
        dr = ImageDraw.Draw(p, "RGBA")
        if i == 2:
            arc = [px(c_, mv(TS, np.array([[XHF - RC * math.cos(math.radians(t)), YH - RC * math.sin(math.radians(t)), ZC_ + 8]]))[0], SZ) for t in np.linspace(OUT, THD - 14, 20)]
            dr.line(arc, fill="#d0170f", width=4)
            q0, q1 = np.array(arc[0]), np.array(arc[1]); u = (q0 - q1) / np.linalg.norm(q0 - q1); v = np.array([-u[1], u[0]])
            dr.polygon([tuple(q0 + 14 * u), tuple(q0 + 9 * v), tuple(q0 - 9 * v)], fill="#d0170f")
        label(dr, (260, 362), txt, 15)
        im.paste(p.resize((517, 387), Image.LANCZOS), ((i % 2) * 523, (i // 2) * 393))
    im.save(out_(3))
if "4" in only:
    ap = [(n, T0) for n in ("tub", "rail_nose", "cap_r", "cover2", "board2", "parts2", "pads")] + [("cap_f", T0 @ Tr(0, 0, 26))] + [(n, T0 @ Tr(42, 0, 0)) for n in ("campod",)] + [("camera", T0 @ Tr(58, 0, 0))]
    ap += [(n, T0 @ Tr(0, 50, 0)) for n in ("board", "parts")] + [("cover", T0 @ Tr(0, 100, 0)), ("rake", T0 @ Tr(-10, 100, 45) @ M_DOCK), ("wand", T0 @ Tr(0, 0, 40) @ FR_M @ M_DOCK)]
    U_ = T0 @ Tr(0, 0, 100)
    ap += [("basket", U_), ("pivots", U_), ("handle", U_ @ b.M_handle(90))] + [(n, U_ @ M) for n, M in load]
    Pl = T0 @ Tr(90, -70, 0) @ FR_M @ H_F @ Rz(20)                          # front right leg pulled off
    ap += [(n, Pl @ Rz(-20)) for n in ("hip", "horn_hip")] + [("coxa", Pl @ Tr(4, 0, 30))] + [(n, Pl @ Tr(8, 0, 66)) for n in ("knee", "horn_knee")]
    Mt = Pl @ Tr(48, 0, 26) @ d.M_thigh(AF)
    ap += [("link_f", Mt), ("foot_f", Mt @ Tr(0, 0, 38)), ("horn_foot_f", Mt @ Tr(0, 0, 38))]
    Mc = Pl @ Tr(84, 0, 6) @ d.M_shin(AF, AF + 90)
    ap += [(n, Mc) for n in ("cshin", "shoe", "spad")] + [("cap", Mc @ Tr(0, -22, 0)), ("micro", Mc @ Tr(0, -48, 0))] + [(n, Mc @ Tr(-26, 0, 0)) for n in ("finger", "fpad")]
    ca = cam((112, -52, 78), (0.78, 0.62, 0.50), 1560)
    im = rgb(shot("r4", ap, ca))
    dr = ImageDraw.Draw(im, "RGBA")
    for p, xy, txt in (((0, 50, 190), (330, 40), "basket lifts out by hand"), ((-30, 88, 50), (860, 650), "board on edge, in the side pod"), ((10, 152, 60), (880, 250), "cover with the rake's dock"), ((132, 0, 42), (560, 735), "camera housing on the nose rail"),
                       (tuple(mv(Mc, np.array([[0, 0, EXT - 12]]))[0]), (150, 260), "front shin, 25 mm longer"), (tuple(mv(Pl @ Rz(-20), np.array([[-20, 0, 16]]))[0]), (300, 690), "hip servo, lies along the body")):
        callout(dr, px(ca, p, (1040, 780)), xy, txt, 16)
    im.save(out_(4))
bl = next(r["g"] for r in U["ball"][::-1] if r["g"] and not r["g"]["hits"])
bl0 = U["ball"][0]["g"]
qof = lambda g, a=0.0, ph=0.0: (g["th"] + a, g["al"], g["ps"], ph)
UPB = bl["lift"]
if "5" in only:
    c5 = cam((96, 0, 52), (0.86, 0.50, 0.42), 1010)
    big = rgb(shot("r5a", robot(dict(qsit, FL=qof(bl), FR=qof(bl)), P=TZ, load=load) + [("ball", TZ @ Tr(bl["xb"], 0, bl["zb"]))], c5, (1040, 440)))
    dr = ImageDraw.Draw(big, "RGBA")
    label(dr, (520, 408), f"Sitting on its belly pads, both arms lift a 65 mm ball {UPB:.0f} mm")
    # plan of the shared floor
    PW_, PH_, k = 1040, 334, 1.02
    x0, y0 = -120.0, 163.0
    toP = lambda x, y: ((x - x0) * k + 10, PH_ / 2 - y * k)
    def plan_(rr, title, t0):
        W_ = 344
        q = Image.new("RGB", (W_ * 2, PH_ * 2), "#fbfaf7")
        yy, xx = np.mgrid[0:PH_ * 2, 0:W_ * 2]
        sc_ = 1.0
        Xw, Yw = 30 + (PH_ * 2 - 20 - yy) / 2 / sc_, (W_ - xx) / 2 / sc_
        def one(Y):
            r_, t_ = np.hypot(Xw - XHF, Y - YH), np.degrees(np.arctan2(Y - YH, Xw - XHF))
            return (r_ >= rr[0]) & (r_ <= rr[1]) & (t_ >= t0) & (t_ <= H1)
        L_, R_ = one(Yw), one(-Yw)
        a = np.asarray(q).copy()
        fovm = (np.abs(Yw) <= math.tan(math.radians(HFOV / 2)) * (Xw - LENS[0])) & (Xw - LENS[0] >= near["work"])
        a[fovm] = (252, 240, 200)
        for m, c_ in ((L_ ^ R_, (205, 190, 232)), (L_ & R_, (132, 86, 200)), (L_ & R_ & fovm, (60, 150, 70))):
            a[m] = c_
        q = Image.fromarray(a.astype("uint8"))
        dq = ImageDraw.Draw(q)
        P_ = lambda x, y: (W_ - 2 * y * sc_, PH_ * 2 - 20 - 2 * (x - 30) * sc_)
        dq.polygon([P_(20, 57), P_(77, 57), P_(77, 15), P_(78, 15), P_(78, -15), P_(77, -15), P_(77, -57), P_(20, -57)], fill="#cfcac0", outline="#555")
        for sy in (1, -1):
            x_, y_ = P_(XHF, sy * YH)
            dq.ellipse((x_ - 22, y_ - 22, x_ + 22, y_ + 22), fill="#e8871e")
        x_, y_ = P_(LENS[0] - 7, 0)
        dq.rectangle((x_ - 28, y_ - 14, x_ + 28, y_ + 14), fill="#f2b632")
        for i in (1, -1):
            dq.line([P_(LENS[0], 0), P_(LENS[0] + 220, i * 220 * math.tan(math.radians(HFOV / 2)))], fill="#b08a10", width=3)
        q = q.resize((W_, PH_), Image.LANCZOS)
        dq = ImageDraw.Draw(q, "RGBA")
        for i, tx in enumerate(title):
            label(dq, (W_ / 2, 8 + 25 * i), tx, 14)
        return q
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    im.paste(big, (0, 0))
    for i, (e_, t0, tt) in enumerate((("stock_work", -6.0, ["Stock hips and legs", f"both claws reach {AREA['stock_work_stockhip'][1]:.0f} cm2"]), ("stock_work", H0, ["Hips turned forward, stock legs", f"both reach {AREA['stock_work'][1]:.0f} cm2"]),
                                      ("work", H0, ["This design, body lowered to work", f"both reach {AREA['work'][1]:.0f} cm2, {seen['work']:.0f}% in the picture"]))):
        im.paste(plan_(RC_[e_], tt, t0), (i * 348, 446))
    im.save(out_(5))
if "6" in only:
    SZ = (520, 390)
    def eye(n, it, zf, txt):
        l_ = np.array([LENS[0], 0, LENS[2] - zf])
        fill = {"fill": {"type": "rectangle", "to_world": lc.T().look_at(origin=[60.0, 0.0, 420.0], target=[230.0, 0.0, 0.0], up=[0, 1, 0]) @ lc.T().scale([120, 120, 1]), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [2.4, 2.4, 2.4]}}},
                "key": {"type": "rectangle", "to_world": lc.T().look_at(origin=[420.0, -260.0, 520.0], target=[220.0, 0.0, 0.0], up=[0, 0, 1]) @ lc.T().scale([200, 200, 1]), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.2, 4.1, 3.9]}}}}
        p = rgb(shot(n, it, dict(cam=tuple(map(float, l_)), target=(float(l_[0] + 100), 0.0, float(l_[2])), fov=HFOV), (520, int(520 * math.tan(math.radians(VFOV / 2)) / math.tan(math.radians(HFOV / 2)))), extra=fill)).resize(SZ, Image.LANCZOS)
        label(ImageDraw.Draw(p, "RGBA"), (260, 362), txt, 14)
        return p
    no = [x for x in BODY if x not in ("campod", "camera")]
    def rob(q, P, **k):
        return [x for x in robot(q, P=P, **k) if x[0] not in ("campod", "camera")]
    op = lambda q, a: q[:3] + (min(q[3] + a, phmax),)
    psi_ = path_of(gb, True)
    bM = lambda q, P: P @ H_F @ Rz(q[0]) @ d.M_shin(q[1], q[2]) @ Mob
    far = [("b_yellow", Tr(330, 60, 0) @ Rz(30)), ("b_blue", Tr(380, -70, 0) @ Rz(-20)), ("o_cap", Tr(420, 10, 0))]
    TW = Tr(0, 0, -WORK)
    F = [eye("r60", rob(dict(FL=WALKF), T0) + far + litter[:2], FLOOR, "Standing, walking: both claws outside the picture"),
         eye("r61", rob(dict(stance((0, 0), WORK)[0], FL=op(pb[0], 20)), TW) + far + [("brick", bM(pb[0], TW))], WORK, f"Lowered to work: open claw over a brick"),
         eye("r62", rob(dict(qsit, FL=op(psi_[0], 20), FR=(20.0,) + tuple(psi_[0][1:3]) + (gb["phi"] + 20,)), TZ) + far + [("brick", bM(psi_[0], TZ))], SIT, f"Sitting, lens {CAMZ-SIT:.0f} mm up: claw over a brick"),
         eye("r63", rob(dict(qsit, FL=qof(bl0), FR=qof(bl0)), TZ) + far + [("ball", TZ @ Tr(bl0["xb"], 0, bl0["zb"]))], SIT, "Sitting: both claws on the 65 mm ball")]
    im = Image.new("RGB", (1040, 780), "#f6f4f0")
    for i, p in enumerate(F):
        im.paste(p.resize((517, 387), Image.LANCZOS), ((i % 2) * 523, (i // 2) * 393))
    im.save(out_(6))
if all(os.path.exists(out_(i)) for i in range(1, 7)):
    yes, no_ = [NAME.get(o, o) for o in OBJ if okst[o]], [NAME.get(o, o) for o in OBJ if not okst[o]]
    lc.sheet(os.path.join(HERE, f"{SLUG}.png"), "Forward reach: two claws that meet in front of a low, level nose camera",
             [f"Front hips turned forward, front shins +25, thighs +14 mm: both claws reach the same {AREA['work'][1]:.0f} cm2 of floor ({AREA['stock_work_stockhip'][1]:.0f} with stock legs), {seen['work']:.0f}% of it in the picture with the body lowered. Both arms free only when it SITS.",
              f"Pick to basket on three feet {'checked' if yes else 'FAILED'}: {', '.join(yes)}{'; NOT: ' + ', '.join(no_) if no_ else ''}. Body shifts {E['shift']} mm, margin {min(allm):.0f} mm. Basket {ml:.0f} ml, {bn['bricks']} bricks by the volume rule. Each claw takes its own tool by itself{'' if swok else ': FAILED'}.",
              f"Price: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} mm on the floor (stock 279 x 229), front knee load x{tq(KG, rf)/3.0:.1f}, {M0/1000:.2f} kg, 14 servos. A ball lifted by both claws cannot be put in the basket. Camera, screw holes assumed; leads not drawn."],
             [(out_(1), f"Hero: {nh} bricks in the basket, left claw raking in front of the camera\nMagnet wand parked in the right dock"),
              (out_(2), "Pick: floor to basket with the front left claw\nSee-through: the claw earlier on its way. Dashed: the mouth before the shift (arrow drawn 3x)"),
              (out_(3), "Swap: the claw takes the rake by itself\nOnly the hip turns while the tongue is in the slot; putting it back is the reverse"),
              (out_(4), "Pulled apart: chassis, boards, basket, docks with tools, camera, one front leg\nThe front hip servo lies along the body, so the leg swings to both sides of straight ahead"),
              (out_(5), "Two claws on one object too big for one, and the floor they share, from above\nGreen: both reach it and the camera sees it. Purple: both reach it, not in the picture. Pale: one claw only"),
              (out_(6), "What the nose camera sees, level, 66 x 52 deg\nSitting puts the lens low: near objects fill the picture and hide what is behind them")],
             [("chassis", COL["tub"]), ("covers, docks", COL["cover"]), ("basket", COL["basket"]), ("boards", COL["board"]), ("camera, rails", COL["campod"]), ("hip bracket", COL["coxa"]), ("thigh", COL["link"]), ("shin / claw", COL["cshin"]),
              ("finger", COL["finger"]), ("micro servo", COL["micro"]), ("rubber", COL["shoe"]), ("tools", COL["rake"]), ("leg servos", COL["hip"]), ("LEGO", COL["b_red"])], cols=2)
    im = Image.open(os.path.join(HERE, f"{SLUG}.png"))
    im.resize((1100, round(im.height * 1100 / im.width)), Image.LANCZOS).save(os.path.join(TMP, "small.png"))
    print("sheet written")
