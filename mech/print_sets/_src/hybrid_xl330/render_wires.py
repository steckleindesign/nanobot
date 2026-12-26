"""Wiring pictures: printed parts ghosted, X330 servos blue, headers white, cables coloured, labels. arg: robot | leg | board | under"""
import sys, os, tempfile, numpy as np, mitsuba as mi; mi.set_variant("scalar_rgb")
from wires import *; from sreach import _O; from reach import mesh, W0, ids
from PIL import Image, ImageDraw, ImageFont
V_ = sys.argv[1]; ST = (45, -32.3, 57.7); st = lambda n: tm(cq.importers.importStep(str(_O / (n + ".step"))), .1)
VIEW = dict(robot=((330, -190, 470), (6, -4, 0), 39, 1600, 1150), leg=((255, -95, 150), (88, 62, 14), 36, 1400, 1050), board=((-34, -1, 330), (-30, 0, 10), 27.5, 1300, 1050), under=((250, 30, -190), (72, 40, 12), 24, 1300, 950))
org, tgt, fov, WD, HT_ = VIEW[V_]; GH = dict(robot=.20, leg=.24, board=.35, under=.22)[V_]
it = []                                              # (mesh, colour, opacity)
CL, TR_, DK, SV = (.62, .22, .11), (.85, .62, .36), (.10, .10, .11), (.03, .13, .50)
it.append((st("pan"), CL, GH if V_ != "board" else 1))
if V_ != "board": it.append((st("drawer"), CL, .12))
if V_ in ("leg", "under"): it += [(st("lid"), CL, .16), (st("tray"), TR_, .10)]
if V_ != "under":
    for j in range(14):
        if NAMES[ids[j]] in ("cam_tool", "lens", "rim"): it.append((mesh(j, W0[j]), DK, 1))
LAB = {}
for leg in range(4):
    if V_ in ("leg", "under") and leg != 0: continue
    fr = frames(leg, *ST); my = np.diag([1, -1 if leg in (1, 2) else 1, 1, 1.]); H = T((1,1,-1,-1)[leg]*HX, (1,-1,1,-1)[leg]*HY, HB) @ RZ((0,0,180,180)[leg])
    for n, (f, m) in K.PARTS.items():
        if (leg < 2 and n in ("shin", "boot")) or (leg > 1 and n in CLAW): continue
        m = m.copy()
        if n in CLAW: m.apply_transform(np.diag([1, 1, -1, 1.]))
        if n in ("finger", "fpad"): m.apply_transform(openby(24, -1))
        m.apply_transform((H if f == "fixed" else fr[f]) @ my)
        c, o = (SV, 1) if n in ("hip", "knee", "foot") else ((.28, .06, .42), 1) if n == "micro" else ((.6, .6, .62), 1) if n.startswith("horn") else (DK, GH + .1) if n in ("shoe", "fpad", "boot") else (CL, GH)
        it.append((m, c, o))
        if n in ("hip", "knee", "foot", "micro"): LAB[(leg, n)] = m.bounds.mean(0)
    for m in headers(leg, ST): it.append((m, (.93, .93, .90), 1))
    for n, (k, p) in leg_wires(leg, ST).items():
        it.append((tube(smooth(p), 1.35 if k != "claw" else 1.1), COLOR[k], 1)); LAB[(leg, "w_" + n)] = smooth(p)
        ends = {"hip": [-1], "knee": [0, -1], "foot": [0, -1], "trunk": [0], "claw": [0]}[n]
        for e in ends:                               # plugs
            q = np.array(p[e], float); m = trimesh.creation.icosphere(2, 2.3); m.apply_translation(q); it.append((m, COLOR[k], 1))
if V_ != "under":
    it.append((cbox((-33.5, 0, 6.8), (56, 72, 1.6)), (.02, .16, .06), 1))                        # the real board: every part over 1 mm from hardware/rev_f/heights.json
    WH, GR, MT, BK, OR_ = (.93, .93, .90), (.30, .30, .32), (.62, .62, .65), (.04, .04, .04), (.85, .6, .05)
    for n, (x, y, a, b, h, sd) in PARTS_B.items():
        if sd != "T" or h < 1.0: continue
        col = OR_ if n == "J1" else MT if n in ("J2", "J3") or n[0] == "C" and h > 5 else WH if n in ("J11", "J12", "J13", "J14", "J24", "J25", "J41", "J42") else BK if n[0] in "JU" else GR if n[0] == "L" else (.45, .33, .22)
        if n == "J31" and V_ == "board": col = BK
        it.append((cbox((x, y, 7.6 + h/2), (a, b, h)), col, 1))
    for n in ("J11", "J12", "J13", "J14"): x, y = CONN[n]; it.append((cbox((x, np.sign(y)*42.5, 10.3), (7.6, 13, 5.4)), WH, 1))      # EH plugs, pushed in from the side
    for n in ("J21", "J22"): x, y = CONN[n]; it.append((cbox((x, y, 17.5), (2.8, 7.9, 14)), BK, 1))                               # claw servo plugs
    PO = .30 if V_ == "board" else 1                                                                                           # Pi Zero 2 W, face down on its socket and two standoffs
    it.append((cbox((-20.1, 0, 19.35), (30, 65, 1.5)), (.02, .30, .12), PO)); it.append((cbox((-8.6, 0, 17.35), (5.1, 51, 2.5)), BK, PO)); it.append((cbox((-22, -20.1, 17.6), (12, 12, 2)), BK, PO))
    it.append((cbox((-20.1, 30, 17.9), (17, 5, 1.4)), WH, PO))                                                                # its camera connector, robot's left
    for y in (29.0, -29.0): it.append((trimesh.creation.cylinder(2.5, 11.0, transform=T(-31.63, y, 13.1)), MT, PO))
    if V_ != "board": it.append((ribbon(), COLOR["ribbon"], 1))
    for n, (k, p) in fixed_wires().items(): it.append((tube(smooth(p), 2.0), COLOR[k], 1))
td = tempfile.mkdtemp(); TF = mi.ScalarTransform4f(); up = [0, 0, 1] if V_ != "board" else [1, 0, 0]
sc = {"type": "scene", "integrator": {"type": "path", "max_depth": 14, "rr_depth": 14}, "e": {"type": "constant", "radiance": {"type": "rgb", "value": [.95, .95, .95]}},
      "k": {"type": "rectangle", "to_world": TF.look_at(origin=[260, -260, 640 if V_ != "under" else -640], target=[0, 0, 0], up=[0, 1, 0]).scale(150), "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4, 4, 3.9]}}},
      "s": {"type": "perspective", "fov": fov, "fov_axis": "x", "to_world": TF.look_at(origin=list(org), target=list(tgt), up=up), "film": {"type": "hdrfilm", "width": WD, "height": HT_}, "sampler": {"type": "independent", "sample_count": 48}}}
for i, (m, c, o) in enumerate(it):
    m = trimesh.Trimesh(m.triangles.reshape(-1, 3), np.arange(len(m.faces)*3).reshape(-1, 3), process=False); f = f"{td}/{i}.ply"; m.export(f)
    b = {"type": "twosided", "x": {"type": "diffuse", "reflectance": {"type": "rgb", "value": list(map(float, c))}}}
    if o < 1: b = {"type": "mask", "opacity": float(o), "n": b}
    sc[f"m{i}"] = {"type": "ply", "filename": f, "face_normals": True, "b": b}
png = f"{os.environ['OUTDIR']}/w_{V_}.png"; rawp = png.replace("/w_", "/raw_")
if not (os.environ.get("LABELS_ONLY") and os.path.exists(rawp)): mi.util.write_bitmap(rawp, mi.render(mi.load_dict(sc)), write_async=False)
im = Image.open(rawp).convert("RGB"); d = ImageDraw.Draw(im); F = ImageFont.load_default(22)
z = np.array(tgt, float) - org; z /= np.linalg.norm(z); x_ = np.cross(z, up); x_ /= np.linalg.norm(x_); y_ = np.cross(x_, z); fl = WD/2/np.tan(np.radians(fov/2))
def px(p): v = np.array(p, float) - org; return WD/2 + fl*(v@x_)/(v@z), HT_/2 - fl*(v@y_)/(v@z)
def lab(p, txt, dx, dy, col=(20, 20, 20)):
    a = px(p); w = d.textlength(txt, F) if "\n" not in txt else max(d.textlength(t, F) for t in txt.split("\n")); h = 27*(txt.count("\n")+1); cx = min(max(a[0]+dx, w/2+8), WD-w/2-8); cy = min(max(a[1]+dy, h/2+6), HT_-h/2-6)
    d.line([a, (cx, cy)], fill=col, width=3); d.ellipse([a[0]-5, a[1]-5, a[0]+5, a[1]+5], fill=col); d.rectangle([cx-w/2-7, cy-h/2-3, cx+w/2+7, cy+h/2+3], fill="white", outline=col, width=2); d.multiline_text((cx-w/2, cy-h/2), txt, fill=col, font=F, spacing=5)
C8 = {k: tuple(int(255*min(1, v)**(1/2.2)*.72) for v in c) for k, c in COLOR.items()}; W = lambda l, n, f: LAB[(l, "w_"+n)][int(f*(len(LAB[(l, "w_"+n)])-1))]
J = lambda n: (CONN[n][0], CONN[n][1], 9)
if V_ == "robot":
    lab((84, 50, 30), "hip X330", 40, 210); lab(LAB[(0, "knee")], "knee X330", 70, -170); lab(LAB[(0, "foot")], "ankle X330", 110, -150); lab(LAB[(0, "micro")], "claw micro servo", 40, 130)
    lab((-58, -30, 7.6), "main board (rev F)", -30, 330); lab((-22, 18, 20.2), "Pi Zero 2 W, plugged\nonto the board", -150, -270); lab((15, 0, 39.2), "camera ribbon", 260, -330); lab(W(1, "trunk", .75), "legs 1 + 2: bus A", -330, 60, C8["A"]); lab(W(3, "knee", .5), "legs 3 + 4: bus B", 60, -230, C8["B"]); lab(W(1, "claw", .75), "claw cable", -250, 150, C8["claw"])
if V_ == "leg":
    lab(LAB[(0, "hip")], "hip X330", 30, 270); lab(LAB[(0, "knee")], "knee X330", -60, -210); lab(LAB[(0, "foot")], "ankle X330", 200, -190); lab(LAB[(0, "micro")], "claw micro servo", 210, 60)
    lab(W(0, "knee", .3), "hip header 2 -> knee header 1", -190, 210, C8["A"]); lab(W(0, "knee", .62), "to knee header 1", -270, -60, C8["A"]); lab(W(0, "foot", .45), "knee header 2 -> ankle header 1", 230, -110, C8["A"]); lab(W(0, "claw", .72), "claw cable", 10, 420, C8["claw"])
    q = headers(0, ST); lab(q[5].bounds.mean(0), "spare header", 330, 20)
if V_ == "under":
    q = headers(0, ST); lab(q[1].bounds.mean(0), "hip header 1 (inner): from the board", -330, -40, C8["A"]); lab(q[0].bounds.mean(0), "hip header 2 (outer): to the knee", 260, -260, C8["A"]); lab(W(0, "hip", .3), "from the board", -330, 90, C8["A"]); lab(W(0, "knee", .12), "to the knee, under the servo", -60, 330, C8["A"]); lab(LAB[(0, "hip")], "hip X330 (underside)", 300, 130)
if V_ == "board":
    for n, t, dx, dy, k in (("J11", "J11  leg 1 front left (bus A)", -250, -150, "A"), ("J13", "J13  leg 3 rear left (bus B)", -300, 105, "B"), ("J12", "J12  leg 2 front right (bus A)", 250, -150, "A"), ("J14", "J14  leg 4 rear right (bus B)", 250, 150, "B"),
                            ("J21", "J21  claw left", -280, 40, "claw"), ("J22", "J22  claw right", 280, 40, "claw"), ("J23", "J23  nose tool (spare)", 330, 110, "usb"), ("J1", "J1  XT30, 9-20 V in", -150, 215, "power"), ("J2", "J2  USB-C power", -60, 255, "usb"),
                            ("SW201", "legs off / on", 40, 295, "usb"), ("J3", "J3  USB-C to MCU", 170, 240, "usb"), ("J31", "J31  Pi socket: the Pi (see-through)\nplugs in face down, no cable", -160, -250, "pi")):
        lab(J(n), t, dx, dy, C8[k])
    lab((-58, 30, 9), "main board, 56 x 72 mm", -150, 240); lab((1, -20, 36), "wall to the drawer", 230, -70); lab((-20.1, 30, 19), "Pi camera connector:\nribbon to the camera", -330, -40, (110, 100, 60))
im.save(png)
