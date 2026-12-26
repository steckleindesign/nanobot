import pathlib, cadquery as cq, body, elec
from sreach import *
O = pathlib.Path(__file__).resolve().parents[2] / "hybrid_xl330"; P = body.parts()
for n, s in P.items():
    cq.exporters.export(s, str(O / f"{n}.step")); b = s.val().BoundingBox(); print(n, "solids", s.solids().size(), s.val().isValid(), [round(v, 1) for v in (b.xlen, b.ylen, b.zlen)], round(s.val().Volume()/1000, 1), "cm3")
cam = body.d.tf(elec.cam_solid(), elec.M_cam(body.CAM_O, body.PITCH)); b = cam.val().BoundingBox(); print("camera", [round(v, 1) for v in (b.xmin, b.xmax, b.zmin, b.zmax)], "website 54.5 69.9 41.6 64.6")
Q = dict(P, camera=cam, drawer=cq.importers.importStep(str(O / "drawer.step")))
raw = body.d.box(54.5, 88.5, 53.8, 73.8, body.HB, body.HB + 23)
for i, m in enumerate(((), ("XZ",), ("YZ",), ("XZ", "YZ"))):
    s = raw
    for k in m: s = s.mirror(k)
    Q[f"servo{i}"] = s
bx = lambda u0, u1, v0, v1, z0, z1: body.d.box(-5.5 - v1, -5.5 - v0, 36 - u1, 36 - u0, z0, z1)      # main board coordinates -> body
import json; sys_ = json.load(open(pathlib.Path(__file__).resolve().parents[4] / "hardware/rev_f/heights.json"))      # hardware/rev_f/heights.py: every part's courtyard box and height
Q["board"] = bx(0, 72, 0, 56, 6, 7.6)
for h in body.BC and [(3.5, 3.5), (68.5, 3.5), (3.5, 52.5), (68.5, 52.5)]: Q["board"] = Q["board"].cut(body.zc(-5.5 - h[1], 36 - h[0], 1.35, 5, 8))
for ref, (u0, v0, u1, v1, side, hgt) in sys_.items():
    if hgt > 1.5: Q["part_" + ref] = bx(u0, u1, v0, v1, 7.6, 7.6 + hgt) if side == "T" else bx(u0, u1, v0, v1, 6 - hgt, 6)
Q["pi"] = bx(3.5, 68.5, -.4, 29.6, 18.6, 20.1); Q["pi_sd"] = bx(68.5, 71.5, 9, 21, 17.1, 18.6); Q["pi_under"] = bx(4, 68, 6.5, 29.6, 15.2, 18.6)
for n, (u, v, w, h, z1) in {"eh1": (-13, 7, 13, 10, 13), "eh3": (-13, 38.6, 13, 10, 13), "eh2": (72, 7, 13, 10, 13), "eh4": (72, 38.6, 13, 10, 13)}.items(): Q["plug_" + n] = bx(u, u + w, v, v + h, 7.6, z1)
for n, (u, v, l) in {"J21": (2.4, 31.2, 3), "J22": (69.6, 31.2, 3), "J23": (55.6, 32.4, 4)}.items(): Q["plug_" + n] = bx(u - 1.4, u + 1.4, v - 1.4, v + 2.54 * (l - 1) + 1.4, 10.1, 25)
for n, (y, w, z, h) in {"xt30": (20.05, 11.0, 10.3, 5.6), "usb_pd": (7.45, 12.35, 9.25, 6.5), "usb_mcu": (-12.25, 12.35, 9.25, 6.5)}.items(): Q["plug_" + n] = body.d.box(-85, -62.1, y - w / 2, y + w / 2, z - h / 2, z + h / 2)      # plugs from behind, USB-C at the standard's largest body
N = list(Q); KNOWN = {n for n in N if n.startswith(("part_", "plug_", "pi", "board"))} | {f"servo{i}" for i in range(4)}      # board against its own parts is checked in the board files
for i, a in enumerate(N):
    for c in N[i+1:]:
        if a in KNOWN and c in KNOWN: continue
        v = body.d.vol(Q[a], Q[c])
        if v > .3: print("OVERLAP", a, c, round(v, 1))
Q["ribbon"] = body.d.box(-26, 53, -5.8, 5.8, 38.3, 39.5).union(body.d.box(-26.1, -14.1, -5.8, 40, 38.3, 39.5)).union(body.d.box(-26.1, -14.1, 39, 40, 20.1, 39.5))
for a in N: 
    v = body.d.vol(Q["ribbon"], Q[a])
    if v > .3 and a != "camera": print("RIBBON OVERLAP", a, round(v, 1))
x = Q["drawer"]
for k in (0.8,):                                       # drawer lifted over its detent, sliding out
    for dx in (5, 15, 30, 50): print("drawer out", dx, [(n, round(body.d.vol(x.translate((dx, 0, k)), Q[n]), 1)) for n in ("pan", "lid") if body.d.vol(x.translate((dx, 0, k)), Q[n]) > .3])
