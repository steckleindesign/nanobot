#!/usr/bin/env python3
"""Rev F placement -> placement.json {ref: [u, v, rot, side]}. u to the right (robot's right), v down (robot's rear), mm from the board's front left corner, seen from above.
Large parts, connectors and the buck power stages are fixed here; small parts are placed by simulated annealing (anneal.cpp). Run: python3 place.py [seeds]"""
import json, math, re, subprocess, sys, os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import netl
H = Path(__file__).resolve().parent; W, HT = 72.0, 56.0
N = netl.load(); N = {r: (v, f, {p: netl.short(x) for p, x in n.items()}, t) for r, (v, f, n, t) in N.items()}
_c = {}
def geom(fp):
    """courtyard box and pads [(num, x, y, w, h, thru)] of a library footprint, y down"""
    if fp not in _c:
        lib, n = fp.split(":"); f = netl._sx(((H / "revf.pretty") if lib == "revf" else Path("/usr/share/kicad/footprints") / f"{lib}.pretty").joinpath(n + ".kicad_mod").read_text()); g = netl._g; P = []
        for c in f:
            if isinstance(c, list) and c[0].startswith("fp_") and g(c, "layer") and g(c, "layer")[1] == "F.CrtYd":
                P += [tuple(map(float, g(c, k)[1:3])) for k in ("start", "end") if g(c, k)]
                if g(c, "pts"): P += [tuple(map(float, q[1:3])) for q in g(c, "pts")[1:]]
        pads = [(c[1], *map(float, g(c, "at")[1:3]), *map(float, g(c, "size")[1:3]), c[2] != "smd") for c in f if isinstance(c, list) and c[0] == "pad"]
        _c[fp] = ((min(x for x, y in P), min(y for x, y in P), max(x for x, y in P), max(y for x, y in P)), pads)
    return _c[fp]
def rot(x, y, a): return [(x, y), (y, -x), (-x, -y), (-y, x)][int(a) // 90 % 4]
def tf(x, y, pl):
    u, v, a, s = pl; x, y = rot(x, y, a); return (u + (x if s == "T" else -x), v + y)
def crt(ref, pl):
    (x0, y0, x1, y1), _ = geom(N[ref][1]); q = [tf(x, y, pl) for x in (x0, x1) for y in (y0, y1)]; return min(a for a, b in q), min(b for a, b in q), max(a for a, b in q), max(b for a, b in q)
F = {}                                                                  # fixed parts
F["J31"] = (60.13, 4.4, 270, "T")                                       # Pi face down: pin 1 at the right (SD card end), even row at the front edge, camera connector at the left
F["J11"] = (6.7, 14.5, 90, "T"); F["J13"] = (6.7, 46.1, 90, "T"); F["J12"] = (65.3, 9.5, 270, "T"); F["J14"] = (65.3, 41.1, 270, "T")
F["J21"] = (2.4, 31.2, 0, "T"); F["J22"] = (69.6, 31.2, 0, "T")
F["J1"] = (13.45, 43.4, 180, "T"); F["J2"] = (28.55, 52.33, 0, "T"); F["SW201"] = (38.4, 54.2, 0, "T"); F["J3"] = (48.25, 52.33, 0, "T"); F["J5"] = (58.0, 51.6, 0, "T")
ROWS = {"A": (26.8, 12.65, "U201", "L201", ("C201", "C202", "C203"), "C205", ("C207", "C208", "C209")), "P": (26.8, 24.35, "U203", "L203", ("C221", "C222", "C223"), "C225", ("C227", "C228", "C229")),
        "B": (19.6, 36.4, "U202", "L202", ("C211", "C212", "C213"), "C215", ("C217", "C218", "C219"))}
for k, (u, c, ic, ind, ci, cb, co) in ROWS.items():                      # TI figure 7-18: input caps left, chip, inductor, output caps right, analog parts below the chip
    F[ic] = (u, c - 1.5, 90, "T"); F[ind] = (u + 6.9, c - 1.9, 0, "T"); F[cb] = (u + 1.55, c - 4.95, 90, "T")
    F[ci[2]] = (u - 2.95, c - 1.87, 270, "T"); F[ci[0]] = (u - 5.35, c - 1.87, 270, "T"); F[ci[1]] = (u - 8.6, c - 1.87, 270, "T")
    F[co[0]] = (u + 13.0, c - 2.35, 90, "T"); F[co[1]] = (u + 13.0, c + 2.35, 270, "T"); F[co[2]] = (u + 16.3, c - 2.35, 90, "T")
F["C103"] = (13.0, 11.2, 270, "T"); F["C104"] = (13.0, 20.75, 270, "T"); F["C210"] = (49.6, 12.0, 270, "T"); F["C220"] = (49.6, 24.2, 90, "T")
F["J24"] = (40.3, 32.8, 0, "T"); F["J25"] = (40.3, 38.7, 0, "T"); F["J41"] = (49.2, 33.4, 0, "T"); F["J42"] = (49.2, 39.0, 0, "T"); F["J23"] = (55.6, 32.4, 0, "T")
F["SW501"] = (60.0, 33.0, 0, "T"); F["SW502"] = (60.0, 37.2, 0, "T"); F["D501"] = (56.0, 45.2, 90, "T"); F["D502"] = (58.0, 45.2, 90, "T"); F["D503"] = (60.0, 45.2, 90, "T")
F["R111"] = (31.0, 53.0, 0, "B"); F["R112"] = (31.0, 54.05, 0, "B")      # HUSB238 I2C links beside U102, under the USB-C connector
HOLES = [(3.5, 3.5), (68.5, 3.5), (3.5, 52.5), (68.5, 52.5), (7.0, 26.13), (65.0, 26.13)]
MCU = (35.0, 22.0)
# ---- bottom power blocks by hand. eFuse block: IN leaves upwards, OUT downwards, so the current runs straight through the two long pads
EF = {1: (3.3, 9.7, "L"), 2: (68.4, 9.7, "R"), 3: (3.3, 41.2, "L"), 4: (68.4, 41.2, "R"), 5: (53.5, 11.5, "L")}
RESV = []                                                                # bottom areas kept free for power vias
for n, (u, v, sd) in EF.items():
    F[f"U30{n}"] = (u, v, 0, "B"); F[("C304", "C309", "C314", "C319", "C323")[n - 1]] = (u - .375, v - 2.4, 0, "B"); F[("C305", "C310", "C315", "C320", "C324")[n - 1]] = (u - .75, v + 2.5, 0, "B") if sd == "L" else (u + .55, v + 2.5, 180, "B")
    RESV.append((u + 1.1, v - 3.1, u + 2.6, v - 1.4)); RESV += [(u + .5, v + 1.55, 5.8, v + 3.4) if sd == "L" else (66.2, v + 1.55, u, v + 3.4)] if n < 5 else []
F["Q101"] = (27.1, 34.3, 180, "B"); F["R101"] = (24.8, 26.6, 90, "B"); F["D102"] = (18.9, 24.8, 0, "B"); F["U104"] = (19.55, 28.85, 180, "B"); F["U101"] = (21.45, 32.35, 180, "B")
F["F101"] = (17.4, 37.7, 90, "B"); F["D101"] = (11.9, 38.6, 0, "B"); F["U103"] = (28.5, 40.6, 180, "B"); F["C110"] = (28.5, 38.2, 0, "B"); F["C106"] = (28.875, 43.0, 180, "B"); F["D103"] = (35.4, 45.0, 180, "B")
RESV += [(16.9, 21.2, 27.0, 23.4), (16.9, 9.7, 24.2, 11.6), (9.4, 33.4, 15.4, 35.3), (41.3, 12.4, 45.0, 16.6), (41.3, 24.1, 45.0, 28.2), (34.1, 36.2, 37.8, 40.3), (47.2, 28.9, 52.4, 30.6), (26.0, 44.4, 31.4, 46.6), (57.2, 19.2, 63.0, 25.8)]
RESV += [(22.9, 28.4, 30.8, 31.6), (25.4, 36.9, 30.8, 38.9), (27.3, 42.0, 29.0, 44.6), (31.6, 43.4, 34.8, 46.6), (12.0, 33.9, 24.8, 36.9)]      # power pours
RESV += [(u - 2.4, c - 1.9, u + .8, c - .4) for u, c in ((26.8, 12.65), (26.8, 24.35), (19.6, 36.4))]
TOPSMALL = {"A": ("C204", "R201", "R202", "R203", "C206"), "B": ("C214", "R204", "R205", "R206", "C216"), "P": ("C224", "R207", "R208", "R209", "C226", "R210", "R211")}
ANCH = [("C501", 1, "U501", 1, 6), ("C502", 1, "U501", 16, 6), ("C503", 1, "U501", 32, 6), ("C504", 1, "U501", 48, 6), ("C505", 1, "U501", 64, 6), ("C506", 1, "U501", 32, 2), ("C507", 1, "U501", 29, 4), ("C508", 1, "U501", 29, 6),
        ("C511", 1, "U502", 8, 6), ("C512", 1, "U502", 5, 6), ("C513", 1, "U502", 8, 3), ("C102", 1, "U104", 6, 5), ("C325", 1, "U307", 8, 5), ("C326", 1, "U308", 8, 5), ("C402", 1, "U401", 5, 5), ("C405", 1, "U402", 5, 5), ("C408", 1, "U403", 5, 5),
        ("C411", 1, "U404", 14, 5), ("C403", 1, "J21", 2, 3), ("C406", 1, "J22", 2, 3), ("C409", 1, "J23", 2, 3), ("C230", 1, "U204", 4, 6), ("C232", 1, "L204", 2, 4), ("C233", 1, "L204", 2, 4), ("C412", 1, "J31", 2, 3), ("C413", 1, "J31", 4, 3),
        ("C231", 1, "L204", 2, 1), ("R216", 1, "L204", 2, 1), ("R412", 1, "U501", 57, 1), ("R414", 1, "U501", 58, 1), ("D102", 1, "R101", 2, 2), ("C110", 1, "U103", 6, 5), ("C106", 1, "U103", 5, 4), ("C105", 1, "U102", 1, 5), ("C515", 1, "U501", 7, 2),
        ("D301", 1, "J11", 3, 2), ("D302", 1, "J13", 3, 2), ("U502", 6, "U501", 20, .5)]
for k, (cs, rail) in enumerate((("C304 C305", 1), ("C309 C310", 2), ("C314 C315", 3), ("C319 C320", 4), ("C323 C324", 5))):
    a, b = cs.split(); ANCH += [(a, 1, f"U30{rail}", 5, 5), (b, 1, f"U30{rail}", 6, 5)]
for s, ic, r1, cf in (("A", "U201", "R202", "C206"), ("B", "U202", "R205", "C216"), ("P", "U203", "R208", "C226")): ANCH += [(r1, 2, ic, 2, 2), (cf, 2, ic, 2, 2)]
SKIP = {"GND", "+3V3", "+5V_SA", "+5V_SB", "+5V_P", "VIN"}
WT = {"XT_F": 4, "VIN_OR": 4, "XT_RAW": 5, "VBUS_PD": 2, "SW_3V3": 6, "V3_IN": 2, "HSE_IN": 6, "HSE_OUT": 6, "USB_DP": 2, "USB_DM": 2, "XT_GATE": 2, **{f"+5V_L{n}": 6 for n in (1, 2, 3, 4)}, **{f"FB_{k}": 4 for k in ("A", "B", "P", "3V3")},
      "+5V_T": 1.5, "SRV_EN": .5, "LEG_FLT": .5, "SRV_PG": .5, **{f"+5V_T{n}": 3 for n in (1, 2, 3)}}
def run(side, movable, fixed, regions, seed, iters):
    refs = list(movable); nets, ln = {}, []
    allr = refs + list(fixed); idx = {r: i for i, r in enumerate(allr)}; pads = []; first = {}
    for r in allr:
        for p, x, y, w, h, th in geom(N[r][1])[1]: first.setdefault((r, p), len(pads)); pads.append((idx[r], x, y, N[r][2].get(p, "")))
    for i, (_, _, _, n) in enumerate(pads):
        if n and n not in SKIP and not n.startswith("unconnected"): nets.setdefault(n, []).append(i)
    mv = set(refs); nets = {n: q for n, q in nets.items() if len({pads[i][0] for i in q}) > 1 and any(allr[pads[i][0]] in mv for i in q)}
    an = [(first[(a, str(p))], first[(b, str(q))], w) for a, p, b, q, w in ANCH if a in mv and b in idx]
    ln.append(f"{len(refs)} {len(allr)} {len(pads)} {len(nets)} {len(an)} {seed} {iters}")
    for r in allr:
        x0, y0, x1, y1 = geom(N[r][1])[0]; pl = fixed.get(r); R0 = regions.get(r, regions["*"])
        ln.append(" ".join(map(str, (x0, y0, x1, y1, *(pl[:3] if pl else (0, 0, 0)), 0 if (pl[3] if pl else side) == "T" else 1, *R0))))
    ln += [f"{a} {b} {c}" for a, b, c, _ in pads] + [f"{WT.get(n, 1)} {len(q)} " + " ".join(map(str, q)) for n, q in nets.items()] + [f"{a} {b} {c}" for a, b, c in an]
    ob = []
    for r, pl in fixed.items():
        if pl[3] == side: a, b, c, d = crt(r, pl); q = .4 if r == "U501" else .3 if re.match("U30[1-5]|U10[1-4]|Q101", r) else .03; ob.append((a - q, b - q, c + q, d + q))      # room for tracks round fine-pitch chips
        else:
            for p, x, y, w, h, th in geom(N[r][1])[1]:
                if th: a, b = tf(x, y, pl); q = max(w, h) / 2 + .25; ob.append((a - q, b - q, a + q, b + q))
    ob += [(a - 2.9, b - 2.9, a + 2.9, b + 2.9) for a, b in HOLES] + (RESV if side == "B" else [])
    ln.append(str(len(ob))); ln += [" ".join(f"{q:.3f}" for q in o) for o in ob]
    o = subprocess.run([str(H / "anneal")], input="\n".join(ln), capture_output=True, text=True, check=True).stdout.split("\n"); cost, ov = map(float, o[0].split())
    return cost, ov, {r: (*map(float, l.split()[:2]), int(l.split()[2]), side) for r, l in zip(refs, o[1:])}
def top_check(P, side="T", tol=.01):
    r = [q for q in P if P[q][3] == side]; bad = []
    for i, a in enumerate(r):
        A = crt(a, P[a])
        for b in r[:i]:
            B = crt(b, P[b]); w, h = min(A[2], B[2]) - max(A[0], B[0]), min(A[3], B[3]) - max(A[1], B[1])
            if w > tol and h > tol: bad.append((b, a, round(w, 2), round(h, 2)))
        for x, y in HOLES:
            if math.hypot(max(A[0] - x, 0, x - A[2]), max(A[1] - y, 0, y - A[3])) < 2.4: bad.append(("hole", (x, y), a))
    return bad
if __name__ == "__main__":
    assert not top_check(F) + top_check(F, "B"), top_check(F) + top_check(F, "B")
    subprocess.run(["g++", "-O3", "-march=native", "-o", str(H / "anneal"), str(H / "anneal.cpp")], check=True); seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 14
    top = {}
    for k, refs in TOPSMALL.items():                                     # analog parts under each buck chip
        u, c = ROWS[k][:2]; res = [run("T", refs, {**F, **top}, {"*": (u - 6.5, c + .3, u + 4.0, c + 5.1)}, s, 400000) for s in range(6)]
        b = min(res, key=lambda q: q[0] + 1000 * q[1]); print("top", k, "cost %.1f overlap %.3f" % b[:2]); top.update(b[2])
    bot = [r for r in N if r not in F and r not in top and r != "U501"]
    jobs = [(a, s) for a in (0, 90, 180, 270) for s in range(max(1, seeds // 4))]
    def one(j): return (*run("B", bot, {**F, **top, "U501": (*MCU, j[0], "B")}, {"*": (.5, .5, W - .5, HT - .5)}, j[1], int(os.environ.get("ITERS", 12000000))), j)
    with ThreadPoolExecutor(14) as ex: res = sorted(ex.map(one, jobs), key=lambda q: q[0] + 1000 * q[1])
    for q in res[:6]: print("bottom cost %.1f overlap %.3f" % q[:2], q[3])
    b = res[0]; P = {**F, **top, **b[2], "U501": (*MCU, b[3][0], "B")}; assert set(P) == set(N), set(N) ^ set(P)
    for r, (du, dv) in {"C105": (0, -.45), "R104": (0, -.35), "R207": (-.15, 0)}.items(): u, v, q, sd = P[r]; P[r] = (round(u + du, 3), round(v + dv, 3), q, sd)      # room for vias at U102 and for EN_P at U203 (hand moves, valid for this annealing result)
    (H / "placement.json").write_text(json.dumps(P, indent=0)); print(len(P), "parts placed")
