#!/usr/bin/env python3
"""JLCPCB files from rev_f.kicad_pcb + bom.csv into fab/: rev_f_gerbers.zip, bom_jlcpcb.csv, cpl_jlcpcb.csv. 6 layers, both sides assembled, through-hole parts included.
Rotation rules carried over from rev E (hardware/rev_e/gen_fab.py), where they were read off JLCPCB's placement preview; packages new on rev F are listed as UNSEEN and must be looked at in the preview."""
import json, collections, csv, math, re, subprocess, zipfile, pcbnew
from pathlib import Path
H = Path(__file__).resolve().parent; FAB = H / "fab"; G = FAB / "gerber"; G.mkdir(parents=True, exist_ok=True); PCB = str(H / "rev_f.kicad_pcb"); [f.unlink() for f in G.iterdir()]
def run(*a): subprocess.run(["kicad-cli", "pcb", "export", *a], check=True, capture_output=True)
run("gerbers", "--no-x2", "--subtract-soldermask", "--layers", "F.Cu,In1.Cu,In2.Cu,In3.Cu,In4.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts", "-o", str(G) + "/", PCB); run("drill", "--format", "excellon", "--excellon-separate-th", "--excellon-units", "mm", "-o", str(G) + "/", PCB)
[f.unlink() for f in G.glob("*.gbrjob")]
with zipfile.ZipFile(FAB / "rev_f_gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z: [z.write(f, f.name) for f in sorted(G.iterdir())]
# Position and angle of every part come from JLCPCB's OWN footprint for its part number (jlc_footprints.json, written by jlc_extract.py from
# https://easyeda.com/api/products/<C-number>/svgs): the angle and origin are found that put JLCPCB's pads on this board's pads of the same number
# (same function for diodes and LEDs, where JLCPCB's numbers can be the other way round). No per-package rules, nothing guessed.
# JLCPCB turns a top part counter-clockwise by the angle; a bottom part is turned the same way and then mirrored left-right (seen from the top).
JF = json.load(open(H / "jlc_footprints.json")); bom = {r["Ref"]: r for r in csv.DictReader(open(H / "bom.csv"))}; LC = [k for k in next(iter(bom.values())) if k.startswith("LCSC")][0]
b = pcbnew.LoadBoard(PCB); mm = pcbnew.ToMM; rows, notes = [], []
def gap(x, y, w): return math.hypot(max(w[3] - x, 0, x - w[5]), max(w[4] - y, 0, y - w[6]))             # from a point to a pad's rectangle, 0 inside
def fit(J, W, bot, numbered):
    best = None; same = lambda n, w: w[0] == n or not numbered
    for a in (0, 90, 180, 270):
        c, sn = round(math.cos(math.radians(a))), round(math.sin(math.radians(a))); T = [(n, (-1 if bot else 1) * (x * c - y * sn), x * sn + y * c) for n, x, y in J]; n, x, y = T[0]
        for w0 in W:
            if not same(n, w0): continue
            tx, ty = w0[1] - x, w0[2] - y
            if max(min([gap(x2 + tx, y2 + ty, w) for w in W if same(n2, w)] or [9]) for n2, x2, y2 in T) > 0.9: continue
            m = [min((math.hypot(x2 + tx - w[1], y2 + ty - w[2]), w[1] - x2, w[2] - y2) for w in W if same(n2, w)) for n2, x2, y2 in T]; m = [q for q in m if q[0] < 0.9] or m      # centre on the pads that pair up one to one
            tx, ty = sum(q[1] for q in m) / len(m), sum(q[2] for q in m) / len(m); e = max(min(gap(x2 + tx, y2 + ty, w) for w in W if same(n2, w)) for n2, x2, y2 in T)
            ec = max(min(math.hypot(x2 + tx - w[1], y2 + ty - w[2]) for w in W if same(n2, w)) for n2, x2, y2 in T)
            if e < 0.3 and (best is None or ec < best[0] - 1e-6): best = (ec, a, tx, ty, T)
    return best
for f in b.GetFootprints():
    r = f.GetReference()
    if r.startswith("H") and r not in bom: continue
    j = JF[bom[r][LC]]; bot = f.GetSide() == pcbnew.B_Cu; ren = j["kicad_diode_number"] or {}
    W = []
    for p in f.Pads():
        if p.GetNumber(): v = p.GetBoundingBox(); W.append((p.GetNumber(), mm(p.GetPosition().x) - 100, -(mm(p.GetPosition().y) - 100), mm(v.GetLeft()) - 100, -(mm(v.GetBottom()) - 100), mm(v.GetRight()) - 100, -(mm(v.GetTop()) - 100))); own = {w[0] for w in W}
    J = [(ren.get(n, n), x, y) for n, x, y in j["pads"]]; Jc = [p for p in J if p[0] in own]            # pads JLCPCB numbers that this footprint does not (mounting pegs) are left out
    q = fit(Jc, W, bot, True) if Jc else None; how = "numbers"
    if q is None: q = fit(J, W, bot, False); how = "shape only"; notes.append(f"{r} ({bom[r][LC]}, {j['package']}): pad numbers differ from KiCad's, placed by pad pattern; fine only if the part is the same both ways round")
    assert q, (r, "JLCPCB's footprint does not fit this board's pads")
    e, a, tx, ty, T = q
    if e > 0.3: notes.append(f"{r} ({bom[r][LC]}, {j['package']}): a pad centre is {e:.2f} mm from JLCPCB's (inside the pad)")
    fb = [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() in (pcbnew.F_Fab, pcbnew.B_Fab) and g.GetClass() == "PCB_SHAPE"]
    if fb and j["silk"]:                                                                                   # body on the same side of the pads in both drawings?
        kc = ((min(mm(v.GetLeft()) for v in fb) + max(mm(v.GetRight()) for v in fb)) / 2 - 100, -((min(mm(v.GetTop()) for v in fb) + max(mm(v.GetBottom()) for v in fb)) / 2 - 100))
        c, sn = round(math.cos(math.radians(a))), round(math.sin(math.radians(a))); sx, sy = (j["silk"][0] + j["silk"][2]) / 2, (j["silk"][1] + j["silk"][3]) / 2
        jc = ((-1 if bot else 1) * (sx * c - sy * sn) + tx, sx * sn + sy * c + ty); d = math.hypot(jc[0] - kc[0], jc[1] - kc[1])
        if d > 1.0: notes.append(f"{r} ({bom[r][LC]}): body drawn {d:.1f} mm from where KiCad draws it (KiCad centre {kc[0]:.1f},{-kc[1]:.1f}; JLCPCB {jc[0]:.1f},{-jc[1]:.1f})")
    rows.append((r, f"{tx + 100:.3f}mm", f"{ty - 100:.3f}mm", "Bottom" if bot else "Top", f"{a:g}"))
nat = lambda s: [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]; rows.sort(key=lambda r: nat(r[0])); assert {r[0] for r in rows} == set(bom), {r[0] for r in rows} ^ set(bom)
csv.writer(open(FAB / "cpl_jlcpcb.csv", "w", newline="")).writerows([("Designator", "Mid X", "Mid Y", "Layer", "Rotation")] + rows)
g = collections.OrderedDict(); L = LC
for r in rows: q = bom[r[0]]; assert q[L], r; g.setdefault((q[L], q["Footprint"].split(":")[1]), []).append(r[0])
csv.writer(open(FAB / "bom_jlcpcb.csv", "w", newline="")).writerows([("Comment", "Designator", "Footprint", "LCSC Part #")] + [(" / ".join(sorted({bom[x]["Value"] for x in v})), ",".join(v), fp, c) for (c, fp), v in g.items()])
print(len(rows), "placements,", len(g), "BOM lines; top", sum(r[3] == "Top" for r in rows), "bottom", sum(r[3] == "Bottom" for r in rows)); print("NOTES:", *notes, sep="\n  ")
