"""Writes PARTS.md and parts.csv for the hybrid from the STEP files themselves."""
import cadquery as cq, pathlib, csv
O = pathlib.Path(__file__).resolve().parents[2] / "hybrid_xl330"; N, T = "PA12 nylon", "TPU 95A"
Q = [("pan", 1, N, "body: bottom shell, hip pockets, wall between drawer and electronics"), ("lid", 1, N, "body: cover, camera bracket, posts for the tray"), ("tray", 1, N, "open top tray"), ("drawer", 1, N, "slide-out front drawer; lip reaches 98 mm from the centre so a front leg can sweep things onto it; its front edge is 0.8 mm on purpose"),
     ("coxa_L", 2, N, "hip bracket: front left, rear right"), ("coxa_R", 2, N, "hip bracket: front right, rear left"), ("link_L", 2, N, "thigh: front left, rear right"), ("link_R", 2, N, "thigh: front right, rear left"),
     ("shin_L", 1, N, "rear shin: rear right"), ("shin_R", 1, N, "rear shin: rear left"), ("cshin_L", 1, N, "claw shin: front RIGHT"), ("cshin_R", 1, N, "claw shin: front LEFT"), ("cap_L", 1, N, "claw servo cover: front RIGHT"), ("cap_R", 1, N, "claw servo cover: front LEFT"),
     ("finger_L", 1, N, "claw finger: front RIGHT"), ("finger_R", 1, N, "claw finger: front LEFT"), ("tpu_shoe_L", 1, T, "claw sole: front RIGHT"), ("tpu_shoe_R", 1, T, "claw sole: front LEFT"), ("tpu_fpad", 2, T, "finger pad"), ("tpu_boot", 2, T, "rear foot tip")]
assert {q[0] for q in Q} == {p.stem for p in O.glob("*.step")}, "file list differs"
rows = []
for n, q, m, d in Q:
    s = cq.importers.importStep(str(O / f"{n}.step")); assert s.solids().size() == 1 and s.val().isValid(), n
    b = s.val().BoundingBox(); g = s.val().Volume()/1000*(1.01 if m == N else 1.21); rows.append((n+".step", q, m, f"{b.xlen:.0f} x {b.ylen:.0f} x {b.zlen:.0f}", round(g, 1), round(g*q, 1), d))
H = ("File", "Qty", "Material", "Size mm", "g each", "g total", "What it is"); tot = lambda m: (sum(r[1] for r in rows if r[2] == m), sum(r[5] for r in rows if r[2] == m))
csv.writer(open(O / "parts.csv", "w", newline="")).writerows([H]+rows)
md = "| "+" | ".join(H)+" |\n|"+"---|"*len(H)+"\n"+"\n".join("| "+" | ".join(map(str, r))+" |" for r in rows)
txt = f"# Printed parts, one robot\n\nMade by `_src/hybrid_xl330/parts_list.py` from the STEP files. {len(rows)} files, {sum(r[1] for r in rows)} pieces: nylon {tot(N)[0]} pieces, {tot(N)[1]:.0f} g; TPU {tot(T)[0]} pieces, {tot(T)[1]:.0f} g (solid).\n\nL and R claw parts are swapped on purpose. Pan and lid match the rev F main board (hardware/rev_f): four screw posts, one rear opening for XT30, both USB-C and the legs switch, camera cable slot on the left.\n\n{md}\n"
(O / "PARTS.md").write_text(txt); print(txt)
