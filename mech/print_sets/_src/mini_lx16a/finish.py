import nose_tools as nt
"""Second half of mini_lx16a.py: STEP export and re-import check, PARTS.md, assembly.png. Called from mini_lx16a.py."""
import os, math
import numpy as np
import cadquery as cq
from PIL import Image, ImageDraw

COL = dict(tub="#cfcbc2", deck="#b3aea3", basket="#7fb2e5", board="#1d4a31", board2="#3f7d58", pillars="#8d9095", lx="#24272c", lxd="#c4c7cb", mg="#2f5fc0", horn="#f2f2f0",
           coxa="#e8891f", thigh="#1f9488", shin="#8a63cf", cshin="#8a63cf", finger="#e9e4d8", fcap="#f4bb62", boot="#141416", shoe="#141416", fpad="#141416",
           duster="#d8407f", mop_leg="#d8407f", gripper_body="#d8407f", gripper_finger="#f08fb4", gripper_cap="#b02a62", scoop="#d8407f", mop_chassis="#d8407f",
           cloth="#f2d21f", mlpad="#9fd0f0", mop_pad="#9fd0f0", gservo="#2f5fc0", ghorn="#f2f2f0", gs_fix="#8d9095", gs_mov="#8d9095", lockscrew="#8d9095", gbrick="#cc1410", brick_r="#cc1410", brick_y="#f2b80d", brick_b="#0f40bf")

def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])

def run(m, s, R, lines, N, spp):
    lc, OUT, TMP = m.lc, m.OUT, m.TMP
    os.makedirs(OUT, exist_ok=True)
    # ---------------- STEP files, re-imported and checked
    rows, allok = [], True
    for fn, sn, q, mat, what, how, mir in m.PARTS:
        sol = s[sn].mirror("XZ") if mir else s[sn]
        path = os.path.join(OUT, fn + ".step")
        cq.exporters.export(sol, path)
        back = cq.importers.importStep(path)
        n = len(back.solids().vals())
        v = sum(k.Volume() for k in back.solids().vals())
        ok = n == 1 and all(k.isValid() for k in back.solids().vals()) and v > 0 and abs(v - sol.val().Volume()) < 0.01 * v
        allok &= ok
        lo, hi = m.bb(sol)
        rows.append((fn, q, mat, what, how, m.GRAMS[sn], hi - lo, n, v, ok))
        print(f"  wrote {fn}.step: re-imported {n} solid, {v / 1000:.2f} cm3, {'valid' if ok else 'NOT VALID'}")
    keep = {r[0] + ".step" for r in rows} | {"PARTS.md", "assembly.png"}
    for f in os.listdir(OUT):
        if f not in keep:
            os.remove(os.path.join(OUT, f))
    # ---------------- meshes
    files, V_ = {}, {}
    for n, sol in s.items():
        vs, ts = sol.val().tessellate(0.03, 0.15)
        V, F = np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts)
        files[n] = os.path.join(TMP, f"{m.PRE}_{n}.ply")
        lc.write_flat(files[n], V, F)
        V_[n] = V
    lc.ROUGH.update(lxd=0.15, pillars=0.15, board2=0.3, boot=0.5, shoe=0.5, fpad=0.5, brick_r=0.2, brick_y=0.2, brick_b=0.2)

    def at(target, d, dist):
        d = np.asarray(d, float)
        return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))
    NTP, M_NOSE, SQ = m.NTP, m.M_NOSE, m.NTP.SQ
    I4 = np.eye(4)
    zb = m.DZ1 + m.WT + 0.1
    bricks = [("brick_r", m.Tr(-12, 14, zb) @ m.Rz(20)), ("brick_y", m.Tr(10, -16, zb) @ m.Rz(-65)), ("brick_b", m.Tr(-14, -18, zb) @ m.Rz(100)), ("brick_y", m.Tr(18, 16, zb) @ m.Rz(80)),
              ("brick_b", m.Tr(2, 2, zb + 11.6) @ m.Rz(40))]
    sqp = m.squat_poses(SQ)
    PARK = m.M_dock() @ m.REST
    def shinM(k, pose):
        sx, sy = m.SIDES[k]
        return np.diag([sx, sy, 1.0, 1.0]) @ m.Tr(m.XH, m.YH, 0) @ m.Rz(pose[0]) @ m.M_shin(pose[1], pose[2])
    def scene(nose=None, ang=0.0, sq=False, held=None, skip=(), phi=None, extra=()):
        Z = m.Tr(0, 0, -m.FLOOR - (SQ if sq else 0.0))
        it = [(n, M) for n, M, _ in m.robot(poses=sqp if sq else None, phi=phi, held=held, skip=skip, nose=nose, ang=ang)]
        if "L" not in skip:
            it.append(("cloth", PARK))
        if "R" not in skip:
            it.append(("mlpad", m.MIR @ PARK))
        return [(n, Z @ M) for n, M in it + bricks + list(extra)], Z
    PW, PH, W1, H2 = 890, 640, 1800, 1000
    F1 = lc.font(22, True)
    wpt = lambda M, p: (np.asarray(M) @ np.array([p[0], p[1], p[2], 1.0]))[:3]
    def panel(name, sc, cdir, dist, tgt, labels, fov=30):
        items, Z = sc
        cam = at(tgt, cdir, dist)
        im_ = Image.open(lc.shot(name, files, items, cam=cam, target=tgt, fov=fov, colours=COL, floor=0.0, spp=spp, size=(PW, PH))).convert("RGB")
        for txt, p in labels:
            a_ = nt.project(wpt(Z, p), cam, tgt, fov, (PW, PH))
            v_ = np.array([a_[0] - PW / 2, a_[1] - PH * 0.52])
            v_ = v_ / np.linalg.norm(v_) if np.linalg.norm(v_) > 30 else np.array([0.0, -1.0])
            nt.label(im_, F1, txt, a_, (a_[0] + v_[0] * 160, a_[1] + v_[1] * 130))
        return im_
    zq = m.FLOOR + SQ
    bask = (-10, 0, m.RIM - 8)
    hz = m.HT0 + 2
    tA = (18, 0, 40)
    scA = scene(nose="gripper", sq=True, phi=dict(FR=40.0), extra=[("gbrick", M_NOSE), ("brick_y", m.Tr(150, -70, zq) @ m.Rz(-50))])
    pA = panel(f"{m.PRE}_A.png", scA, (0.80, 0.52, 0.50), 640, tA, [
        ("gripper_chassis", wpt(M_NOSE, (NTP.PX, nt.PY, NTP.cf + 12))),
        ("gripper_leg (both front legs)", wpt(shinM("FL", sqp["FL"]), (-6, 0, -45))),
        ("gripper_leg", wpt(shinM("FR", sqp["FR"]), (-6, 0, -45))),
        ("basket", bask),
        ("duster (parked)", wpt(PARK, (8, m.DU0 + 12, hz)))])
    Msl = shinM("FL", sqp["FL"])
    scB = scene(nose="scoop", sq=True, skip=("L",), phi=dict(FL=m.PHI_T), held=dict(FL=[("duster", I4), ("cloth", I4)]), extra=[
        ("brick_y", M_NOSE @ m.Tr(NTP.xin() + 14, 6, NTP.zbot(NTP.xin() + 14) + nt.SCT + 0.3) @ m.Ry_up(nt.TILT) @ m.Rz(75)), ("brick_b", m.Tr(m.XE + 86, 24, zq) @ m.Rz(25))])
    pB = panel(f"{m.PRE}_B.png", scB, (0.72, 0.62, 0.50), 640, tA, [
        ("scoop", wpt(M_NOSE, (36, -22, NTP.zbot(36) + 4))),
        ("duster (in the left claw)", wpt(Msl, (8, m.DU0 + 8, hz))),
        ("basket", bask)])
    Msr = shinM("FR", m.DRAWN)
    scC = scene(nose="mop", skip=("R",), phi=dict(FR=m.PHI_T), held=dict(FR=[("mop_leg", I4), ("mlpad", I4)]), extra=[("mop_pad", M_NOSE)])
    pC = panel(f"{m.PRE}_C.png", scC, (0.76, -0.58, 0.50), 640, (18, 0, 36), [
        ("mop_chassis", wpt(M_NOSE, (36, 10, NTP.zw + NTP.PAD + 3))),
        ("mop_leg (in the right claw)", wpt(Msr, (2, m.MPY0 + 8, -m.TIB + 5))),
        ("gripper_leg", wpt(shinM("FL", m.DRAWN), (-6, 0, -45))),
        ("basket", bask)])
    tD = tuple(wpt(scA[1] @ M_NOSE, (NTP.x0 + 20, 0, NTP.zf + 16)))
    pD = panel(f"{m.PRE}_D.png", scA, (0.55, -0.72, 0.42), 340, tD, [
        ("gripper_chassis: MG92B, shaft down", wpt(M_NOSE, (NTP.XS0 + 8, nt.YS0, NTP.cf + 14))),
        ("moving jaw", wpt(M_NOSE, (NTP.PX + 28, nt.PY - 2, NTP.zf + 13))),
        ("fixed jaw", wpt(M_NOSE, (NTP.PX + 20, nt.FY0, NTP.zf + 7)))])
    # ---------------- every printed part once, laid flat roughly as it prints; tool parts first
    ORI = dict(tub=I4, lid=Rx(180), basket=I4, hip_bracket=Rx(90), thigh=m.Ry_up(-90), shin_rear=Rx(90), shin_claw=Rx(90), finger=Rx(90), finger_cap=Rx(-90),
               tool_duster_L=I4, tool_mop_leg_R=m.MIR, tool_gripper_chassis=I4, tool_gripper_chassis_finger=Rx(180), tool_gripper_chassis_cap=I4, tool_scoop=I4, tool_mop_chassis=I4,
               tpu_boot=I4, tpu_shoe=I4, tpu_fpad=m.Ry_up(-m.TOE))
    TOOLOF = dict(basket="BASKET", shin_claw="GRIPPER_LEG", finger="GRIPPER_LEG", finger_cap="GRIPPER_LEG", tool_duster_L="DUSTER", tool_mop_leg_R="MOP_LEG", tool_gripper_chassis="GRIPPER_CHASSIS",
                  tool_gripper_chassis_finger="GRIPPER_CHASSIS", tool_gripper_chassis_cap="GRIPPER_CHASSIS", tool_scoop="SCOOP", tool_mop_chassis="MOP_CHASSIS")
    by = {r[0]: r for r in m.PARTS}
    ext_ = {}
    for fn in by:
        P = m.mv(ORI[fn], V_[by[fn][1]])
        ext_[fn] = (P.min(0), P.max(0))
    order = sorted(by, key=lambda n: (n not in TOOLOF, -(ext_[n][1][0] - ext_[n][0][0]) * (ext_[n][1][1] - ext_[n][0][1])))
    lay, x, y, rowh, labels = [], 0.0, 0.0, 0.0, []
    for fn in order:
        lo, hi = ext_[fn]
        w, d = hi[0] - lo[0], hi[1] - lo[1]
        if x + max(w, 62.0) > 760 and x > 0:
            x, y, rowh = 0.0, y - rowh - 34.0, 0.0
        slot_ = max(w, 88.0 if fn in TOOLOF and len(fn) > 14 else 62.0)
        lay.append((by[fn][1], m.Tr(x + (slot_ - w) / 2 - lo[0], y - hi[1], -lo[2]) @ ORI[fn]))
        labels.append((fn, by[fn][2], (x + slot_ / 2, y - d - 5.0, 0.0)))
        x, rowh = x + slot_ + 14.0, max(rowh, d)
    ymin = y - rowh
    xmax = max(p_[0] for _, _, p_ in labels) + 50.0
    tgt = (xmax / 2 - 5, (ymin - 24.0) / 2 + 4, 0)
    k36 = 2 * math.tan(math.radians(18))
    dist = 1.04 * max(xmax / k36, (24.0 - ymin) * W1 / H2 / k36 / 0.94)
    cam = at(tgt, (0.0, -0.34, 0.94), dist)
    hi_light = {"key": {"type": "rectangle", "to_world": lc.T().look_at(origin=[tgt[0] + 300, tgt[1] - 500, 2600], target=[float(v) for v in tgt], up=[0, 1, 0]) @ lc.T().scale([900, 900, 1]),
                        "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [4.6, 4.5, 4.3]}}},
                "fill": {"type": "rectangle", "to_world": lc.T().look_at(origin=[tgt[0] - 500, tgt[1] + 300, 2600], target=[float(v) for v in tgt], up=[0, 1, 0]) @ lc.T().scale([500, 500, 1]),
                         "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [1.2, 1.2, 1.2]}}}}
    P2 = Image.open(lc.shot(f"{m.PRE}_flat.png", files, lay, cam=cam, target=tgt, fov=36, colours=COL, floor=0.0, spp=spp, size=(W1, H2), extra=hi_light)).convert("RGB")
    d2 = ImageDraw.Draw(P2)
    F2, F2b = lc.font(15), lc.font(17, True)
    for fn, q, p in labels:
        px, py = nt.project(p, cam, tgt, 36, (W1, H2))
        txt = f"{fn}  x{q}"
        w = d2.textlength(txt, font=F2)
        tool_ = TOOLOF.get(fn)
        if tool_:
            wt_ = d2.textlength(tool_, font=F2b)
            d2.rectangle((px - max(w, wt_) / 2 - 5, py - 3, px + max(w, wt_) / 2 + 5, py + 44), fill="#fffdf6", outline="#c01060", width=2)
            d2.text((px - wt_ / 2, py), tool_, fill="#c01060", font=F2b)
            d2.text((px - w / 2, py + 21), txt, fill="#161616", font=F2)
        else:
            d2.rectangle((px - w / 2 - 4, py - 2, px + w / 2 + 4, py + 22), fill="#f6f4f0")
            d2.text((px - w / 2, py), txt, fill="#161616", font=F2)
    CAPH = 34
    im = Image.new("RGB", (W1 + 40, 150 + 2 * (PH + CAPH) + 40 + H2 + 40), "#f6f4f0")
    d = ImageDraw.Draw(im)
    d.text((20, 14), "mini_lx16a: the mini robot on 12 LX-16A bus servos, printed set with the six tools of 2026-12-24", fill="#161616", font=lc.font(32, True))
    d.text((20, 60), f"{N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm standing, {N['g_empty']:.0f} g without a battery and without a nose tool. {len(m.PARTS)} STEP files, {N['n_print']} printed pieces. Basket {N['ml']:.0f} ml.", fill="#444", font=lc.font(20))
    d.text((20, 88), f"Heaviest set-up (nose gripper + duster + leg mop + full basket) {N['heavy']:.0f} g: knee {100 * N['knee_heavy'] / m.STALL:.0f} % of a {m.STALL:.0f} kg.cm stall in a trot. Nose tools: by hand, one M3. Duster, leg mop: self-parked.", fill="#444", font=lc.font(20))
    d.text((20, 116), "Tools: gripper_leg, gripper_chassis, scoop, basket, duster, mop_chassis, mop_leg. Yellow = bought duster strip, light blue = bought mop pads. Leads not drawn.", fill="#444", font=lc.font(20))
    caps = ["A  squat stance: gripper_chassis shut on a 2x4 brick on the floor; both front legs are grippers (right one open)", "B  squat stance: scoop on the nose rail, lip on the floor; duster held by the left claw",
            "C  walking stance: mop_chassis on the nose rail, mop_leg held by the right claw; duster parked on the far side", "D  gripper_chassis close up: one MG92B, fixed and moving jaw, brick between them"]
    for k_, (pim, cp) in enumerate(zip((pA, pB, pC, pD), caps)):
        px_, py_ = 20 + (k_ % 2) * (PW + 20), 150 + (k_ // 2) * (PH + CAPH)
        im.paste(pim, (px_, py_))
        d.text((px_ + 4, py_ + PH + 5), cp, fill="#222", font=lc.font(16))
    d.text((24, 150 + 2 * (PH + CAPH) + 8), "Every STEP file once, lying roughly as it is printed (x = pieces to print). Tool parts first, boxed and named in red. Black = TPU, not nylon.", fill="#222", font=lc.font(18))
    im.paste(P2, (20, 150 + 2 * (PH + CAPH) + 40))
    im.save(os.path.join(OUT, "assembly.png"))
    im.resize((1100, int(im.size[1] * 1100 / im.size[0])), Image.LANCZOS).save(os.path.join(TMP, "assembly_small.png"))
    # ---------------- PARTS.md
    W = []
    A = W.append
    A("# mini_lx16a: printable part set\n")
    A("The `r4_mini` idea rebuilt round the Hiwonder LX-16A / HX-20L bus servo (the concept was drawn for a 20 g Feetech servo, so this is a")
    A("redesign, not a rescale). Tool set changed 2026-12-24 to gripper_leg, gripper_chassis, scoop, basket, duster, mop_chassis, mop_leg. Generated by `print_sets/_src/mini_lx16a/mini_lx16a.py`; every number below was printed by that script.\n")
    A(f"STEP files: {'all re-imported as one valid solid each' if allok else 'SOME FAILED THE RE-IMPORT CHECK, see the table'}. Units mm.\n")
    A("## Printed parts\n")
    A("| File | Qty | Material | g each | Size mm | What it is | Print orientation |")
    A("|---|---|---|---|---|---|---|")
    for fn, q, mat, what, how, g, sz, n, v, ok in rows:
        A(f"| `{fn}.step` | {q} | {mat} | {g:.1f} | {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.0f} | {what}{'' if ok else ' **(re-import check failed)**'} | {how} |")
    A(f"\n{N['n_print']} pieces from {len(rows)} files, {N['g_print']:.0f} g at solid density (nylon {m.NYLON}, TPU {m.TPU} g/cm3).")
    A("Left and right: the hip bracket, thigh and rear shin are symmetric, so one file serves all four legs. The claw shin and finger are deliberately the SAME")
    A("part on both sides (a mirror image would need a mirror-image MG92B); the right claw is simply turned round, its horn facing the other way. Only the two leg tools")
    A("are handed (`_L`, `_R`): each tongue points back at its own holster. The two holsters and the nose tool rail are part of the tub.\n")
    GC, NR = R["grip_nose"], R["nose"]
    okw = lambda b: "ok" if b else "FAILED"
    dock_ok = {sd: not any(b for _, b in R["dock"][sd]) and not any(v for k, v in R["release"].items() if k.startswith(sd)) for sd in ("FL", "FR")}
    held_ok = not R["held"] and not any(R["held_stance"].values())
    A("## Tools\n")
    A("Exactly these; the hook, brush and wiper of the earlier set are gone. Chassis tools share the ONE nose rail (house dovetail: 9 mm root, 14 mm face, 4 mm deep), one at a time, each locked by one")
    A(f"M3 x {NTP.lock_len} into a captive nut. This set had no nose rail: it was ADDED, on a 7.5 mm pad on the tub's nose wall under the lid-screw boss; its nut slides in from the left.\n")
    A("| Tool | Files | Mounts | Fit and removal | Robot swaps it by itself? | Check |")
    A("|---|---|---|---|---|---|")
    A(f"| gripper_leg | `shin_claw`, `finger`, `finger_cap`, `tpu_shoe`, `tpu_fpad` (x2 each) | both front legs ARE grippers: thumb = shin, finger on an MG92B | built into the leg | always fitted | closes on a 2x4 brick at {R['phi_brick']:.1f} deg, opens {R['finger']:.0f} deg; pick-to-basket path {okw(not any(b for _, b in R['pick']))} |")
    A(f"| gripper_chassis | `tool_gripper_chassis`, `_finger`, `_cap` + one MG92B | nose rail | slide down the rail, M3 lock; lead over the nose and the lid's middle strip, down the 8 x 8 hole in the lid beside the basket, to a PWM header | no, by hand | squat stance: closes on a brick on the floor ahead of the nose, opens {GC['gap_open']:.0f} mm: {okw(GC['ok'] and NR['gripper']['ok'])} |")
    A(f"| scoop | `tool_scoop` | nose rail | slide down, M3 lock | no, by hand | squat stance: lip {R['scoop_lip']:.1f} mm above the floor; a front sole sweeps across the outer third of its mouth (y = 20 to 30; further in the hip bracket meets the tub): {okw(NR['scoop']['ok'] and not any(b for _, _, b in R['sweep']))} |")
    A(f"| basket | `basket` | lid window | drops in, lifts off | no, by hand | {N['ml']:.0f} ml, {N['bricks']} bricks |")
    A(f"| duster | `tool_duster_L` + bought microfibre strip or chenille sleeve | LEFT claw holds its wedge handle; parks in the left holster | the hip turns it into the holster | YES | docking and leaving: {okw(dock_ok['FL'])}; held: {okw(held_ok)} |")
    A(f"| mop_chassis | `tool_mop_chassis` + hook tape + microfibre pad | nose rail | slide down, M3 lock | no, by hand | walking stance: plate {R['mop_plate']:.1f} mm above the floor (= pad): {okw(NR['mop']['ok'])}. Do not squat with it on |")
    A(f"| mop_leg | `tool_mop_leg_R` + hook tape + pad | RIGHT claw holds its handle, pad beside the sole, level with it; parks in the right holster | the hip turns it into the holster | YES | docking and leaving: {okw(dock_ok['FR'])}; held: {okw(held_ok)} |")
    A("")
    A(f"Squat stance = body {NTP.SQ:.0f} mm lower with the feet where they stand; the nose gripper and the scoop work there, the chassis mop works in the walking stance.")
    A("Thinnest sections of the new parts, as designed: 1.6 mm cheeks beside the rail's lock hole and round the nut pockets, 2.25 mm under the horn arm in the moving jaw, 2.2 mm scoop floor (its lip is bevelled to 1 mm), 2.4 mm mop plates, 2.8 mm duster paddle; the tub's pad keeps 2 mm in front of and 2.9 mm behind the lock nut.\n")
    A("## Bought parts and fasteners\n")
    A("| Item | Qty | Where |")
    A("|---|---|---|")
    A("| Hiwonder LX-16A / HX-20L bus servo with both discs | 12 | hips, knees, ankles |")
    A("| MG92B (or MG90S) micro servo with its single-arm horn and horn screw | 2 | claw fingers; one 3-wire PWM lead each to the board |")
    A("| M2 screw for the LX-16A discs (size as the servo's discs need; ASSUMED M2 x 6, 4 per disc) | 96 | 8 per joint: hip bracket, thigh and shin onto the discs |")
    A("| M2 screw into the LX-16A case (as the servo needs; ASSUMED M2 x 8 self-tapping, positions ASSUMED) | 48 | 4 per servo: tub walls, cradle walls, thigh pads |")
    A("| M3 x 12 countersunk + M3 nut | 4 + 4 | lid onto the tub (nuts slide into the four bosses from outside) |")
    A("| M3 x 10 pan head | 4 | from under the belly through the board posts into the standoffs |")
    A("| M3 hex standoff, female-female, 22 mm | 4 | between the two boards |")
    A("| M3 x 6 pan head | 4 | second board onto the standoffs |")
    A("| M2 x 8 pan head + M2 nut | 6 + 6 | claw servo ears (2 per claw, nuts in side slots), finger cover (1 per claw, nut pressed into the finger's boss) |")
    A("| M3 x 8 pan head + M3 nut, thread-locked, left 0.3 mm loose | 2 + 2 | finger's far-side pivot, in line with the MG92B shaft (nut in a hex pocket inside the servo pocket) |")
    A("| MG92B with single-arm horn and horn screw | 1 | nose gripper (third PWM channel) |")
    A("| M3 x 12 pan head + M3 nut | 1 + 1 | nose rail lock, shared by the three nose tools (nut slid into the tub's pad from the left) |")
    A("| M2 x 8 pan head + M2 nut | 2 + 2 | nose gripper's servo ears |")
    A("| M2 x 6 pan head + M2 nut | 2 + 2 | nose gripper: cap and finger clamped round the horn |")
    A("| Microfibre strip about 10 x 120 mm, or a chenille sleeve | 1 | woven through the duster's three slots |")
    A("| Self-adhesive hook tape + microfibre pad, 64 x 35 mm and 24 x 30 mm | 1 + 1 | chassis mop, leg mop |")
    A("| LX-16A bus leads (3-wire, supplied with the servos) | 12 | ankle -> knee -> hip -> board, one chain per leg |\n")
    A("Servo count: 12 x LX-16A (one bus) + 2 x MG92B (PWM), + 1 x MG92B when the nose gripper is fitted. No magnets, springs or glue: the holsters latch by gravity over a sill.\n")
    A("## Joints: how each is held\n")
    A("- Hip, knee, ankle: LX-16A output disc on one side and its idler disc on the other, bracket bolted to both.")
    A("- Claw finger: MG92B horn on one side (horn arm trapped between the finger and `finger_cap`, as the femur plates on the present robot) and an M3 screw pivot on the")
    A("  far side, in line with the shaft, through the finger's far arm into a captive nut in the shin. Both sides held.\n")
    A("## Assembly order (proved with solids for one leg, see the checks)\n")
    for i, t_ in enumerate((
            "Tub: drop the four hip servos into their pockets (shaft end out), leads through the bay end-wall windows; four M2 case screws each (outer wall from outside, bay wall from inside the empty bay with a stubby driver).",
            "Main board on its posts, four M3 x 10 from under the belly into the standoffs; second board on the standoffs, four M3 x 6.",
            "Lid on, four M3 x 12 countersunk into nuts slid into the bosses. The lid clamps the hip servos.",
            "Each hip bracket: slide it sideways over the hip servo's two discs; four M2 into the top disc (heads sunk in the platform) and four into the bottom disc. Do this BEFORE the knee servo goes in: it covers the top screws.",
            "Knee servo: slide it into the cradle from the outer end, tail under the strap, lead out of the end window; four M2 through the cradle walls.",
            "Foot servo: slide it into the thigh's sleeve from the outer end, lead out of the end window; four M2 through the pads.",
            "Thigh: slide it over the knee servo's two discs; eight M2.",
            "Claw shin (two front legs): M3 nut into the hex pocket in the floor of the servo pocket; MG92B in, lead out of an inboard window; two M2 x 8 through the ears into nuts in the side slots. "
            "Press an M2 nut into the finger's boss. Slide the finger yoke over the head from outboard (its slot passes the spline). M3 x 8 pivot screw from the back. "
            "Centre the servo, horn onto the spline pointing down the finger's arm, horn screw; cover over the horn, one M2 x 8. Push on `tpu_shoe` and `tpu_fpad`.",
            "Shin (claw or rear): slide the fork up over the foot servo's two discs; eight M2. Push `tpu_boot` onto each rear peg.",
            "Leads: claw lead through the tunnel on the shin and the tunnel on the thigh, down the lid hole under the knee servo's tail. Bus leads chain ankle -> knee -> hip.",
            "Basket: drop its plug into the lid's window. Leg tools: weave the strip through the duster, stick hook tape and pad under the leg mop; hang each in its holster (duster left, leg mop right).",
            "Nose tools: M3 nut into the slot on the left of the tub's nose pad. Slide one tool down the rail until its cap sits on the rail's top, M3 x 12 through its back plate. "
            "Nose gripper first: MG92B up into the frame from below (shaft down), two M2 x 8 into nuts in the side slots; centre the servo, horn on, horn arm into the finger's pocket, cap under it, two M2 x 6.")):
        A(f"{i + 1}. {t_}")
    A("\n## Headline numbers and checks (script output, verbatim)\n")
    A("```")
    W.extend(lines)
    A("```\n")
    A("## Against `r4_claw_basket` on the same servo\n")
    W.extend(m.COMPARE(N, R))
    A("\n## Changes from the `r4_mini` concept\n")
    for t_ in ("Servo: LX-16A (45.2 x 24.7 x 32, 54 g, discs both sides) instead of the Feetech STS3032; every bracket redrawn. Claw servo: MG92B (PWM) instead of a 15th bus servo.",
               "Hip axes 131 x 72 mm apart (concept 124 x 68): the two hip servos of a pair lie tail to tail 3.6 mm apart with only a 3 mm stop between them, so the lid screws moved to four bosses outside the walls.",
               "Bay floor raised above the hip brackets' bottom arms, which sweep under the bay's corners; the board posts are screwed from under the belly into metal standoffs (no nut in plastic needed).",
               "Knee cradle has a strap over the servo's tail and the thigh is a sleeve round the foot servo, so neither servo is held by the ASSUMED case screws alone (they only stop it sliding out).",
               "Claw: finger is a yoke held on both sides (horn + M3 pivot); thumb and finger pads are push-on TPU socks; the finger's horn is trapped under a screwed cover, not screwed into plastic.",
               "Holster: the tongue is lowered 1.3 mm over a sill at the slot mouth (gravity latch) instead of resting loose; the holster grows out of the tub's lower side wall and prints with it.",
               "Tools (2026-12-24): duster (left) and leg mop (right) on the wedge handle replace the brush, wiper and hook; the right-hand tool is a true mirror image.",
               "Nose tool rail: dropped at first, ADDED BACK 2026-12-24 for the nose gripper, scoop and chassis mop (7.5 mm pad on the nose wall; it adds no length without a tool). The rear shins' tool rails stay dropped."):
        A(f"- {t_}")
    A("\n## What is assumed, what was checked, what was not\n")
    A("ASSUMED (all named parameters at the top of the script):")
    for t_ in ("LX-16A: case height between the disc faces 32 mm, shaft 11 mm from the near end, discs 20 mm x 3 mm standing 1.5 mm off the case, four M2 on a 14 mm circle in each disc, "
               "case screw positions 18 and 28 mm from the shaft on the centre line of each face, bus sockets near the tail. Only 45.2 x 24.7 mm and the mass are catalogue values.",
               "MG92B: horn arm's near face 7 mm above the case top (from `leg_concept.py`), the gear bump beside the casing, and which end the lead leaves (windows at both ends).",
               "Duster strip 1.5 g, leg mop pad 1.5 g, chassis mop pad 4 g, pad thickness 3 mm with its hook tape; nose gripper's horn arm 7 mm from the case top; where the board's third PWM header is.",
               "Boards 60 g with parts, standoffs 8 g, screws 30 g, leads 25 g. No battery in the mass. TPU 95A stretches over 0.5 mm snap beads.",
               "Torque: statics only, robot weight shared equally by the feet on the floor."):
        A(f"- {t_}")
    A("\nCHECKED with solids by the script: every STEP re-imported (one valid solid, volume matches); no shared volume between any two parts, servos, boards or docked tools in the stance; "
      "the three joint ranges of a claw leg and a rear leg (3 degree steps, one joint at a time from the stance); every part's way in during assembly; a 4 mm screwdriver path to every screw; "
      "the claw closing on a 2x4 brick; the pick-to-basket path with a brick held; the body shift for balance and the three standing legs at that shift; "
      "the hip turning each leg tool (duster, leg mop) into its holster, the claw letting go and lifting away, on both sides; "
      "each nose tool fitted, in the walking and the squat stance, against body and legs, with its lock screw's driver path; the nose gripper closing on a brick on the floor and opening; "
      "a front sole sweeping across the scoop's mouth; both leg tools held in the stance against each nose tool.\n")
    A("NOT CHECKED: nothing has been printed or fitted. Wall thicknesses are as designed (1.6 mm or more on structural parts, 1.6 mm or more on the tools, 1.4-1.5 mm on the TPU socks) but were not measured on the solids. "
      "Screws are not modelled as solids apart from the driver paths. Joint ranges were swept one joint at a time, not in combination. Strength, servo backlash, bus lead lengths and flexing, "
      "TPU grip, the gravity latch under vibration, walking with a held tool, whether the squat stance holds (statics only), the nose gripper's lead (path described, not modelled), how well a pad or cloth cleans, whether the scoop's lip seals on a real floor, and where the boards' connectors are (the side windows in the tub are placeholders).")
    open(os.path.join(OUT, "PARTS.md"), "w").write("\n".join(W) + "\n")
    print("wrote PARTS.md, assembly.png;", "ALL STEP FILES VALID" if allok else "STEP PROBLEMS")
