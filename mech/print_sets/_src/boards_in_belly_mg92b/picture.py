"""assembly.png: the whole robot from above-front, and every printed file laid out flat."""
import os, math
import numpy as np

def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

def layout(m, rows, gap=10.0, width=300.0):
    """One of each STEP file (drawn hand), lying on its largest face where that is simple, in rows."""
    bm = m["bm"]
    sol, col = {}, {}
    for n, s_, k, mat, names, *_ in rows:
        b = s_.val().BoundingBox()
        dims = (b.xlen, b.ylen, b.zlen)
        i = int(np.argmin(dims))             # thinnest direction goes up
        q = s_ if i == 2 else s_.rotate((0, 0, 0), (0, 1, 0), 90) if i == 0 else s_.rotate((0, 0, 0), (1, 0, 0), 90)
        b = q.val().BoundingBox()
        sol["lay_" + n] = q.translate((-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin))
        col["lay_" + n] = m["COL"].get(n, "#cfcbc2")
    order = sorted(sol, key=lambda n: -sol[n].val().BoundingBox().ylen)
    items, x, y, rowh = [], 0.0, 0.0, 0.0
    for n in order:
        b = sol[n].val().BoundingBox()
        if x + b.xlen > width:
            x, y, rowh = 0.0, y - rowh - gap, 0.0
        items.append((n, bm.Tr(x + b.xlen / 2, y - b.ylen / 2, 0)))
        x, rowh = x + b.xlen + gap, max(rowh, b.ylen)
    return sol, col, items, (width / 2, (y - rowh) / 2)

def render(path, s, rows, robot_items, spp, m, title, sub, cap):
    bm, lc = m["bm"], m["bm"].lc
    COL = m["COL"]
    files, info, pts = bm.meshes(s, pre=m["PRE"])
    t = (5, 0, 38)
    a = lc.shot(f"{m['PRE']}_a.png", files, m["scene_items"](), cam=at(t, m.get("cam", (0.78, 0.46, 0.52)), 760), target=t, fov=24, colours=COL, floor=0.0, spp=spp)
    sol, col, items, c = layout(m, rows)
    f2, _, _ = bm.meshes(sol, pre=m["PRE"] + "l")
    t = (c[0], c[1], 0)
    b = lc.shot(f"{m['PRE']}_b.png", f2, items, cam=at(t, (0.0, 0.50, 0.86), 1050), target=t, fov=24, colours=col, floor=0.0, spp=spp)
    lc.sheet(path, title, sub, [(a, cap[0]), (b, cap[1])], m["LEGEND"], cols=2)


def render6(path, m, s, rows, COL, LEGEND, TC, num, spp):
    """Six panels (tool set of 2026-12-24): every tool fitted and named, and all of them in the laid-flat view."""
    bm, lc, nt, N = m.bm, m.bm.lc, m.nt, m.NOSE
    Tr, Rz, MIRY, I4 = bm.Tr, bm.Rz, m.MIRY, np.eye(4)
    files, info, pts = bm.meshes(s, pre=m.PRE)
    for n in ("cloth", "lpad", "mop_pad"):
        lc.ROUGH[n] = 0.6
    pt = lambda M, x, y, z: (M @ np.array([x, y, z, 1.0]))[:3]
    def scene(fl, fr, rear, drop, body, tools):
        P = Tr(0, 0, -m.FLOOR - drop)
        it = [(n, P) for n in body] + [(n, P @ M) for n, M in tools]
        it += bm.leg_items(P, fl, bm.GROUPS_C) + bm.leg_items(P @ MIRY, fr, bm.GROUPS_C)
        return it + bm.leg_items(P @ np.diag([-1.0, 1.0, 1.0, 1.0]), rear, bm.GROUPS_S) + bm.leg_items(P @ np.diag([-1.0, -1.0, 1.0, 1.0]), rear, bm.GROUPS_S), P
    def shot(k, items, t, d, dist, labels):
        cam = at(t, d, dist)
        r = lc.shot(f"{m.PRE}_r{k}.png", files, items, cam=cam, target=t, fov=24, colours=COL, floor=0.0, spp=spp)
        return nt.label(r, cam, t, labels)
    claw = lambda P, q: pt(P @ m.CL(q), bm.XM + 6.0, 0.0, -bm.TIB + 22.0)
    W, C = m.WALK, m.CROUCH
    DOCKED = m.TOOLS + m.SOFT
    GRIP = ("grip_body", "grip_micro")
    xg = N.F + N.xs
    # 1 walking stance: both claws, basket, chassis gripper (finger open), duster and leg mop parked
    it, P = scene(W[:3] + (min(50.0, TC.get("finger_open", 50.0)),), W, W[:3], 0.0, m.BODY + GRIP + ("grip_finger_open",), DOCKED)
    zf = m.ZBU + m.WT + 0.05
    it += [("b_red", P @ Tr(-16, -10, zf) @ Rz(8)), ("b_yellow", P @ Tr(14, 12, zf) @ Rz(-5)), ("b_blue", P @ Tr(0, 0, zf + 11.6) @ Rz(60))]
    r1 = shot(1, it, (25, 0, 34), (0.80, 0.36, 0.36), 900,
              [("gripper_leg", claw(P, W), (60, 110)), ("gripper_leg", claw(P @ MIRY, W), (-130, 60)), ("basket", pt(P, 0, 24, m.RIM), (-40, -90)),
               ("gripper_chassis", pt(P, xg + 20, -8, N.ze + 3), (-170, 110)), ("duster (parked)", pt(P @ m.MD, m.XA0 + 4, m.YSTR, m.tk.ZSTRIP), (330, 20)),
               ("mop_leg (parked)", pt(P @ m.MDR, m.XA0 + 4, m.YSTR, m.tk.ZSTRIP), (-20, 215))])
    # 2 every printed file once, laid flat
    sol, col, items, c = layout(m.__dict__ | dict(COL=COL), rows, gap=16.0, width=330.0)
    f2, _, _ = bm.meshes(sol, pre=m.PRE + "l")
    names = dict(tool_L="duster", tool_R="mop_leg", grip_body="gripper_chassis: body", grip_finger="gripper_chassis: finger", scoop="scoop", mop_chassis="mop_chassis", basket="basket",
                 cshin="gripper_leg: claw shin", finger="gripper_leg: finger", dock="dock")
    lab, k = [], 0
    X_ = [M[0, 3] + sg * sol[n].val().BoundingBox().xlen / 2 for n, M in items for sg in (-1, 1)]
    Y_ = [M[1, 3] + sg * sol[n].val().BoundingBox().ylen / 2 for n, M in items for sg in (-1, 1)]
    xc, yc = (min(X_) + max(X_)) / 2, (min(Y_) + max(Y_)) / 2
    for n, M in items:
        if n[4:] in names:
            lab.append((names[n[4:]], (M[0, 3], M[1, 3], sol[n].val().BoundingBox().zlen), (150 if M[0, 3] < xc else -150, (-55, 55, -95, 95)[k % 4])))
            k += 1
    t2 = (xc, yc, 0)
    cam = at(t2, (0.0, 0.42, 0.90), max((max(X_) - min(X_)) * 2.9, (max(Y_) - min(Y_)) * 3.3))
    b = lc.shot(f"{m.PRE}_r2.png", f2, items, cam=cam, target=t2, fov=24, colours=col, floor=0.0, spp=spp)
    r2 = nt.label(b, cam, t2, lab)
    # 3 chassis gripper at work: crouch, a brick between the jaws
    it, P = scene(C, C, C[:3], m.DROP, m.BODY + GRIP + ("grip_finger",), DOCKED)
    it += [("b_red", Tr(xg + 8.2 + 15.9, 0, 0))]
    r3 = shot(3, it, (xg + 5, 0, 18), (0.86, -0.30, 0.62), 520,
              [("gripper_chassis", pt(P, xg - 30, 0, N.ZB + 3), (-60, -130)), ("its micro servo", pt(P, N.F + N.xb + 6, -6, N.zt + 14), (150, 60)),
               ("dock", pt(P, m.NX + 10, -14, m.ZTOP), (-190, 60)), ("gripper_leg", claw(P, C), (120, -70))])
    # 4 scoop: crouch
    xl = N.F + N.R0 + N.LIP
    it, P = scene(C, C, C[:3], m.DROP, m.BODY + ("scoop",), DOCKED)
    it += [("b_blue", P @ Tr(xl - 22, 14, N.tz + 2.0) @ Rz(25)), ("b_yellow", Tr(xl + 26, -12, 0) @ Rz(-35)), ("b_red", Tr(xl + 20, 40, 0) @ Rz(70))]
    r4 = shot(4, it, (xl - 50, 0, 22), (0.70, 0.52, 0.46), 640,
              [("scoop", pt(P, xl - 6, -30, N.tz + 12), (-110, 110)), ("basket", pt(P, 0, 24, m.RIM), (-60, -80)), ("gripper_leg", claw(P, C), (150, -40))])
    # 5 mops and duster at work, walking stance: both leg tools held upright on the floor (the checked floor-work poses)
    qd, qm = m.floor_pose(60.0, 2.0), m.floor_pose(40.0, m.PADL - 0.5)
    it, P = scene(qd + (m.tk.PHG,), qm + (m.tk.PHG,), W[:3], 0.0, m.BODY + ("mop_chassis", "mop_pad"), ())
    it += [(n, P @ m.CL(qd)) for n in m.TL + ("cloth",)] + [(n, P @ MIRY @ m.CL(qm)) for n in m.TR + ("lpad",)]
    r5 = shot(5, it, (95, 0, 28), (0.82, -0.30, 0.42), 720,
              [("mop_chassis", pt(P, N.F + N.R0 + N.MOPL - 8, 20, N.pz + 3), (40, 120)), ("duster", pt(P @ m.CL(qd), m.XA0 + 4, m.YSTR, m.tk.ZSTRIP), (110, -120)),
               ("mop_leg", pt(P @ MIRY @ m.CL(qm), m.XA0 + 4, m.YSTR, m.tk.ZSTRIP + 3), (-130, 100)), ("dock (empty)", pt(P, m.NX + 10, 14, m.ZTOP), (-200, -70))])
    # 6 self-swap with a nose tool fitted: the left claw has pulled the duster 8 mm down
    q = m.dock_path([8])[0]
    it, P = scene(tuple(q) + (m.tk.PHG,), W, W[:3], 0.0, m.BODY + GRIP + ("grip_finger",), tuple(x for x in DOCKED if x[0] not in m.TL + ("cloth",)))
    it += [(n, P @ m.CL(q)) for n in m.TL + ("cloth",)]
    r6 = shot(6, it, (N.F + 22, 20, 22), (0.50, 0.78, 0.36), 520,
              [("duster", pt(P @ m.CL(q), -8.0, -14.0, m.tk.ZB_H + 2), (120, 150)), ("gripper_leg", claw(P, q), (-190, 90)), ("gripper_chassis", pt(P, xg - 4, 0, N.zt + 22), (170, -130))])
    lc.sheet(path, "Boards in the belly, MG92B size: basket over both boards, dock under the nose, the six-tool set of 2026-12-24",
             [f"Tools: gripper_leg (both front claws), gripper_chassis, scoop, basket ({num['ml']:.0f} ml), duster (leg), mop_chassis and mop_leg. Standing {num['size'][0]:.0f} x {num['size'][1]:.0f} x {num['size'][2]:.0f} mm, "
              f"{num['tot']:.0f} g without a nose tool, {num['worst']:.0f} g at the heaviest.",
              f"{num['pieces']} printed pieces from {num['nfile']} files. 15 MG92B. Front knee {100 * num['tqc'] / bm.STALL:.0f} % of stall at the heaviest, in the crouch. Pink = bought soft parts (cloth, pads). CAD only, nothing printed."],
             [(r1, "Walking stance: gripper_leg x 2, basket, gripper_chassis\nChassis gripper on the dock's front rail; duster and leg mop parked in the dock."),
              (r2, "Every printed file once, laid flat\nMirror-image files (_B, _R / _L) are not repeated. Quantities are in PARTS.md."),
              (r3, f"gripper_chassis at work (crouch, body {m.DROP:.0f} mm down)\nOne micro servo shuts the finger on a 2x4 brick on the floor. Opens {TC['grip']['tip']:.0f} mm at the tips."),
              (r4, f"scoop (crouch)\nLip {TC['num']['lip']:.1f} mm above the floor, {TC['num']['wide']:.0f} mm wide. Same rail as the chassis gripper, one at a time."),
              (r5, "mop_chassis, duster, mop_leg (walking stance)\nPad plate on the floor ahead of the nose. Left claw: duster. Right claw: leg mop."),
              (r6, f"Self-swap of a leg tool, nose tool in place\nLeft claw shut on the duster's handle, pulled 8 of {m.TRAVEL} mm down out of its socket.")],
             LEGEND, cols=2)
