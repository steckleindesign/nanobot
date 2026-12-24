"""assembly.png: six panels. Every tool of the set is shown fitted and labelled by name, and all printed files laid flat."""
import os, math
import numpy as np
import tool6

def at(target, d, dist):
    d = np.asarray(d, float)
    return tuple(np.asarray(target, float) + dist * d / np.linalg.norm(d))

def layout(m, rows, gap=10.0, width=300.0):
    """One of each STEP file (drawn hand), lying on its largest face where that is simple, in rows."""
    bm = m["bm"]
    sol, col, where = {}, {}, {}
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
        where[n[4:]] = (x + b.xlen / 2, y - b.ylen / 2, b.zlen)
        x, rowh = x + b.xlen + gap, max(rowh, b.ylen)
    return sol, col, items, (width / 2, (y - rowh) / 2), where

def render(path, s, rows, robot_items, spp, m, title, sub):
    bm, lc, COL, NS = m["bm"], m["bm"].lc, m["COL"], m["NOSE"]
    Tr, Rz = bm.Tr, bm.Rz
    files, info, pts = bm.meshes(s, pre=m["PRE"])
    P0 = Tr(0, 0, -m["FLOOR"])
    cen = lambda n, M=None, d=(0, 0, 0): ((P0 if M is None else M) @ np.append(info[n][3], 1.0))[:3] + np.array(d, float)
    FL = lambda q: P0 @ m["CL"](q[:3])
    FR = lambda q: P0 @ m["MIRY"] @ m["CL"](q[:3])
    def shot(name, items, cam, t, lab, fl=files, colours=COL):
        f = lc.shot(f"{m['PRE']}_{name}.png", fl, items, cam=cam, target=t, fov=24, colours=colours, floor=0.0, spp=spp)
        return tool6.annotate(f, cam, t, 24, lab)
    BODY, TOOLS, SETS, WALK = m["BODY"], m["TOOLS"], dict(m["NOSE_SETS"]), m["WALK"]
    bx = NS.xp + 26.4
    gopen = tuple("gfinger_o" if n == "gfinger" else n for n in SETS["gripper_chassis"])
    # 1 whole robot, gripper_chassis open over a brick, both leg tools parked
    t = (20, 0, 32)
    c = at(t, (0.80, 0.42, 0.48), 760)
    it = robot_items(body=BODY + gopen) + [("brick", Tr(bx, 0.05, 0))]
    r1 = shot("r1", it, c, t, [("gripper_chassis", cen("grip", d=(22, 0, -20)), (40, 130)), ("gripper_leg (claw)", cen("cshin", FL(WALK), d=(0, 0, -22)), (150, 120)), ("gripper_leg (claw)", cen("cshin", FR(WALK), d=(0, 0, -22)), (-170, 110)),
                               ("basket", cen("basket", d=(0, 0, 14)), (-60, -150)), ("duster (parked in its holster)", cen("cloth", P0 @ m["MS"]), (170, -120))])
    # 2 every printed file laid flat
    sol, col, items, cxy, where = layout(dict(m, COL=COL), rows)
    f2, _, _ = bm.meshes(sol, pre=m["PRE"] + "l")
    t = (cxy[0], cxy[1], 0)
    c = at(t, (0.0, 0.50, 0.86), 1050)
    LAB = m["LAYLAB"]
    r2 = shot("r2", items, c, t, [(text, where[n], d) for n, (text, d) in LAB.items() if n in where], fl=f2, colours=col)
    # 3 scoop on the nose, the left claw holds the duster
    qd = m["QD"]
    it = robot_items(fl=qd, tools=TOOLS[3:], body=BODY + SETS["scoop"], held=m["LEFT"]) + [("brick", Tr(NS.XA + 22, 6, 3.6) @ Rz(25)), ("brick", Tr(NS.XA + 68, -16, 0) @ Rz(-30))]
    t = (62, 18, 22)
    c = at(t, (0.72, 0.55, 0.42), 470)
    r3 = shot("r3", it, c, t, [("scoop", cen("scoop", d=(24, -18, -16)), (-150, 110)), ("duster (cloth on its paddle)", cen("cloth", FL(qd)), (150, 100)), ("gripper_leg holding the duster", cen("cshin", FL(qd), d=(0, 0, -5)), (190, -110)),
                               ("basket", cen("basket", d=(0, 0, 14)), (-80, -110))])
    # 4 mop_chassis on the nose, the right claw stands on the mop_leg
    qm = m["QM"]
    it = robot_items(fr=qm, tools=TOOLS[:3], body=BODY + SETS["mop_chassis"], held_r=m["MOPS"])
    t = (62, -18, 22)
    c = at(t, (0.72, -0.55, 0.42), 470)
    r4 = shot("r4", it, c, t, [("mop_chassis (pad under its plate)", cen("mopc", d=(20, 16, -20)), (150, 120)), ("mop_leg (pad under the sole)", cen("mpad", FR(qm)), (-160, 100)), ("gripper_leg holding the mop_leg", cen("cshin", FR(qm), d=(0, 0, -5)), (-200, -110)),
                               ("basket", cen("basket", d=(0, 0, 14)), (70, -110))])
    # 5 parking the duster
    qp = m["QP"]
    it = robot_items(fl=qp, tools=TOOLS[3:], held=m["LEFT"])
    t = (28, 48, 28)
    c = at(t, (0.10, 0.84, 0.52), 400)
    r5 = shot("r5", it, c, t, [("duster", cen("cloth", FL(qp)), (-150, 110)), ("holster", cen("holster_L", d=(0, 8, -12)), (190, 90)), ("gripper_leg", cen("cshin", FL(qp)), (-150, -150))])
    # 6 gripper_chassis closed on a brick
    it = robot_items(body=BODY + SETS["gripper_chassis"]) + [("brick", Tr(bx, 0.05, 0))]
    t = (NS.xp + 10, 0, 20)
    c = at(t, (0.80, 0.42, 0.42), 310)
    r6 = shot("r6", it, c, t, [("gripper_chassis: fixed jaw", (NS.xp + 36, -10, 9), (-130, 120)), ("moving finger", (NS.xp + 36, 9.5, 8), (190, 80)), ("its micro servo", cen("gmicro", d=(0, 8, 6)), (210, -60)),
                               ("lead clip", (NS.XN + 5, -15, NS.R1 - 4 - m["FLOOR"]), (-150, -80)), ("M3 rail lock", cen("nlock"), (-60, -150))])
    lc.sheet(path, title, sub,
             [(r1, "1 Whole robot with the gripper_chassis fitted\nOpen over a brick on the floor; duster parked left (the mop_leg is parked on the far side, see panel 4)."),
              (r2, "2 Every printed file, one of each hand, laid flat\nTools labelled. Soft bought parts (cloth strip, two pads) are not printed and not shown here."),
              (r3, "3 Scoop fitted; the left claw holds the duster\nThe duster's paddle hangs under the claw; the right claw or the walk pushes things over the scoop's lip."),
              (r4, "4 Mop_chassis fitted; the right claw stands on the mop_leg\nSeen from the right. Orange = bought microfibre (pads, cloth)."),
              (r5, "5 Parking the duster\nThe hip swings back and pushes the arc tongue into the arc pocket; a magnet holds it home."),
              (r6, "6 Gripper_chassis closed on a LEGO 2x4 on the floor\nDrawn standing stance: no crouch needed.")], m["LEGEND"], cols=2)
