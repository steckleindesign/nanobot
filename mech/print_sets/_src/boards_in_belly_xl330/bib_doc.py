"""assembly.png and PARTS.md for the boards_in_belly_xl330 print set. Called by boards_in_belly_xl330.py after the checks and the STEP export."""
import os, math
import numpy as np
import kit


def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])


def picture(m, s, files, info, N, spp):
    """Six panels; every one of the six tools is shown fitted and named, and all of them again in the laid-flat view."""
    b, lc, Tr, Rz, Ry_up, nt, NOSE = m.b, m.lc, m.Tr, m.Rz, m.Ry_up, m.nt, m.NOSE
    P = Tr(0, 0, -m.FLOOR)
    PC = Tr(0, 0, -m.FLOOR - m.DROP)                                                 # crouch
    MIR = np.diag([1.0, -1.0, 1.0, 1.0])
    at = b.at
    pt = lambda M, x, y, z: (M @ np.array([x, y, z, 1.0]))[:3]
    zf = m.ZIN + 0.05
    bricks = [("b_red", P @ Tr(-28, -12, zf) @ Rz(8)), ("b_yellow", P @ Tr(8, -16, zf) @ Rz(-5)), ("b_blue", P @ Tr(26, 10, zf) @ Rz(92)), ("b_yellow", P @ Tr(-14, 12, zf) @ Rz(3)),
              ("b_red", P @ Tr(-2, -2, zf + 11.6) @ Rz(40)), ("b_blue", P @ Tr(-30, 4, zf + 11.6) @ Rz(-70)), ("b_yellow", P @ Tr(22, -8, zf + 11.6) @ Rz(15)), ("b_red", P @ Tr(4, 14, zf + 23.2) @ Rz(-20))]
    GRIP = ("grip_body", "grip_micro")
    crouch = (m.SPLAY, m.A_C, 90.0 + m.A_C, 0.0)
    def shot(k, items, t, d, dist, labels):
        cam = at(t, d, dist)
        r = lc.shot(f"{m.PRE}_r{k}.png", files, items, cam=cam, target=t, fov=24, colours=m.COLOURS, floor=0.0, spp=spp)
        return nt.label(r, cam, t, labels)
    claw = lambda M, q: pt(M @ m.CL(q), m.XM + 6.0, 0.0, -m.TIB + 22.0)
    # 1 whole robot, walking stance, chassis gripper on the dock's rail, duster and leg mop parked
    it = m.robot(fl=(m.SPLAY, m.A0, m.PSI0, 50.0), extra=m.SOFT + GRIP) + [("grip_finger_open", P)] + bricks
    xg = NOSE.F + NOSE.xs
    r1 = shot(1, it, (25, 0, 38), (0.80, 0.36, 0.36), 960,
              [("gripper_leg", claw(P, m.WALK), (60, 110)), ("gripper_leg", claw(P @ MIR, m.WALK), (-130, 60)), ("basket", pt(P, 0, 30, m.RIM), (-40, -90)),
               ("gripper_chassis", pt(P, xg + 20, -8, NOSE.ze + 3), (-170, 110)), ("duster (parked)", pt(m.M_D, m.BARX1 - 2, m.BYC, m.WZ0 - m.FLOOR), (330, 20)),
               ("mop_leg (parked)", pt(MIR @ m.M_D, m.MPX0 + 8, m.BYC, -m.TIB - m.FLOOR), (-20, 215)),
               ("tooling camera", pt(P, m.MAST.ct[0] + 4, 0, m.MAST.ct[2] - 4), (330, -40)), ("navigation camera", pt(P, m.MAST.cn[0] + 5, 0, m.MAST.zn), (260, -30))])
    # 2 every printed piece, laid flat
    L = kit.Layout(info, m.mv)
    lie = Ry_up(90.0)
    L.put("tub", -200, 140); L.put("deck", -25, 140); L.put("scoop", 105, 150); L.put("mop_chassis", 255, 140); L.put("mast", 300, 20); L.put("pi_frame", 330, -90); L.put("pi_spacer", 300, -165); L.put("pi_spacer", 330, -165)
    L.put("basket", -210, 20); L.put("dock", -105, 20, Rz(90)); L.put("duster", -45, 20); L.put("mop_leg_R", 10, 20); L.put("grip_body", 105, 20); L.put("grip_finger", 195, 20)
    for i, R in enumerate((np.eye(4), np.eye(4), MIR, MIR)):
        L.put("coxa", -180 + 42 * i, -90, R); L.put("link", 0 + 46 * i, -90, R)
    L.put("cshin", -160, -165, lie); L.put("cshin", -70, -165, lie @ MIR); L.put("shin", 20, -165, lie); L.put("shin", 110, -165, lie @ MIR)
    L.put("finger", -165, -225, lie); L.put("finger", -105, -225, lie @ MIR); L.put("cap", -50, -225, Rx(90)); L.put("cap", -5, -225, Rx(90) @ MIR)
    L.put("shoe", 35, -225); L.put("shoe", 60, -225, MIR); L.put("fpad", 90, -225, lie); L.put("fpad", 122, -225, lie); L.put("boot", 155, -225); L.put("boot", 180, -225)
    r2 = shot(2, L.items, (60, -60, 0), (0.0, 0.42, 0.90), 1900,
              [("scoop: tray", (120, 150, 30), (70, 95)), ("mop_chassis", (255, 140, 30), (-40, 95)), ("basket", (-210, 20, 40), (-30, 80)), ("dock", (-105, 20, 20), (0, 75)),
               ("duster", (-45, 20, 15), (-15, -60)), ("mop_leg", (10, 20, 15), (25, 62)), ("gripper_chassis (body, finger)", (150, 20, 10), (-60, 100)),
               ("gripper_leg x 2 (claw shin, finger, cap, shoe, pad)", (-115, -165, 15), (-150, -40)), ("camera mast", (300, 20, 30), (-150, 90)), ("Pi frame, spacers", (330, -90, 5), (-60, -70))])
    # 3 chassis gripper at work: crouch, a brick between the jaws
    body = m.MY_BODY + m.SOFT + GRIP + ("grip_finger",)
    it = b.robot_items(fl=crouch, fr=crouch, rear=crouch[:3], dz=-m.FLOOR - m.DROP, body=body) + [("b_red", PC @ Tr(xg + 8.2 + 15.9, 0, m.FLOOR + m.DROP))]
    r3 = shot(3, it, (128, 0, 18), (0.86, -0.30, 0.62), 520,
              [("gripper_chassis", pt(PC, xg - 10, 0, NOSE.zt + 25), (-60, -120)), ("its micro servo", pt(PC, NOSE.F + NOSE.xb + 6, -6, NOSE.zt + 14), (-190, -10)),
               ("dock", pt(PC, m.NX + 14, -18, -6), (-170, 110)), ("gripper_leg", claw(PC, crouch), (120, -60))])
    # 4 scoop: sweep stance (crouch, left front foot lifted), the left leg mid stroke behind a brick, one brick already in the tray
    SW = N["sweep"]
    xl = m.LIPX
    qs = tuple(SW["pic"]["q"]) + (0.0,)
    cq_ = lambda th: (th, m.A_C, 90.0 + m.A_C, 0.0)
    D = lambda sx, sy: PC @ np.diag([float(sx), float(sy), 1.0, 1.0])
    def sweep_items(body, fl):
        return ([(n, PC) for n in body] + b.leg_items(PC, fl, b.GROUPS_C) + b.leg_items(D(1, -1), cq_(m.SW_FR), b.GROUPS_C)
                + b.leg_items(D(-1, 1), cq_(m.SW_RL), b.GROUPS_S) + b.leg_items(D(-1, -1), cq_(m.SW_RR), b.GROUPS_S))
    bx, by = SW["pic"]["brick"]
    it = sweep_items(m.MY_BODY + m.SOFT + ("scoop",), qs) + [("b_blue", PC @ Tr(xl + 22, 14, NOSE.tz + 2.0) @ Rz(80)), ("b_red", Tr(bx, by, 0))]
    r4 = shot(4, it, (xl - 25, 60, 12), (0.50, 0.66, 0.56), 600,
              [("scoop: tray", pt(PC, xl + 30, 20, NOSE.tz + 12), (150, 40)), ("front leg sweeping", claw(PC, qs), (-170, -150)),
               ("lip", pt(PC, xl, 112, NOSE.tz + 2), (150, 120)), ("right front foot forward", claw(D(1, -1), cq_(m.SW_FR)), (-120, -160))])
    # 5 mops and duster: walking stance, mop_chassis on the dock's rail; the left claw holds the duster, the right the leg mop on the floor
    al = math.degrees(math.asin((m.FLOOR + m.TIB - (m.PADL - 0.5) - m.KZ) / m.FEM))
    qd, qm = (62.0, 18.0, 62.0), (40.0, al, 90.0 + al)
    body = tuple(n for n in m.MY_BODY if n not in ("duster_d", "mopleg_d")) + ("mop_chassis", "mop_pad")
    it = b.robot_items(fl=qd + (m.PHI_T,), fr=qm + (m.PHI_T,), rear=(m.SPLAY, m.A0, m.PSI0), dz=-m.FLOOR, body=body)
    it += [("duster", P @ m.CL(qd)), ("cloth", P @ m.CL(qd)), ("mop_leg", P @ MIR @ m.CL(qm)), ("lpad", P @ MIR @ m.CL(qm))]
    r5 = shot(5, it, (95, 0, 30), (0.82, -0.30, 0.42), 760,
              [("mop_chassis", pt(P, NOSE.F + NOSE.R0 + NOSE.MOPL - 8, 20, NOSE.pz + 3), (40, 120)), ("duster", pt(P @ m.CL(qd), m.DBX0 + 4, m.BYC, -m.TIB - 6), (90, -110)),
               ("mop_leg", pt(P @ MIR @ m.CL(qm), m.MPX0 + 6, m.BYC, -m.TIB + 2), (-120, 100)), ("dock (empty)", pt(P, m.NX + 14, 18, -6), (130, 20))])
    # 6 tool change with a nose tool fitted
    q = m.dock_path([8.0])[0]
    body = tuple(n for n in m.MY_BODY if n != "duster_d") + ("lpad_d",) + GRIP + ("grip_finger",)
    it = b.robot_items(fl=(q[0], q[1], q[2], m.PHI_T), fr=m.WALK, rear=(m.SPLAY, m.A0, m.PSI0), dz=-m.FLOOR, body=body) + [("duster", P @ m.CL(q)), ("cloth", P @ m.CL(q))]
    r6 = shot(6, it, (118, 14, 24), (0.80, -0.48, 0.30), 470,
              [("duster", pt(P @ m.CL(q), m.DBX0 + 5, m.BYC - 5, m.WZ0 + 4), (-150, 90)), ("gripper_leg", claw(P, q), (170, 60)), ("mop_leg (parked)", pt(P @ MIR @ m.M_D, -12, m.BYC, -m.TIB + 3), (-170, 40)),
               ("gripper_chassis", pt(P, xg, 0, NOSE.zt + 20), (40, -130)), ("dock", pt(P, m.NX + 12, -16, -5), (-200, -60))])
    # 7 electronics, CUT-AWAY: tub, deck, basket, dock and mast cut in half on the centre plane (far half kept), legs left out
    E = N["eyes"]
    it = [(n, P) for n in tuple(c + "_cut" for c in m.CUTS) + ("board", "pillars", "pi_frame", "pi1", "pi2", "pi_spacers", "cam_nav", "cam_tool", "rib_nav", "rib_tool", "pi_leads")]
    zr = sum(m.MAST.slot) / 2
    r7 = shot(7, it, (20, 0, 32), (0.22, 0.86, 0.46), 470,
              [("main board", pt(P, -42, 28, m.BZ + m.PCB), (90, 150)), ("Pi (navigation)", pt(P, -25, 14, m.PIZ1 + 1), (-200, 60)), ("Pi (tooling)", pt(P, -5, 10, m.PIZ2 + 2), (-170, -150)),
               ("navigation camera", pt(P, m.MAST.cn[0] + 4, 6, m.MAST.zn), (140, 60)), ("tooling camera", pt(P, m.MAST.ct[0] + 3, 6, m.MAST.ct[2] - 3), (140, -60)),
               ("ribbon (tooling)", pt(P, 58.5, 5, 45), (230, -110)), ("ribbon (navigation)", pt(P, 70, 5, zr), (100, 150)), ("Pi leads to the main board", pt(P, 6, 19.5, 0), (60, 190)),
               ("basket (cut)", pt(P, -30, 0, m.RIM - 8), (30, -90))])
    # 8 the tooling camera's field of view over the work area: sweep stance, scoop fitted, a brick 30 mm behind the lip
    it = sweep_items(m.MY_BODY + m.SOFT + ("scoop", "cone"), tuple(SW["paths"][m.SW_Y[1]][0]["q"]) + (0.0,)) + [("b_red", Tr(xl - 30, m.SW_Y[1], 0))]
    r8 = shot(8, it, (150, 20, 20), (0.45, 0.62, 0.64), 800,
              [("tooling camera", pt(PC, m.MAST.ct[0], 0, m.MAST.ct[2]), (-150, -60)), ("navigation camera", pt(PC, m.MAST.cn[0] + 4, 0, m.MAST.zn), (-190, 40)),
               ("field of view on the floor", (xl + 60, -50, 2), (60, 120)), ("scoop: tray", pt(PC, xl + 30, 110, NOSE.tz + 12), (170, 60))])
    tq = N["tq_heaviest"]
    lc.sheet(os.path.join(m.OUT, "assembly.png"), "Boards in the belly, XL330 size: basket over both boards, dock under the nose, the six-tool set of 2026-12-24",
             [f"Tools: gripper_leg (both front claws), gripper_chassis, scoop, basket ({N['cav']:.0f} ml), duster (leg), mop_chassis and mop_leg. Standing {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm, "
              f"{N['mass']:.0f} g empty, {N['worst']:.0f} g at the heaviest.",
              f"{N['pieces']} printed pieces from {len(m.PRINTED)} files. 12 XL330-size servos + 3 micro servos, 1 main board, 2 Pi Zero 2 W, 2 AI Cameras. Front knee {100 * tq[2] / b.RATED_KNEE:.0f} % of stall in a trot. CAD only, nothing printed."],
             [(r1, "Walking stance: gripper_leg x 2, basket, gripper_chassis\nChassis gripper on the dock's front rail; duster and leg mop parked in the dock."),
              (r2, "Every printed piece, laid flat\nNear row: tub, deck, scoop (tray only), chassis mop. Then basket, dock, leg tools, gripper; legs; claws."),
              (r3, f"gripper_chassis at work (crouch, body {m.DROP:.0f} mm down)\nOne micro servo shuts the finger on a 2x4 brick on the floor. Opens {N['grip_gap'][0]:.0f} mm at the tips."),
              (r4, f"scoop: tray only, the LEFT FRONT LEG sweeps (crouch, three feet down)\nThe foot pushes a 2x4 brick forward over the lip into the tray; no finger, no servo. Support margin {SW['margin']:.0f} mm."),
              (r5, "mop_chassis, duster, mop_leg (walking stance)\nPad plate on the floor ahead of the nose. Left claw: duster. Right claw: leg mop."),
              (r6, f"Self-swap of a leg tool, nose tool in place\nLeft claw shut on the duster's handle, pulled 8 of {m.PULL:.0f} mm down out of its socket."),
              (r7, f"Electronics, cut-away on the centre plane (legs left out)\nOne main board, two Pi Zero 2 W stacked on a frame, two AI Cameras on the mast. Ribbons {N['rib_len']['rib_nav']:.0f} / {N['rib_len']['rib_tool']:.0f} mm."),
              (r8, f"Tooling camera's field of view (yellow), crouch, scoop fitted\nLens {E['tool_h'] - m.DROP:.0f} mm up, {E['tilt']:.0f} deg down: sees {100 * E['mouth'][1]:.0f} % of the scoop's sweep area, {100 * E['jaws'][1]:.0f} % between the gripper's jaws.")],
             [("tub", m.COLOURS["tub"]), ("deck", m.COLOURS["deck"]), ("basket", m.COLOURS["basket"]), ("dock", m.COLOURS["dock"]), ("leg tools", m.TOOLC), ("nose tools", m.NOSEC), ("bought soft parts", m.SOFTC),
              ("hip bracket", m.COLOURS["coxa"]), ("thigh", m.COLOURS["link"]), ("shin / claw shin", m.COLOURS["shin"]), ("finger", m.COLOURS["finger"]), ("servos", m.COLOURS["hip"]), ("micro servo", m.COLOURS["micro"]), ("Pi", m.PIC), ("camera", m.CAMC), ("camera ribbon", m.RIBC), ("mast, Pi frame", m.EPC),
              ("lead keep-out", m.COLOURS["plug_hip"]), ("boards", m.COLOURS["board2"]), ("TPU", m.COLOURS["shoe"])], cols=2)
    print("assembly.png written")


def parts_md(m, rows, N, LOG):
    b = m.b
    ok = lambda x: "clear" if not x else f"**NOT CLEAR: {x}**"
    R, SW, E = N["rake_num"], N["sweep"], N["eyes"]
    L = [f"# {m.SLUG}: printed parts for the boards-in-the-belly robot, Dynamixel XL330 size", "",
         "Generated by `print_sets/_src/boards_in_belly_xl330/boards_in_belly_xl330.py`. CAD only: nothing here has been printed or fitted. "
         "Legs, claws and every servo fit come from the shared base `_src/base_xl330` (see its README for the servo sources); tub, deck, basket, dock and tools are this set's own; the three nose tools are in `nosetools.py` (shared with the lx16a and mg92b sets of this design). Tool set as the owner fixed it on 2026-12-24: see *Tools*.", "",
         "## Printed parts", "", "| File | Qty | Material | What it is | Size mm | g each | Print orientation (FDM; MJF needs none) |", "|---|---|---|---|---|---|---|"]
    for fname, n, hand, k, mat, what, how, g, d in rows:
        L.append(f"| `{fname}.step` | {k} | {mat} | {what} | {d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f} | {g:.1f} | {how} |")
    L += ["", f"{N['pieces']} pieces from {len(rows)} files, {N['printed']:.0f} g solid. `_L` is the hand drawn for the FRONT LEFT leg (it also fits rear right), `_R` its mirror image (front right, rear left); "
          "the XL330 case is symmetric about its length, so a mirrored part fits a real servo. `mop_leg_R` is mirror-handed for the right claw and the right socket; `duster_L` is for the left. Of the three nose tools only ONE is on the robot at a time.", "",
          "## Thinnest section of each part", "", "| Part | Known by construction | Wall probe (3000 rays in from the surface, parallel faces only) |", "|---|---|---|"]
    seen = set()
    for fname, n, hand, k, mat, what, how, g, d in rows:
        if n in seen:
            continue
        seen.add(n)
        w, at, sh = N["wall"][n]
        L.append(f"| {fname.replace('_L', '_L / _R') if hand else fname} | {m.KNOWN.get(n, '-')} | {w:.2f} mm at {at}; {100 * sh:.1f} % of the surface under 1.6 |")
    L += ["", "Every part is at least 2 mm in each direction and 10 mm long (smallest: `tpu_fpad`, 2.0 x 25.4 x 25). Probe readings under 1.6 mm are listed as found; see the notes under *Not checked*.", "",
          "## Servos", "",
          "- 12 leg servos, XL330 / XC330 size: 4 strong ones at the KNEES (drawn and rated as XL330-M288, 5.3 kg.cm stall at 5 V), 8 x XL330-M077 at hips and ankles.",
          "- 1 more MG92B-size micro servo in the chassis gripper (it travels with the tool; its lead is tied to the tool's rib and runs over the nose to the deck's front lead hole). The scoop has no servo: a front leg does the sweeping.",
          "- 2 micro servos, MG92B size, one per claw finger (PWM, own 3-wire lead). An XL330 is not better there: it is 20 mm wide against 12 and would widen the claw's housing.",
          "- Every leg joint is held on both sides: horn on one face, the ROBOTIS X330 idler on the other (12 idler sets, ASSUMED bought). The finger turns on the micro servo's horn and a printed journal in the cheek.", "",
          "## Fasteners and bought parts", "", "| Item | Qty | Where |", "|---|---|---|",
          "| M2 x 6 pan head tapping screw | 48 | plate onto a horn: 4 per joint, 12 joints |",
          "| M2 x 8 pan head tapping screw | 48 | plate and boss onto an idler: 4 per joint |",
          "| M2 x 10 pan head tapping screw | 32 | servo cases: hips 2 each from below, knees 4 each through the cradle, ankles 2 each on the horn side |",
          "| M2 x 12 pan head tapping screw | 8 | ankle servo cases, idler side, 2 each |",
          "| M2 x 10 machine screw + M2 nut | 4 + 4 | finger servo ears, 2 per claw (loose nut under the ear, reached through the open pocket) |",
          "| M2 x 8 machine screw + M2 nut | 2 + 2 | pocket cap, 1 per claw (nut in a slot beside the thumb) |",
          "| M3 x 10 countersunk + M3 nut | 4 + 4 | deck ring onto the tub (nuts in side slots) |",
          "| M3 x 8 pan head | 4 | from under the belly through posts and main board into the standoffs (heads sunk) |",
          "| M3 standoff, 12 mm, female-female | 4 | between the boards |",
          "| M3 x 6 | 4 | Pi frame onto the standoffs |",
          "| M2.5 x 10 pan head + M2.5 nut | 4 + 4 | Pi stack: from above through upper Pi, spacer, lower Pi into nuts pressed in the frame's pockets |",
          "| M2 x 8 + M2 nut | 8 + 8 | two cameras, 4 each, from the front into nuts in the mast's rear pockets |",
          "| M3 x 14 socket head | 1 | camera mast: REPLACES the deck's front M3 x 10 countersunk screw (same nut in the tub) |",
          "| Raspberry Pi Zero 2 W (no 40-pin header fitted) | 2 | navigation (lower), tooling (upper) |",
          "| Raspberry Pi AI Camera with its 200 mm 22-way ribbon | 2 | mast: navigation (upright), tooling (inclined plate) |",
          "| M3 x 18 pan head + M3 nut | 1 + 1 | dock alone on the nose rail (nut dropped into the nose's slot from above; head on the dock's front rail) |",
          "| M3 x 25 pan head | 1 | INSTEAD of the M3 x 18 when a nose tool rides on the dock's front rail: through tool, dock and nose into the same nut |",
          "| M3 x 16 pan head | 1 | a nose tool straight on the nose rail (dock taken off), same nut |",
          "| M2 x 8 machine screw + M2 nut + M2 washer | 2 + 2 + 2 | chassis gripper: micro servo ears, from above through the shelf's keyhole notches, loose nuts under the ears |",
          "| M3 x 12 pan head + M3 nut | 1 + 1 | duster: pins the cloth strip in the slot (nut in a hex pocket) |",
          "| Microfibre cloth strip, about 100 x 37 mm, folded once | 1 | duster: pinned in the slot, folded round the paddle (bought, soft) |",
          "| Hook-and-loop, self-adhesive, + microfibre pad | 2 | under the chassis mop's plate (about 80 x 45 mm, cut to the plate) and under the leg mop's plate (about 38 x 19 mm) |",
          "| M3 nut | 4 | optional: rail lock in each shin's tool rail |",
          "| Disc magnet 6 x 2 mm | 4 | glued: one in each socket roof, one in each tool's taper top (poles to attract) |",
          "| ROBOTIS X330 idler set | 12 | back of every leg servo |",
          "| Dynamixel JST EH 3-pin lead | 12 | board -> hip; board -> knee -> ankle on each leg |",
          "| MG92B-size micro servo with its single-arm horn and screw | 3 | claw fingers (2), chassis gripper (1) |",
          "| CA glue | | finger pads, magnets; boots and shoes are a push fit |", "",
          "No screw threads into a printed part: tapping screws go into the servo cases and discs as ROBOTIS intends, machine screws into nuts or standoffs.", "",
          "## Assembly order", "",
          "1. Idler on the back of all twelve leg servos.",
          "2. Hip servos (M077) down into the four tub pockets, horn up, 2 x M2 x 10 each from below; plug each lead from below, lay it through the wall window into the bay.",
          "3. Main board on its posts, 4 x M3 x 8 from under the belly into the 12 mm standoffs; Pi frame on top, 4 x M3 x 6 (press the four M2.5 nuts into its pockets first). Plug the hip leads; lay the four knee leads up the end ducts and out through the end windows.",
          "4. Deck ring on, knee leads through its two holes, 4 x M3 x 10 countersunk into the side nuts.",
          "5. Hip bracket onto each hip servo from outside (4 x M2 x 6 from above, 4 x M2 x 8 from below), knee servo down into the cradle (4 x M2 x 10), thigh on along its own line (4 + 4), ankle servo between the thigh's pads (2 x M2 x 10 + 2 x M2 x 12), shin pushed up over the ankle's discs (4 + 4).",
          "6. Claws (front legs): horn into the finger, finger sideways into the cheek, micro servo in from the open side, horn screw through the journal, 2 ear screws, cap. Shoe over the thumb, pad glued into the finger. Boots onto the rear shins.",
          "7. Dock down the nose rail until it sits on the stop. Glue the magnets. Pin the cloth strip into the duster, stick the pads under both mop plates. Push duster (left) and leg mop (right) up into their sockets.",
          "8. Nose tool: (chassis gripper: micro servo up through the shelf from below, 2 x M2 x 8 from above, horn in the finger, finger onto the spline, horn screw from below; the scoop is one piece.) Slide the tool down the dock's front rail, one M3 x 25 from the front "
          "through tool, dock and nose. Without a nose tool the dock is locked by an M3 x 18.",
          "9. Lower the basket into the deck ring.", "",
          "Steps 1-6 for hip, knee and ankle are proved with solids by the base's `assembly_check` run against this set's tub and deck; steps 3, 4, 7, 8 and 9 by this script (results in the check output below).", "",
          "## How the tool change works", "",
          f"- Tools are CLAW-HELD; there is no latch (the concept's spring latch cannot release). A tool's handle is a wedge that fills the gap between the thumb pad and the finger pad with the finger {m.PHI_T:.0f} deg open: "
          f"{m.XM - m.XF(m.HT1):.1f} mm thick at the top, {m.XM - m.XF(m.ZL):.1f} at the bottom, so it cannot ride up; a ledge {N_led(m):.1f} mm under the finger's tip stops it sliding down; a cheek against the thumb's side sets it sideways.",
          f"- Docking pose: hip straight ahead ({m.TH_D:.0f} deg), thigh level, shin plumb. The empty claw swings in from the side with the finger open (the handle enters the jaws edge-on), moves in 1.5 mm, shuts, and pulls the tool {m.PULL:.0f} mm straight down "
          f"out of a {2 * m.CT:.0f} mm square, {m.CONE:.0f} mm high, 10 deg taper; putting it back is the reverse, a 6 x 2 magnet pair holds it.",
          f"- Path check (geometry only): {'the taper stays inside its play at every 1 mm step' if N['dock_ok'] else '**the taper leaves its play on the way (see the table in the check output)**'}. "
          f"Duster, left claw: way out and swinging away {ok(N['dock_hits']['duster'])}, approach with the empty claw {ok(N['approach']['duster'])}. Leg mop, right claw (checked as a mirror image): {ok(N['dock_hits']['mop_leg'])}, {ok(N['approach']['mop_leg'])}. "
          f"Floor work: duster {ok(N['work']['duster'])}, leg mop {ok(N['work']['mop_leg'])}.",
          "- The robot cannot walk on a claw that holds a tool; it stands on the other three feet (balance NOT checked here).", "",
          "## Electronics (changed 2026-12-24: one main board, two Pi Zero 2 W, two AI Cameras; no second board, no thermal camera, no lidar)", "",
          "Sources: Raspberry Pi Zero 2 W product brief (65 x 30 mm, holes 3.5 mm from the edges = 58 x 23, mini HDMI 12.4 / micro USB 41.4 and 54.0 from the card end) and Raspberry Pi AI Camera product brief "
          "(25 x 24 x 11.9 mm, board 25 x 23.862, four 2.2 mm holes 21 x 12.5, field of view 66.3 x 52.3 deg +-3, 200 mm ribbon, 22-way 0.5 mm at the Pi Zero). Everything else about them is ASSUMED (list below).", "",
          f"- **Main board** 100 x 60 x 1.6 on its four posts on the bay floor, {m.UNDER:.0f} mm under it, {m.GAP:.0f} mm for its parts (12 mm standoffs).",
          f"- **Two Pis side by side do NOT fit**: 2 x 30 = 60 mm in the {2 * m.YB:.0f} mm bay leaves {N['pi_room'][2]:.0f} mm in all, no post and no plug. Widening the bay means moving the hip servos (the base); instead the Pis are STACKED on the centre line: "
          f"printed `pi_frame` on the standoffs (4 x M3 x 6), lower Pi = NAVIGATION, 2 x `pi_spacer` ({m.eyes.SPACER} mm), upper Pi = TOOLING, 4 x M2.5 x 10 from above into nuts in the frame. Cost: the basket's floor is {m.ZBU - 6.6:.1f} mm higher than with the second board.",
          f"- Both Pis come out upwards through the deck ring with the basket lifted out, legs on: {ok(dict(N['asm'])['17 Pi stack (two Pis, two spacers) down through the deck ring onto the frame, and out again: basket out, legs on'])}. "
          f"Room beside the stack: {N['pi_room'][0]:.1f} mm to each side wall, {N['pi_room'][1]:.1f} mm at each end. Plugging IN PLACE: {('**does not fit: ' + ', '.join(N['pi_access']) + '**') if N['pi_access'] else 'fits'} "
          "(micro USB and mini HDMI plugs need about 25 mm, there are 15.5: lift the stack out to plug them; the microSD card can be pulled in place). No 40-pin header: each Pi has a 4-wire lead (5 V, GND, serial) soldered to its header pads, over the board's edge down to the main board (drawn pink).",
          f"- **Front hip swing** (theta: 0 = leg straight ahead, 90 = straight out sideways; drawn stance {m.SPLAY:.0f}; cameras and mast on; legs with servos, lead keep-outs, claw and held tool against everything): smallest free swing either way in any configuration {N['swing_min']:.0f} deg (wanted 15).", "",
          "  | nose configuration | leg | free range | forward | back | stops |", "  |---|---|---|---|---|---|"] + [
          f"  | {cfg} | {lab} | {lo_:+.0f} to {hi_:+.0f} | {m.SPLAY - lo_:.0f} | {hi_ - m.SPLAY:.0f} | {', '.join(a_) or 'none'} / {', '.join(e_) or 'none'} |" for cfg, rows_ in N["swing"].items() for lab, lo_, hi_, a_, e_ in rows_] + ["",
          f"- **Cameras** on a printed `cam_mast` on the nose (one M3 x 14 in the deck's front screw place, a tongue in the top of the nose's lock-nut slot). It ends behind the dock's front rail, so nose tools still slide on from above; the dock itself only goes on or off with the mast off (one screw). "
          f"NAVIGATION camera: level, lens {E['nav_h']:.0f} mm above the floor (it cannot be lower on the centre line: dock, boom and nose-tool sliders stand in front of the nose up to {m.DZ1 + 0.0 - m.FLOOR:.0f} mm, and its ribbon needs a bend under it). "
          f"TOOLING camera: lens {E['tool_h']:.0f} mm above the floor, axis {E['tilt']:.0f} deg below level. The mast makes the robot {E['top']:.0f} mm tall (basket rim {N['rim']:.0f}).",
          f"- **Ribbons**: the standard 200 mm 22-way cable; drawn path navigation {N['rib_len']['rib_nav']:.0f} mm, tooling {N['rib_len']['rib_tool']:.0f} mm, both flat in the centre plane (no twist, bends {m.eyes.RIB_R} mm), down the deck's front lead hole (widened to 16 mm), through the tub's front window, "
          f"under the basket to the Pis' camera connectors; they cross no leg joint. Against tub, deck, basket, dock, mast, frame, nose tools, each other, front legs: {ok(N['rib_hits'])}. "
          f"The {200 - N['rib_len']['rib_nav']:.0f} and {200 - N['rib_len']['rib_tool']:.0f} mm of SLACK are NOT drawn: they have to be folded into the hollow behind the nose, or shorter 22-way cables bought. The navigation ribbon lies over the mast's screw: fit the screw first.",
          "- **What the tooling camera sees** (rays from the lens to target points; hidden by chassis, basket, dock, parked tools, mast, the other camera, the nose tool and both front legs):", "",
          "  | target | in the field of view | actually seen |", "  |---|---|---|",
          f"  | scoop's mouth and sweep area (crouch): the floor from 56 mm behind the lip to the tray floor 10 mm inside it, across the mouth; sweeping leg left out | {100 * E['mouth'][0]:.0f} % | {100 * E['mouth'][1]:.0f} % |",
          f"  | chassis gripper (crouch): between the shut jaws, mid height | {100 * E['jaws'][0]:.0f} % | {100 * E['jaws'][1]:.0f} % |",
          f"  | chassis gripper (crouch): the floor 30 mm ahead of the open jaws | {100 * E['jaws_floor'][0]:.0f} % | {100 * E['jaws_floor'][1]:.0f} % |"] + [
          f"  | {side} front claw's pick spot (24 mm disc on the floor at the pads, hip swung to 20 deg), nose tool: {k} | {100 * v[i][0]:.0f} % | {100 * v[i][1]:.0f} % |" for k, v in E["claw"].items() for i, side in enumerate(("left", "right"))] + ["",
          "  With the hips at the walking 45 deg the claws' pads are outside the field of view (too far to the side): a claw has to swing forward to be watched.",
          "- **Navigation camera**: share of its field that ends on the robot within 600 mm, walking stance: " + ", ".join(f"{k} {100 * v:.0f} %" for k, v in E["nav"].items()) + ".",
          "- **Size**: the body cannot shrink in plan (the 100 x 60 main board and the hip servos set the bay). Nothing was free in height either: the Pi stack is taller than the old second board.", "",
          "## Tools (set of 2026-12-24: exactly these six, no others)", "",
          "| Tool | Files | Where it mounts | How fitted | Self-swapped? | Checked |", "|---|---|---|---|---|---|",
          "| `gripper_leg` | `cshin_L/R`, `finger_L/R`, `cap_L/R`, `tpu_shoe_L/R`, `tpu_fpad` | both FRONT legs: the claw is the shin | built in (base claw, one MG92B each) | not a swap: always on; it is what takes the other leg tools | base checks: finger range, ankle range, assembly |",
          f"| `gripper_chassis` | `gripper_chassis_body`, `gripper_chassis_finger` | nose: the dock's front rail (or the nose rail with the dock off) | slid down the rail, ONE M3 into the nose's nut; one MG92B, shaft down | no, by hand | {nose_row(N, 'gripper_chassis')} |",
          f"| `scoop` | `scoop` (tray only) | same rail, in the gripper's place | same | no, by hand | {nose_row(N, 'scoop')}; left leg's sweep: {ok(N['sweep']['leg_hits'])} |",
          "| `basket` | `basket` | in the deck ring, over the boards | lowered in, lifts out by hand | no (emptied by hand) | lowering path between the four legs |",
          f"| `duster` | `duster_L` | LEFT claw, by its wedge handle; parks in the dock's left socket | claw shuts on the handle | YES | docking check: {ok(N['dock_hits']['duster'] + N['approach']['duster'])} |",
          f"| `mop_chassis` | `mop_chassis` | same rail as gripper and scoop | same | no, by hand | {nose_row(N, 'mop_chassis')} |",
          f"| `mop_leg` | `mop_leg_R` | RIGHT claw, wedge handle; parks in the dock's right socket | claw shuts on the handle | YES | docking check: {ok(N['dock_hits']['mop_leg'] + N['approach']['mop_leg'])} |", "",
          "**Sharing the nose.** The dock stays on the nose rail and has a second, identical rail on its front face. A nose tool rides there on a boom that passes over the dock and goes down in front of the parked leg tools, "
          f"inside the {2 * m.NOSE.HALF:.0f} mm wide gap between the two docking claws; the mop widens only {m.NOSE.FLARE[0]:.0f} mm further forward and the scoop's tray starts {m.NOSE.TLIP - m.NOSE.R0:.0f} mm further forward, outside the claws' swing (checked below). So at the same time the robot carries: both claws, the basket, the dock with duster and leg mop, "
          "and ONE of gripper_chassis / scoop / mop_chassis. The three nose tools alternate (by hand, one screw). With the dock taken off, the same tools fit the nose rail directly, 9 mm further back; then duster and leg mop are handed to the claws by hand.",
          f"- With each nose tool fitted, the claws' tool change was re-run against it (pull-down, swing away, approach; left with the duster, right with the leg mop): "
          + "; ".join(f"{k}: left {ok(sorted(set(v['dockL'])))}, right {ok(sorted(set(v['dockR'])))}" for k, v in N["nose"].items()) + ".",
          "- Front hip's forward swing with a nose tool on (walking stance, drawn 45 deg; lower is further forward): " + "; ".join(f"{k} {max(h for _, _, h, _ in v['hip']):+.0f} deg" for k, v in N["nose"].items())
          + f" (without a nose tool {N['rng_claw'][0][0]:+.0f}).",
          f"- **Stances.** Chassis gripper and scoop work in the CROUCH: all four thighs at {m.A_C:.1f} deg instead of {m.A0:.0f}, shins plumb, body {m.DROP:.0f} mm down, belly {N['belly'] - m.DROP:.1f} mm above the floor; legs against body in that pose: {ok(N['crouch'])}. "
          f"The parked leg tools then hang {N['parked_low'] - m.DROP:.1f} mm above the floor (the leg mop's pad {N['parked_low'] - m.PADL - m.DROP:.1f}, the duster's cloth lies on the floor): this is what limits the crouch. "
          "The chassis mop works in the WALKING stance and cannot be used in the crouch.",
          f"- `gripper_chassis`: fixed jaw and one swinging finger, {m.NOSE.GRIPW:.0f} mm apart when parallel (a 2x4 brick across its 15.8 mm), jaws {m.NOSE.JAW - 8:.0f} mm long and {m.NOSE.JAWH:.1f} high, underside {m.NOSE.jz0 - m.FLOOR - m.DROP:.1f} mm above the floor in the crouch. "
          f"Finger {m.OPEN:.0f} deg open: {N['grip_gap'][0]:.1f} mm at the tips, {N['grip_gap'][1]:.1f} at mid length; open finger against everything: {ok(N['grip_open'])}. A brick lying on the floor with its middle {N['grip_brick_at']:.0f} mm ahead of the nose, long side fore and aft (it stands {8.2 + 31.8 - m.NOSE.JAW:.0f} mm out past the jaw tips), "
          f"sits between the shut jaws with {N['grip_brick']:.2f} mm3 overlap. The finger is held on the servo's horn only (one shaft, no far-side pivot). LEAD: up the back wall, cable tie through the slot in the +y rib, over the nose to the deck's front lead hole.",
          f"- `scoop` (2026-12-24 evening, the owner: \"the legs should be the scoop ... having the legs as arms for manipulation\"): a TRAY ONLY, no finger, no servo, no lead. The LEFT FRONT LEG sweeps the object forward over the lip. "
          f"The tray lies ahead of the nose and out to the left: its lip is {R['ahead']:.0f} mm ahead of the nose face and faces BACK, towards the left leg; the mouth is {R['mouth'][1] - R['mouth'][0]:.0f} mm wide, from {R['mouth'][0]:.0f} to {R['mouth'][1]:.0f} mm left of the centre line "
          f"(outside the parked duster, which hangs too low for a brick to pass under). Floor 2 mm thinning to a bevelled 1.2 mm lip whose top is {R['lip']:.1f} mm above the floor in the CROUCH ({R['lip_walk']:.1f} walking); {R['deep']:.0f} mm from the lip to the front wall (a 2x4 brick is 31.8 long); "
          f"{R['wall']:.0f} mm walls at the front (the back stop), at both ends and behind on the right of the mouth; the tray runs on to the right as far as the boom, so swept bricks can be pushed along.",
          f"  - SWEEP STANCE: crouch; left front foot lifted; right front hip at {m.SW_FR:.0f} deg (foot forward), rear left hip at {m.SW_RL:.0f}, rear right at {m.SW_RR:.0f} (same convention, mirrored). Feet down at {', '.join(f'({p[0]:.0f}, {p[1]:.0f})' for p in SW['tri'])} mm; "
          f"centre of mass about ({SW['com'][0]:.0f}, {SW['com'][1]:.0f}) (ESTIMATE, basket full); margin to the nearest edge of the support triangle **{SW['margin']:.0f} mm**. The three stance legs against body and tray: {ok(SW['stance_hits'])}.",
          f"  - LEG PATH: the left sole's centre moves straight forward from {m.LIPX - m.SW_X0:.0f} mm behind the lip to {m.LIPX - m.SW_X1:.0f} mm behind it, 4 mm above the floor rising to 8 at the lip, on three lines {m.SW_Y[0]:.0f} / {m.SW_Y[1]:.0f} / {m.SW_Y[2]:.0f} mm from the centre line, {m.SW_N} steps each. "
          f"Joint angles used: hip {SW['limits'][0][0]:+.0f} to {SW['limits'][0][1]:+.0f} deg, thigh {SW['limits'][1][0]:+.0f} to {SW['limits'][1][1]:+.0f}, shin {SW['rel'][0] - 90:+.0f} to {SW['rel'][1] - 90:+.0f} from plumb (+ = foot outwards). "
          f"An XL330 turns 360 deg without an end stop, so the limits are what the solids allow: at all {3 * m.SW_N} poses the leg (its own parts pair by pair) against tray, floor, chassis, basket, dock, parked duster and leg mop, mast, cameras and the right front leg: {ok(SW['leg_hits'])}.",
          "  - BRICKS (2x4 on the floor; pushed straight ahead by the leg's foremost point within the brick's width and height; no friction, no turning; then as solids at every step against leg, tray, dock, tub, mast, cameras, parked tools, right leg, floor):", "",
          "    | brick | centre behind the lip | across the mouth | foot behind it at the start | ends: rear edge past the lip | largest overlap |", "    |---|---|---|---|---|---|"] + [
          f"    | {lab} | {d:.0f} mm | {e:+.0f} mm | {gap0:.0f} mm | {inside:+.1f} mm | {v:.2f} mm3 |" for lab, d, e, met, inside, v, gap0 in SW["cases"]] + ["",
          f"    All {len(SW['cases'])} end in the tray: **{'yes' if N['sweep_in'] else 'NO'}**.",
          f"  - Which legs: the LEFT front leg only (the mouth is on the left; a mirrored print would serve the right leg, then the leg mop's side). With the left claw HOLDING THE DUSTER the same stroke: {ok(SW['held'])}. With the right claw holding the leg mop: not checked.",
          "  - NOT shown: the brick climbing the lip (a 0.6 mm step, then a slope to 2 mm), friction, a brick turning under an off-centre push, bricks that are not square to the tray, the body's sway when a foot lifts.",
          f"- `mop_chassis`: pad plate {2 * m.NOSE.WIDE:.0f} mm wide, underside {m.NOSE.PADT:.0f} mm above the floor in the walking stance for a {m.NOSE.PADT:.0f} mm hook-and-loop + microfibre pad (ASSUMED thickness; the pad's pressure on the floor is only what the stem's bending gives).",
          f"- `duster`: clip bar beside the left foot; a folded microfibre strip is pushed up into a {m.SLOTW:.0f} mm slot and pinned by one M3 x 12 and nut. A printed PADDLE {m.PADH:.0f} mm thick continues the bar inwards to {m.PADDLE:.0f} mm beyond the holding finger's outer edge (tip {-m.PDX0 + m.XM:.0f} mm from the thumb pad), {m.WZ0 + m.TIB:.1f} mm above the sole plane. "
          "It points at the robot's own centre: that is the only side free when the tool is parked (the floor is 15 mm under it and the nose tools go down just ahead of it), so it does NOT reach below the sole or outwards; the cloth is folded round it. "
          f"Docking, swing-away, floor work and the nose tools were re-checked with it. "
          f"the CLOTH is what reaches beyond the foot: {m.CLOTH:.0f} mm below the sole and 8 mm past the bar's inner end.",
          f"- `mop_leg`: pad plate {m.AX1 - m.MPX0:.0f} x {-m.JW - 0.4 - m.AY0:.1f} mm beside the right foot at sole level; its {m.PADL:.0f} mm pad stands below the sole, so the leg wipes with the sole {m.PADL - 0.5:.1f} mm off the floor.",
          f"- Mass: {', '.join(f'{k} {v:.0f} g' for k, v in N['nose_g'].items())} as fitted. Heaviest combination = basket full + duster and leg mop parked + {N['heavy']}: {N['worst']:.0f} g; front knee {N['tq_heaviest'][2]:.2f} kg.cm = "
          f"{100 * N['tq_heaviest'][2] / b.RATED_KNEE:.0f} % of stall walking, {N['tq_crouch'][0]:.2f} = {100 * N['tq_crouch'][0] / b.RATED_KNEE:.0f} % in the crouch (the nose tool's overhang is counted on the front feet).", "",
          "## Headline numbers", "",
          f"- Standing {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm; stance {N['stance'][0]:.0f} x {N['stance'][1]:.0f}; belly {N['belly']:.1f} mm; basket rim {N['rim']:.1f} mm above the floor.",
          f"- Basket: {N['inside'][0]:.0f} x {N['inside'][1]:.0f} x {N['inside'][2]:.0f} mm inside the bay plus {N['inside'][3]:.0f} x {N['inside'][4]:.0f} x {N['inside'][5]:.0f} above the deck (corners cut round the hips), {N['depth']:.1f} mm deep, "
          f"{N['cav']:.0f} ml, {N['bricks']} LEGO 2x4 loose (volume x 0.45 / 5.73 ml). Emptied by hand: it lifts straight out.",
          f"- Mass about {N['mass']:.0f} g empty (no nose tool, duster and leg mop parked), {N['full']:.0f} g with the basket full, {N['worst']:.0f} g with the {N['heavy']} on as well (boards, idlers, screws, leads, cloth and pads ASSUMED; no battery).",
          f"- Knee, standing in a trot with the heaviest combination: {N['tq_heaviest'][2]:.2f} kg.cm on a claw leg = {100 * N['tq_heaviest'][2] / b.RATED_KNEE:.0f} % of {b.RATED_KNEE} kg.cm stall "
          f"({N['tq_basket full'][2]:.2f} with only the basket full; {N['tq_crouch'][0]:.2f} in the crouch); ankle {N['tq_heaviest'][3]:.2f} kg.cm = {100 * N['tq_heaviest'][3] / b.RATED_M077:.0f} % of {b.RATED_M077}; hip {N['hipq']:.2f} kg.cm = {100 * N['hipq'] / b.RATED_M077:.0f} % for a sideways push of 0.3 of the foot load. All under half of stall.", "",
          "## Changes from the concept `r4_boards_in_belly`", "",
          "- Everything is XL330 size on the shared base; the body is 167 mm long instead of the concept's LX-16A size.",
          "- No separate pan: the tub's bay is simply deeper and the boards go in from above, before the deck ring and the basket (one part and four screws fewer; to reach the boards, lift the basket out).",
          "- The basket has no bail handle: it is lifted by its rim or the wall slots. Its walls are 2.0 mm (JLCPCB), the concept's 1.6.",
          "- The dock is one bar with both sockets, 10 mm below the concept's height relative to the claw, so that a walking front claw passes over the docked tools.",
          "- Tools: the concept's plain grip block is replaced by the wedge handle with ledge and cheek (positive hold in a claw whose jaws open like scissors). 2026-12-24: magnet wand, brush and comb REMOVED; duster and leg mop take their sockets "
          "(same handle and taper, sockets unchanged); the dock has a second rail on its front and its lock screw no longer has a counterbore; chassis gripper, scoop and chassis mop added.",
          "- Finger pad 2.0 mm thick instead of the base's 1.5 (JLCPCB minimum part 2 x 2 x 10).", "",
          "## Assumed", "",
          "- Everything the base README lists (idlers fitted, `CASE_THREAD`, XL330-M288 knees, plug turning in the 5 mm gap, MG92B horn fit, board connector positions).",
          "- 12 mm for parts on the main board and 3 mm under it (as the brief of 2026-12-24); needs right-angle servo plugs. Pi Zero 2 W: board 1.0 mm, parts 3.5 mm high on top, none below, 2.75 mm holes, connector sizes, CSI connector centred on the short edge; "
          "AI Camera ribbon 11.5 mm wide with 4.5 mm bends; masses (Pi 11 g, camera 6 g, main board 30 g); plug lengths (mini HDMI 22, micro USB 25). None of these is in the product briefs.",
          "- Boards 60 g, idlers 12 g, screws + magnets + leads 40 g, cloth and leg pad 6 g, chassis mop pad 0.3 g/cm3, chassis gripper's lead, horn and screws 3 g. Magnets hold a 15 g tool (not calculated). TPU pad friction holds the 10 mm wide handle against twisting.",
          "- Chassis gripper: MG92B horn fit as in the claw (single arm, 5.2 x 14 x 1.8 recess; measure the horn); tower 4 mm, hub face 0.3 below it; nylon jaw faces grip a brick well enough (no rubber drawn); the horn alone carries the finger.",
          "- Pad thicknesses: 4 mm under the chassis mop, 3 mm under the leg mop. The cloth strip is soft enough to fold on the floor in the crouch and at the bottom of the pull-down.",
          "- The side windows of the tub are placeholders for the boards' connectors.", "",
          "## Checked by the script", "",
          f"- Each STEP written, read back: one valid solid, volume > 0: {'yes, all ' + str(len(rows)) if N['step_ok'] else '**NO**'}.",
          f"- Drawn stance, no part through another (chassis, boards, basket, dock, docked tools; claw leg and stock leg with servos, lead keep-outs and screw heads): {ok(N['drawn'])}.",
          "- Joint ranges of a front (claw) leg with the tools docked and of a rear leg, 1 degree steps, solids: see the check output.",
          "- Assembly by sliding solids and a 3.2 mm driver shaft on every screw: see the check output (every line must say clear).", "",
          "## Not checked", "",
          "- Strength and stiffness of anything; the deck ring's 2.5 x 2.5 mm side bars are only a tie and a seat for the basket.",
          "- Balance on three feet during a tool change or a pick; pick-to-basket poses (the concept's searches were not ported).",
          "- Neighbouring legs against each other. The front RIGHT leg is checked as a mirror image of the left one (body and nose tool mirrored).",
          "- Whether the robot can WALK in the crouch (only the standing pose and its knee torque were computed), the leg actually pushing a brick over the scoop's lip (geometry only), grip force and friction of the chassis gripper, stiffness of the booms and of the chassis mop's stem.",
          "- The bought soft parts (cloth, pads) are drawn but are not in any clash check.",
          "- The leads themselves (only the keep-outs at the plugs, the windows, the end ducts beside the basket and the deck holes are drawn).",
          "- The magnets' pull against the tools' weight.",
          "- Wall probe readings are from random rays and can miss a thin spot; readings under 1.6 mm are next to holes or slots unless noted above.", "",
          "## Check output (verbatim from the script)", "", "```"] + LOG + ["```", ""]
    with open(os.path.join(m.OUT, "PARTS.md"), "w") as f:
        f.write("\n".join(L))
    print("PARTS.md written")


def nose_row(N, k):
    r = N["nose"][k]
    ok = lambda x: "clear" if not x else f"**NOT CLEAR: {sorted(set(x))}**"
    t = f"fitted, against chassis, dock, parked tools: {ok(r['static'])}; slide-on: {ok(r['slide'])}; lock screw driver: {ok(r['driver'])}"
    if "crouch" in r:
        t += f"; front legs in the crouch: {ok(r['crouch'])}"
    return t


def N_led(m):
    return m.ZTIP - m.ZL
