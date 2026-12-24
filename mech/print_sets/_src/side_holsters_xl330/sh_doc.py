"""assembly.png and PARTS.md for the side_holsters_xl330 print set. Called by side_holsters_xl330.py after the checks and the STEP export."""
import os, math
import numpy as np
import kit
import tool6


def Rx(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0, 0], [0, math.cos(a), -math.sin(a), 0], [0, math.sin(a), math.cos(a), 0], [0, 0, 0, 1.0]])


def picture(m, s, files, info, N, spp):
    b, lc, Tr, Rz, Ry_up = m.b, m.lc, m.Tr, m.Rz, m.Ry_up
    P = Tr(0, 0, -m.FLOOR)
    MIR = np.diag([1.0, -1.0, 1.0, 1.0])
    at = b.at
    NS = m.NOSE
    cen = lambda n, M=None: ((P if M is None else M) @ np.append(info[n][3], 1.0))[:3]
    zf = m.ZIN + 0.05
    bricks = [("b_red", P @ Tr(-28, -12, zf) @ Rz(8)), ("b_yellow", P @ Tr(8, -16, zf) @ Rz(-5)), ("b_blue", P @ Tr(26, 10, zf) @ Rz(92)), ("b_yellow", P @ Tr(-14, 12, zf) @ Rz(3)),
              ("b_red", P @ Tr(-2, -2, zf + 11.6) @ Rz(40)), ("b_blue", P @ Tr(-30, 4, zf + 11.6) @ Rz(-70)), ("b_yellow", P @ Tr(22, -8, zf + 11.6) @ Rz(15))]
    bx = NS.xp + 26.4
    FL = lambda q: P @ m.CL(q)                           # front left shin -> picture
    FR = lambda q: P @ MIR @ m.CL(q)
    shot = lambda name, items, cam, t: lc.shot(f"{m.PRE}_{name}.png", files, items, cam=cam, target=t, fov=24, colours=m.COLOURS, floor=0.0, spp=spp)
    # 1 whole robot, gripper_chassis on the nose, both leg tools parked
    t = (15, 0, 38)
    c = at(t, (0.82, 0.36, 0.46), 900)
    it = m.robot(fl=(m.SPLAY, m.A0, m.PSI0, 50.0), extra=("grip", "gfinger_o", "gmicro", "glead", "nlock")) + bricks + [("b_red", Tr(bx, 0.05, 0))]
    r1 = shot("r1", it, c, t)
    tool6.annotate(r1, c, t, 24, [("gripper_chassis", cen("grip") + [20, 0, -20], (60, 120)), ("gripper_leg (claw)", cen("finger", FL((m.SPLAY, m.A0, m.PSI0))), (120, 170)),
                                 ("gripper_leg (claw)", cen("finger", FR((m.SPLAY, m.A0, m.PSI0))), (-170, 110)), ("basket", cen("basket") + [0, 0, 18], (-60, -150)),
                                 ("duster (parked in its holster)", cen("cloth_p"), (150, -150))])
    # 2 every printed piece, laid flat
    L = kit.Layout(info, m.mv)
    lie = Ry_up(90.0)
    lab = []
    def put(n, x, y, R=None, text=None, d=(0, -70)):
        L.put(n, x, y, R)
        if text:
            lab.append((text, (x, y, 8.0), d))
    put("tub", -160, 120); put("deck", 10, 120); put("basket", -150, 5, None, "basket", (0, -95))
    put("holster", -70, 15, None, "holsters", (25, -60)); put("holster_R", -30, 15)
    put("duster", 25, 10, Rx(-90), "duster", (60, -80)); put("mop_R", 90, 10, None, "mop_leg", (0, 85))
    put("scoop", 150, 110, Ry_up(-90), "scoop (tray, finger)", (150, 125)); put("sfinger", 150, 62); put("mopc", 240, 110, Ry_up(-90), "mop_chassis", (0, 100))
    put("grip", 175, 5, Ry_up(-90), "gripper_chassis (body, finger)", (-60, -85)); put("gfinger", 240, 5)
    for i, R in enumerate((np.eye(4), np.eye(4), MIR, MIR)):
        put("coxa", -180 + 42 * i, -90, R); put("link", 0 + 46 * i, -90, R)
    put("cshin", -160, -165, lie, "gripper_leg (claw shin, finger, cap, shoe, pad: two sets)", (150, 62)); put("cshin", -70, -165, lie @ MIR); put("shin", 20, -165, lie); put("shin", 110, -165, lie @ MIR)
    put("finger", -165, -230, lie); put("finger", -105, -230, lie @ MIR); put("cap", -50, -230, Rx(90)); put("cap", -5, -230, Rx(90) @ MIR)
    put("shoe", 35, -230); put("shoe", 60, -230, MIR); put("fpad", 90, -230, lie); put("fpad", 122, -230, lie); put("boot", 155, -230); put("boot", 180, -230)
    t = (15, -60, 0)
    c = at(t, (0.0, 0.42, 0.90), 1700)
    r2 = shot("r2", L.items, c, t)
    tool6.annotate(r2, c, t, 24, lab)
    # 3 scoop on the nose, its finger mid-stroke with a brick
    RS = NS._rs()
    st = [x for x in N["sweep"]["bricks"][30.0]["steps"] if abs(x[0] - m.SWEEP_PIC) < 0.1]
    rr, zz = (st[0][1], st[0][2]) if st else (45.0, 0.0)
    Mb = np.eye(4)
    a_ = math.radians(-m.SWEEP_PIC)
    Mb[:2, :2] = [[math.cos(a_), -math.sin(a_)], [math.sin(a_), math.cos(a_)]]
    Mb = Tr(RS["xp"], RS["yp"], 0) @ Mb @ Tr(rr, -NS.RTH / 2 - 8.1, zz)                  # the brick lying along the finger's inner face, as in the sweep check
    it = m.robot(extra=("scoop", "sfinger_m", "smicro", "slead", "nlock")) + [("b_red", Mb), ("b_yellow", Tr(RS["x0"] + 16, -14, 3.6) @ Rz(20))]
    t = (RS["xp"] - 5, 12, 18)
    c = at(t, (0.70, 0.52, 0.50), 430)
    r3 = shot("r3", it, c, t)
    tool6.annotate(r3, c, t, 24, [("scoop: tray", (RS["x0"] + 8, -30, 4), (-150, 150)), ("scoop: finger", (RS["xp"] + 30 * math.cos(a_), RS["yp"] + 30 * math.sin(a_), 9), (120, 130)),
                                 ("its micro servo", cen("smicro") + [0, 4, 8], (190, -70)), ("lead clip", (NS.XN + 5, 15, NS.R1 - 4 - m.FLOOR), (-190, -90))])
    # 4 mop_chassis on the nose, right claw standing on the leg mop
    lift, alw = N["lift"]["mop_leg"]
    qm = (40.0, alw, 90.0 + alw)
    body = tuple(n for n in m.MY_BODY if n not in m.PARKED_R)
    it = b.robot_items(fl=m.WALK, fr=qm + (m.PHI_T,), rear=(m.SPLAY, m.A0, m.PSI0), dz=-m.FLOOR, body=body + ("mopc", "mpadc", "nlock")) + [("mop", FR(qm)), ("mpad", FR(qm))]
    t = (70, -20, 25)
    c = at(t, (0.72, -0.55, 0.42), 560)
    r4 = shot("r4", it, c, t)
    tool6.annotate(r4, c, t, 24, [("mop_chassis (pad under its plate)", cen("mopc") + [22, 20, -22], (150, 120)), ("mop_leg (pad under the sole)", cen("mpad", FR(qm)), (-150, 100)), ("gripper_leg holding the mop_leg", cen("finger", FR(qm)), (-200, -80)),
                                 ("basket", cen("basket") + [0, 0, 18], (60, -110))])
    # 5 the claw pushing the duster into the holster: half way
    q = (m.TH_H - math.degrees(8.0 / m.RT), m.AL_H, m.PSI_H)
    body = tuple(n for n in m.MY_BODY if n not in m.PARKED_L)
    it = b.robot_items(fl=(q[0], q[1], q[2], m.PHI_T), fr=m.WALK, rear=(m.SPLAY, m.A0, m.PSI0), dz=-m.FLOOR, body=body) + [("duster", FL(q)), ("cloth", FL(q))]
    t = (38, 52, 28)
    c = at(t, (-0.25, 0.86, 0.45), 430)
    r5 = shot("r5", it, c, t)
    tool6.annotate(r5, c, t, 24, [("duster", cen("cloth", FL(q)), (-150, 90)), ("holster", cen("holster"), (190, 80)), ("gripper_leg", cen("cshin", FL(q)), (-130, -160))])
    # 6 gripper_chassis closed on a brick
    it = b.robot_items(fl=m.WALK, fr=m.WALK, rear=(m.SPLAY, m.A0, m.PSI0), dz=-m.FLOOR, body=m.MY_BODY + ("grip", "gfinger", "gmicro", "glead", "nlock")) + [("b_red", Tr(bx, 0.05, 0))]
    t = (NS.xp + 10, 0, 22)
    c = at(t, (0.80, 0.42, 0.42), 330)
    r6 = shot("r6", it, c, t)
    tool6.annotate(r6, c, t, 24, [("gripper_chassis: fixed jaw", (NS.xp + 40, -10, 10 ), (-130, 110)), ("moving finger", (NS.xp + 40, 9.5, 9), (190, 70)), ("its micro servo", cen("gmicro") + [0, 8, 6], (200, -60)),
                                 ("lead clip", (NS.XN + 5, -15, NS.R1 - 4 - m.FLOOR), (-150, -90)), ("M3 rail lock", cen("nlock"), (-60, -150))])
    tq = N["tq_basket full"]
    lc.sheet(os.path.join(m.OUT, "assembly.png"), "Side holsters, XL330: gripper (leg + chassis), scoop, basket, duster, mop (leg + chassis)",
             [f"Standing {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm with the nose gripper, belly {N['belly']:.0f}. Basket {N['cav']:.0f} ml, {N['bricks']} loose LEGO 2x4. About {N['mass']:.0f} g with the heaviest tools on, no battery. "
              f"{N['pieces']} printed pieces from {len(m.PRINTED)} files.",
              f"Nose rail takes gripper_chassis, scoop or mop_chassis (one at a time, one M3). The claws park duster and mop_leg in the side holsters by themselves. "
              f"Front knee {100 * N['tq_front'] / b.RATED_KNEE:.0f} % of stall in a trot, basket full, heaviest tools. CAD only."],
             [(r1, "1 Whole robot with the gripper_chassis fitted\nOpen over a brick on the floor; duster parked left (mop_leg is parked on the far side, see panel 4)."),
              (r2, "2 Every printed piece, laid flat\nTools labelled. Soft bought parts (cloth strip, two pads) are not printed and not shown here."),
              (r3, f"3 Scoop: tray + raking finger on its own micro servo, mid-stroke ({m.SWEEP_PIC:.0f} of {NS.RA1:.0f} deg)\nThe finger swings round behind the brick and pushes it over the lip; closed, it is the tray's gate."),
              (r4, "4 Mop_chassis fitted; the right claw stands on the mop_leg\nSeen from the right. Orange = bought microfibre (pads, cloth)."),
              (r5, f"5 Parking the duster\nHip swinging back, tongue 8 mm short of home (of {m.TL:.0f}); the slot is a ring round the hip axis."),
              (r6, "6 Gripper_chassis closed on a LEGO 2x4 on the floor\nDrawn standing stance: no crouch needed.")],
             [("tub", m.COLOURS["tub"]), ("deck", m.COLOURS["deck"]), ("basket", m.COLOURS["basket"]), ("holsters", m.COLOURS["holster"]), ("leg tools", m.TOOLC), ("nose tools", m.NOSEC), ("microfibre (bought)", m.SOFT),
              ("hip bracket", m.COLOURS["coxa"]), ("thigh", m.COLOURS["link"]), ("shin / claw shin", m.COLOURS["shin"]), ("finger", m.COLOURS["finger"]), ("servos", m.COLOURS["hip"]), ("micro servo", m.COLOURS["micro"]),
              ("lead keep-out", m.COLOURS["plug_hip"]), ("TPU", m.COLOURS["shoe"])], cols=2)
    print("assembly.png written")


def parts_md(m, rows, N, LOG):
    b, NS = m.b, m.NOSE
    ok = lambda x: "clear" if not x else f"**NOT CLEAR: {x}**"
    ng = N["nose_g"]
    L = [f"# {m.SLUG}: printed parts for the side-holster robot, Dynamixel XL330 size", "",
         "Generated by `print_sets/_src/side_holsters_xl330/side_holsters_xl330.py` (tools: `tool6.py`). CAD only: nothing here has been printed or fitted. "
         "Chassis, legs, claws and every servo fit come from the shared base `_src/base_xl330` (see its README for the servo sources); basket, holsters and tools are this set's own. "
         "Tool set as the owner fixed it on 2026-12-24: gripper (leg and chassis), scoop, basket, duster, mop (leg and chassis). Brush, comb and hook are removed.", "",
         "## Printed parts", "", "| File | Qty | Material | What it is | Size mm | g each | Print orientation (FDM; MJF needs none) |", "|---|---|---|---|---|---|---|"]
    for fname, n, hand, k, mat, what, how, g, d in rows:
        L.append(f"| `{fname}.step` | {k} | {mat} | {what} | {d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f} | {g:.1f} | {how} |")
    L += ["", f"{N['pieces']} pieces from {len(rows)} files, {N['printed']:.0f} g solid. `_L` is the hand drawn for the FRONT LEFT leg (it also fits rear right), `_R` its mirror image (front right, rear left); "
          "the XL330 case is symmetric about its length, so a mirrored part fits a real servo. Holsters and leg tools: `_L` for the left side and left claw, `_R` for the right.", "",
          "## Tools", "", "| Tool | Files | Where it mounts | How it is fitted | Self-swapped | Checked with solids |", "|---|---|---|---|---|---|",
          f"| gripper_leg | `cshin_L/_R`, `finger_L/_R`, `cap_L/_R`, `tpu_shoe_L/_R`, `tpu_fpad` | both FRONT legs are claw legs: thumb with sole + one finger on an MG92B-size micro servo in the shin | part of the leg (base assembly steps 6-7) | not a swapped tool: always on | base checks: finger shut clear, opens {N['finger'][0]:.0f} deg against its own claw, {N['finger'][1]:.0f} deg in the drawn stance |",
          f"| gripper_chassis | `gripper_chassis_body`, `gripper_chassis_finger` + 1 micro servo | nose rail | slid down over the rail, 1 x M3 x 14 from the front into the nose's nut. Servo up into the ear plate from below, 2 x M2 x 8 from above + nuts under the ears; finger on the servo's horn, centre screw from below. Horn side ONLY, no second pivot | no (by hand, one screw) | brick on the floor between the jaws: {ok(N['grip'][0])}; opened {m.PHI_G:.0f} deg = {N['grip'][4]:.0f} mm between the tips: {ok(N['grip'][1])}; fitted: {ok(N['nose']['gripper_chassis'][0])}; servo in: {ok(N['grip'][2])}; finger on: {ok(N['grip'][3])} |",
          f"| scoop | `scoop_tray`, `scoop_finger` + 1 micro servo | nose rail | as above, 1 x M3 x 14. Finger servo up into the shelf at the tray's front left corner from below (shaft down), 2 x M2 x 8 from above + nuts under the ears; finger on the servo's horn, centre screw from below; lead through the clip beside the rail block | no (by hand) | "
          f"fitted (finger closed): {ok(N['nose']['scoop'][0])}; lip {N['scoopmop'][0]:.1f} mm above the floor in the drawn stance; SWEEP CHECK: finger through its stroke {ok(N['sweep']['finger'])}; bricks 20 / 30 / 40 mm ahead of the lip swept in: "
          f"{' / '.join('yes' if N['sweep']['bricks'][d]['inside'] else '**NO**' for d in (20.0, 30.0, 40.0))} |",
          f"| basket | `basket` | on the lid, skirt in the deck's window | stands loose, lifts off | - | lowered between the legs: see assembly 13 |",
          f"| duster | `duster_L` + a strip of microfibre cloth about 14 x 90 mm (bought) | LEFT claw, wedge handle; parks in the left holster | cloth threaded through the paddle's two slots and wrapped round its end; the paddle reaches {m.DREACH:.0f} mm below the sole | YES: parking {ok(N['park_hits']['duster'])}, leaving {ok(N['approach']['duster'])} | held: {ok(N['held'])}; working stance: {ok(N['work']['duster'])} |",
          f"| mop_leg | `mop_leg_R` + a hook-and-loop microfibre pad {m.MPX1 - m.MPX0:.0f} x {m.SY1 + m.JW + 0.5:.0f} mm (bought) | RIGHT claw, wedge handle; parks in the right holster | pad plate lies {m.MPGAP} mm under the claw's sole, so the leg presses the pad directly | YES: parking {ok(N['park_hits']['mop_leg'])}, leaving {ok(N['approach']['mop_leg'])} (checked as a left-hand copy on the symmetric left side) | held: {ok(N['held'])}; working stance: {ok(N['work']['mop_leg'])} |",
          f"| mop_chassis | `mop_chassis` + a hook-and-loop microfibre pad {N['scoopmop'][1][0]:.0f} x {N['scoopmop'][1][1]:.0f} mm (bought) | nose rail | as the gripper, 1 x M3 x 14 | no (by hand) | fitted: {ok(N['nose']['mop_chassis'][0])}; pad underside on the floor line in the drawn stance |", "",
          f"Nose tools alternate on the one rail: {', '.join(f'{k} {v:.0f} g ready to fit' for k, v in ng.items())}. Hip angle theta: 0 = leg straight ahead, 90 = straight out to the side, 45 = drawn stance. A trot stride of +-15 deg about the stance (theta 30 to 60, about 27 mm of foot travel at the 53 mm foot radius; ASSUMED, the base fixes no stride) is what the front hips need. With a nose tool on, the front hips (both sides checked) are free forward to theta "
          f"{N['nose']['gripper_chassis'][1]:.0f} (gripper_chassis), {N['nose']['scoop'][1]:.0f} (scoop), {N['nose']['mop_chassis'][1]:.0f} (mop_chassis) instead of -6: the foot must stay beside the tool.",
          f"The gripper_chassis works in the DRAWN standing stance (belly {N['belly']:.0f} mm): its jaws are {NS.JZ0 - m.FLOOR:.0f} to {NS.JZ1 - m.FLOOR:.0f} mm above the floor, a 2x4 brick is 9.6 mm high. "
          f"Its lead: out of the servo's far end, through the clip beside the rail block, over the nose and down the deck's front lead hole to the board (the clip and a keep-out are drawn; the run over the deck is not).",
          "The chassis tools cannot be self-swapped: each is locked by a screw. The two leg tools are; the claws themselves are the leg gripper, so nothing has to be fetched to grip.", "",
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
          "- 4 micro servos, MG92B size: one per claw finger, one in the gripper_chassis and one in the scoop (PWM, own 3-wire lead each; the two nose tools are never fitted together, so 3 channels are in use at a time). An XL330 is not better there: it is 20 mm wide against 12.",
          "- Every leg joint is held on both sides: horn on one face, the ROBOTIS X330 idler on the other (12 idler sets, ASSUMED bought). The claw finger turns on the micro servo's horn and a printed journal in the cheek. "
          "The gripper_chassis finger is held on its servo's horn only.", "",
          "## Fasteners and bought parts", "", "| Item | Qty | Where |", "|---|---|---|",
          "| M2 x 6 pan head tapping screw | 48 | plate onto a horn: 4 per joint, 12 joints |",
          "| M2 x 8 pan head tapping screw | 48 | plate and boss onto an idler: 4 per joint |",
          "| M2 x 10 pan head tapping screw | 32 | servo cases: hips 2 each from below, knees 4 each through the cradle, ankles 2 each on the horn side |",
          "| M2 x 12 pan head tapping screw | 8 | ankle servo cases, idler side, 2 each |",
          "| M2 x 10 machine screw + M2 nut | 4 + 4 | finger servo ears, 2 per claw (loose nut under the ear, reached through the open pocket) |",
          "| M2 x 8 machine screw + M2 nut | 4 + 4 | pocket cap, 1 per claw (nut in a slot beside the thumb); gripper_chassis servo ears, 2 (loose nut under each ear, open from below) |",
          "| M2.5 x 8 machine screw | 2 | gripper_chassis finger and scoop finger, each onto its micro servo's shaft, through the horn (ASSUMED thread; the servo's own screw is too short by the 2.6 mm web) |",
          "| M3 x 10 countersunk + M3 nut | 4 + 4 | deck onto the tub (nuts in side slots) |",
          "| M3 x 12 countersunk + M3 nut | 2 + 2 | one per holster, from above into the nut in the tub's boss (slot open to the outside) |",
          "| M3 x 8 pan head | 4 | from under the belly through posts and main board into the standoffs (heads sunk) |",
          "| M3 standoff, 22 mm, female-female | 4 | between the boards |",
          "| M3 x 6 | 4 | second board onto the standoffs |",
          "| M3 x 14 pan head + M3 nut | 1 + 1 | nose rail lock, shared by the three nose tools (nut in the nose's slot, from above) |",
          "| M3 x 12 + M3 nut | up to 4 | optional: locks for the four shin rails (nothing is fitted to them in this set) |",
          "| Disc magnet 6 x 2 mm | 4 | glued: one in each holster's slot roof, one in each leg tool's tongue (poles to attract) |",
          "| Microfibre cloth strip, about 14 x 90 mm | 1 | duster |",
          f"| Microfibre pad with self-adhesive hook-and-loop | 2 | mop_leg ({m.MPX1 - m.MPX0:.0f} x {m.SY1 + m.JW + 0.5:.0f} mm, about {m.MPADT:.0f} mm thick), mop_chassis ({N['scoopmop'][1][0]:.0f} x {N['scoopmop'][1][1]:.0f} mm, about {NS.PADT:.0f} mm thick): cut from a mop refill |",
          "| ROBOTIS X330 idler set | 12 | back of every leg servo |",
          "| Dynamixel JST EH 3-pin lead | 12 | board -> hip; board -> knee -> ankle on each leg |",
          "| MG92B-size micro servo with its single-arm horn and screw | 4 | claw fingers, gripper_chassis, scoop |",
          "| M2 x 8 machine screw + M2 nut | 2 + 2 | scoop finger servo's ears (loose nut under each ear) |",
          "| CA glue | | finger pads, magnets; boots and shoes are a push fit |", "",
          "No screw threads into a printed part: tapping screws go into the servo cases and discs as ROBOTIS intends, machine screws into nuts, standoffs or the micro servo's metal shaft.", "",
          "## Assembly order", "",
          "1. Idler on the back of all twelve leg servos.",
          "2. Hip servos (M077) down into the four tub pockets, horn up, 2 x M2 x 10 each from below; plug each lead from below, lay it through the wall window into the bay.",
          "3. Main board on its posts, 4 x M3 x 8 from under the belly into the 22 mm standoffs; second board on top, 4 x M3 x 6. Plug the hip leads; lay the knee leads out through the end windows.",
          "4. Deck on, knee leads through its two holes, 4 x M3 x 10 countersunk into the side nuts.",
          "5. Hip bracket onto each hip servo from outside (4 x M2 x 6 from above, 4 x M2 x 8 from below), knee servo down into the cradle (4 x M2 x 10), thigh on along its own line (4 + 4), ankle servo between the thigh's pads (2 x M2 x 10 + 2 x M2 x 12), shin pushed up over the ankle's discs (4 + 4).",
          "6. Claws (front legs): horn into the finger, finger sideways into the cheek, micro servo in from the open side, horn screw through the journal, 2 ear screws, cap. Shoe over the thumb, pad glued into the finger. Boots onto the rear shins.",
          "7. Holsters: nut into each boss's slot, holster down onto the boss, 1 x M3 x 12 countersunk. Glue the magnets. Thread the cloth strip through the duster's slots; stick the pad under the mop_leg. Slide each tool's tongue into its holster (duster left, mop_leg right).",
          "8. Stand the basket on the deck (its skirt drops into the deck's window).",
          "9. Gripper_chassis, on the bench: micro servo up into the ear plate from below (lead first), 2 x M2 x 8 from above with a nut under each ear; horn into the finger's recess, finger up onto the shaft, M2.5 x 8 from below; press the lead into the clip.",
          "10. A nose tool: nut into the nose's slot (once), tool down over the rail until its cap sits on the rail's top, 1 x M3 x 14 from the front. For the gripper and the scoop, lead over the nose into the deck's front lead hole.",
          "11. Scoop, on the bench: micro servo up into the shelf from below, shaft down (lead first), 2 x M2 x 8 from above with a nut under each ear; horn into the finger's recess, finger up onto the shaft, M2.5 x 8 from below; press the lead into the clip.", "",
          "Steps 1-6 for hip, knee and ankle are proved with solids by the base's `assembly_check` run against this set's tub; steps 3, 4, 7-10 by this script (results in the check output below).", "",
          "## How the tool change works", "",
          "- CHOICE: claw-held tools in arc-shaped holsters, not a latch. The concept's spring latch cannot release; a claw closing on a wedge handle needs no latch, no spring and no extra moving part, the base's claws are already checked for assembly and leads, and they still pick bricks. So there is no latch whose moving part would need checking.",
          f"- Handle: a wedge that fills the gap between the thumb pad and the finger pad with the finger {m.PHI_T:.0f} deg open, {m.XM - m.XF(m.HT1):.1f} mm thick at the top and {m.XM - m.XF(m.ZL):.1f} at the bottom, so it cannot ride up; "
          f"a ledge {m.ZTIP - m.ZL:.1f} mm under the finger's tip stops it sliding down; the tool's spine lies against the thumb's side.",
          f"- Holster: the tool's tongue ({m.TW:.0f} x {m.TT:.0f} mm, {m.TL:.0f} long) is a piece of a ring of {m.RT:.1f} mm radius round the hip axis, and so is the slot. Parking: thigh {m.AL_H:.0f} deg up, ankle at {m.PSI_H:.0f} (shin leaning {m.LEAN:.0f} deg out, because the claw's ankle stops at 105; the tongue is built level for that pose), "
          f"the HIP alone swings back to {m.TH_H:.0f} deg and the last {math.degrees(m.TL / m.RT):.0f} deg push the tongue home; finger opens, the claw moves 1.5 mm out and swings away. Fetching is the reverse. A 6 x 2 magnet pair keeps the tool in. "
          "Holsters, slots and tongues are unchanged in size: both new tools use the same handle and tongue.",
          f"- PARKING CHECK (solids), duster: parking with the tool held: {ok(N['park_hits']['duster'])}, largest tongue-in-slot overlap {N['park_vol']['duster']:.2f} mm3; leaving the parked tool: {ok(N['approach']['duster'])}. "
          f"mop_leg: parking {ok(N['park_hits']['mop_leg'])}, overlap {N['park_vol']['mop_leg']:.2f} mm3; leaving {ok(N['approach']['mop_leg'])}. Parked, the duster's cloth hangs {N['low']['duster']:.1f} mm above the floor and the mop_leg's pad {N['low']['mop_leg']:.1f} mm.",
          f"- Because the path is a pure hip rotation the leg's geometry adds no sideways error; what is left is how well knee and ankle hold height and radius against {m.FIT} mm play and a {m.LEADIN} mm lead-in (NOT measured: servo backlash).",
          "- A claw that holds the duster cannot stand: the robot stands on the other three feet (balance NOT checked here). A claw on the mop_leg stands on the pad plate, which lies under its sole.", "",
          "## Headline numbers", "",
          f"- Standing {N['size'][0]:.0f} x {N['size'][1]:.0f} x {N['top']:.0f} mm with the gripper_chassis fitted; chassis with holsters and parked tools {N['body'][0]:.0f} x {N['body'][1]:.0f}; stance {N['stance'][0]:.0f} x {N['stance'][1]:.0f}; belly {N['belly']:.1f} mm; basket rim {N['rim']:.1f} mm above the floor.",
          f"- Basket: {N['inside'][0]:.0f} x {N['inside'][1]:.0f} x {N['depth']:.1f} mm inside (corners cut round the hips), {N['cav']:.0f} ml, {N['bricks']} LEGO 2x4 loose (volume x 0.45 / 5.73 ml). Emptied by hand: it lifts off.",
          f"- Mass with the heaviest tool load (duster and mop_leg on board, {N['heavy']} on the nose) about {N['mass']:.0f} g, {N['full']:.0f} g with the basket full (boards, idlers, screws, leads and soft parts ASSUMED; no battery).",
          f"- Knee, standing in a trot with the basket full and those tools: {N['tq_basket full'][2]:.2f} kg.cm on a claw leg = {100 * N['tq_basket full'][2] / b.RATED_KNEE:.0f} % of {b.RATED_KNEE} kg.cm stall with the load shared evenly; "
          f"{N['tq_front']:.2f} kg.cm = {100 * N['tq_front'] / b.RATED_KNEE:.0f} % on a FRONT knee when the nose tool's overhang is counted; "
          f"ankle {N['tq_basket full'][3]:.2f} kg.cm = {100 * N['tq_basket full'][3] / b.RATED_M077:.0f} % of {b.RATED_M077}; hip {N['hipq']:.2f} kg.cm = {100 * N['hipq'] / b.RATED_M077:.0f} % for a sideways push of 0.3 of the foot load. All under half of stall.", "",
          "## Changes from the concept `r4_side_holsters`", "",
          "- XL330 size on the shared base.",
          "- The quick-change foot, its latch, cam and pogo contacts are gone: both front legs are the base's claw legs and the leg tools have wedge handles (see above). The leg gripper is therefore not a tool that is swapped but part of both front legs.",
          "- Tool set of 2026-12-24: the holsters hold the duster (left) and the mop_leg (right); gripper_chassis, scoop and mop_chassis are new and share the nose rail.",
          "- One holster per side instead of two loops per side; the slot is an arc round the hip axis instead of rails entered from above, so a tool goes in and out by the hip alone.",
          "- Each holster stands on a boss added to the tub's side wall, which covers part of a (placeholder) connector window there.",
          "- Basket walls 2.0 mm, a skirt under it locates it in the deck's window; rim 8 mm above the knee servos.",
          "- Finger pad 2.0 mm thick instead of the base's 1.5 (JLCPCB minimum part 2 x 2 x 10).", "",
          "## Assumed", "",
          "- Everything the base README lists (idlers fitted, `CASE_THREAD`, XL330-M288 knees, plug turning in the 5 mm gap, MG92B horn fit, board connector positions).",
          "- Boards 60 g, idlers 12 g, screws + magnets + leads 40 g, cloth 3 g, pads 3 g and 6 g. A 6 x 2 magnet pair, sliding, holds a 15 g tool against walking shake (not calculated). TPU pad friction holds the 10 mm wide handle against twisting.",
          f"- Pad thickness: {m.MPADT:.0f} mm (leg) and {NS.PADT:.0f} mm (chassis) when pressed. The mop_chassis plate is rigid: a thicker or thinner pad changes how hard it presses.",
          "- The gripper_chassis servo's lead leaves the end of the case far from the shaft (as the base assumes); its horn fits a 1.8 mm deep, 5.2 mm wide recess; shaft thread M2.5.",
          "- One screw and the flat against the boss keep a holster from turning.", "",
          "## Checked by the script", "",
          f"- Each STEP written, read back: one valid solid, volume > 0: {'yes, all ' + str(len(rows)) if N['step_ok'] else '**NO**'}.",
          f"- Drawn stance, no part through another (chassis, boards, basket, holsters, parked tools; claw leg and stock leg with servos, lead keep-outs and screw heads): {ok(N['drawn'])}.",
          "- Each of the six tools fitted, against the robot in its working stance; parking and fetching of both leg tools; the nose gripper on a brick: see *Tools* and the check output.",
          "- Joint ranges of a front (claw) leg with the tools parked and of a rear leg, 1 degree steps, solids: see the check output.",
          "- Assembly by sliding or turning solids and a 3.2 mm driver shaft on every screw: see the check output (every line must say clear).", "",
          "## Not checked", "",
          "- Strength and stiffness of anything, in particular the holster on one screw, the 4 mm tongue carrying a tool as a cantilever, the 3.5 mm necks of the nose tools and the nose gripper's finger on the horn alone.",
          "- Balance on three feet during a tool change, dusting or a pick; pick-to-basket poses (the concept's searches were not ported). Grip force and friction of the hard nylon jaws of the gripper_chassis on a brick.",
          "- The scoop's sweep is KINEMATIC only: the brick is placed along the finger and moved as the tray's solids force it; friction, a brick turning or tipping, bricks lying off the centre line or end-on, and the servo's torque against the ramp are not modelled. "
          "The finger swings round in a level plane (vertical servo axis, as the owner's scoop.py); it does not come down from above. The tray's front is closed only by the finger when it is shut.",
          "- How well the scoop's lip follows the floor while walking (0.4 mm above it in the drawn stance, rigid), and whether the rigid mop_chassis plate lifts the front feet on an uneven floor.",
          "- Neighbouring legs against each other; the front RIGHT leg with its tool is taken as the mirror image of the left one (the chassis is symmetric).",
          "- The leads themselves (only the keep-outs at the plugs, the windows, the deck holes and the nose gripper's clip are drawn).",
          "- The magnets' pull; whether the cloth strip stays threaded.",
          "- Wall probe readings are from random rays and can miss a thin spot; readings under 1.6 mm are next to holes or slots unless noted above.", "",
          "## Check output (verbatim from the script)", "", "```"] + LOG + ["```", ""]
    with open(os.path.join(m.OUT, "PARTS.md"), "w") as f:
        f.write("\n".join(L))
    print("PARTS.md written")
