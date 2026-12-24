"""PARTS.md for boards_on_edge_xl330. Called by boards_on_edge_xl330.py with its module and its numbers."""
import os
import math
import kit


def write(m, N):
    b = m.b
    R = N["R"]
    rows = []
    for fname, n, hand, k, mat, g, d, t, where in N["rows"]:
        what, how = m.WHAT[n]
        if hand and n not in ("duster", "mop_leg"):
            where_ = {"L": "front left and rear right legs", "R": "front right and rear left legs"} if n in ("coxa", "link") else \
                {"L": "rear right leg", "R": "rear left leg"} if n == "shin" else {"L": "front left leg", "R": "front right leg"}
            what += f" ({'as drawn in the base' if hand == 'L' else 'mirror image'}: {where_[hand]})"
        rows.append((f"{fname}.step", k, "TPU 95A" if mat == "TPU" else "PA12 nylon", what, how, f"{d[0]:.0f} x {d[1]:.0f} x {d[2]:.0f}", f"{g:.1f}", f"{t:.1f}" if where else "over 2.6"))
    cl, rr = R["claw leg"], R["rear leg"]
    rng = lambda r: f"hip {r[0][0]:+.0f} to {r[0][1]:+.0f} deg (drawn {b.SPLAY:.0f}), knee {r[1][0]:+.0f} to {r[1][1]:+.0f}, ankle {r[2][0]:+.0f} to {r[2][1]:+.0f}"
    ok = not N["fails"]
    L = []
    A = L.append
    A(f"# {m.NAME}: printed parts for the boards-on-edge robot with a sunken basket, XL330-size servos\n")
    A(f"Written by `_src/{m.NAME}/{m.NAME}.py` on the shared base `_src/base_xl330/`; every number below was computed by that script on 2026-12-24. Nothing here has been printed or fitted.")
    A(f"Checks: **{'all passed' if ok else 'FAILED: ' + '; '.join(N['fails'])}**.\n")
    A("## Printed parts\n")
    A(kit.md_table(("file", "qty", "material", "what it is", "print orientation", "size mm", "g each", "thinnest section mm"), rows))
    A(f"\n{len(rows)} STEP files, {N['pieces']} printed pieces. Nylon {N['g_nylon']:.0f} g, TPU {N['g_tpu']:.0f} g, solid.")
    A("`_L` is the hand drawn in the base, `_R` its mirror image; the table says which legs each goes on. The duster is for the left claw, the leg mop for the right; each exists in one hand only. Every part is at least 2 mm in each direction and 10 mm long.")
    A("\"Thinnest section\" is measured on the mesh between opposite faces (walls, webs, rings round holes and nut pockets; sampling error about 0.1 mm); limit 1.6 mm for every part, tools included.")
    A("The base's own leg parts had thinner places (0.2 to 1.3 mm round screw holes, bosses and one web); `fixes.py` lists each one and what was added. The files here are the corrected parts.\n")
    A("**Second pass after the independent probe** (`_src/wall_probe/wall_probe.py`, results in `../WALLS.md`; it measures the STEP faces themselves and also lists thin EDGES, which it does not fail). Changed so that no wall is left at the 1.6 mm limit: "
      "claw shin housing wall 1.6 -> 1.8 (finger journal 2.0 long) and the web under its rail lock 1.65 -> 1.85; hip bracket beside the knee case screw, tub columns beside the cap nut slots and the dock's magnet webs 1.6 -> 1.8; TPU shoe pad and outer wall 1.8 -> 2.1 and its sole 2.0 -> 2.2 (the probe asks 2.0 of TPU). "
      "Edges it listed and what was done: claw shin, 1.15 mm across each housing corner between an ear slot and the 4 mm round outside: corners now 2 mm round, 2.0 mm; cover, roof edges 0.4 to 0.8 mm (the outer edge's round had run on round the whole roof): only the outer edge is rounded now, the others are square and 2 mm; "
      "scoop lip: the tray keeps a 0.6 mm lip on purpose, now along both sides (below). Left as they are, with the reason: "
      "the 58 deg corners of the three tool rails (tub nose, shin, claw shin) are the sharp edges of a solid dovetail 4 mm deep, not walls, and the mating slot has clearance there; "
      "hip cap, 0.9 mm under each countersink: the ring under an M3 countersunk head, which sits on the tub's column and is only squeezed; "
      "finger, 1.3 mm: a corner on the outline of the solid hub (where its round meets the arm), 52 deg, nothing thin behind it; "
      "scoop tray lips, 0.6 mm at 45 deg: the two side edges of the 2 mm floor, kept thin so that a pushed brick rides up instead of stopping against it.\n")
    T6, G, TL, cfg, gr, sc, nose = m.T6, m.G, m.TL, N["cfg"], R["grip"], R["scoop"], R["nose"]
    hipr = lambda n: f"{nose[n]['hip'][0]:+.0f} to {nose[n]['hip'][1]:+.0f} deg"
    dk = lambda t: "passed" if R["dock_ok"][t] else "FAILED"
    A("## Tools (set of 2026-12-24: these six and no others)\n")
    A(kit.md_table(("tool", "files", "where it mounts", "how fitted", "changed by the robot itself?", "what was checked"), [
        ("gripper_leg", "cshin_L/R, finger_L/R, cap_L/R, tpu_shoe_L/R, tpu_fpad", "both front legs: the claw IS the shin", "built into the leg; one MG92B-size micro servo each", "always on",
         f"finger opens {R['finger'][0]:.0f} deg against its own claw, {R['finger'][1]:.0f} deg in the drawn stance; shut on its pad; assembly of finger and micro servo (base proofs 7, 8)"),
        ("gripper_chassis", "gripper_chassis_body, gripper_chassis_finger", "nose rail", "slides down the rail onto its stop, one M3 x 14 from the front into the nose's nut; one MG92B-size micro servo, shaft down, on its ears (2 x M2 x 10, washers, nuts)",
         "no: fitted by hand", f"jaws open {gr['open']:.0f} deg = {gr['gap']:.0f} mm at the tips (need 35), clear of the robot with tools in the claws; shut on a 2x4 brick lying on the floor {gr['ahead']:.0f} mm ahead of the nose, robot in the drawn standing stance; "
         f"servo and jaw can be put in; lead way empty; lock driver path; front hips still swing {hipr('gripper_chassis')}"),
        ("scoop", "scoop_tray", "nose rail", "as above, one M3 x 14; no servo, no lead", "no: fitted by hand",
         f"standing clash-free; tray {sc['up']:.0f} mm above the ground when standing, on the ground with the thighs at {sc['al']:.1f} deg instead of {b.A0:.1f} (whole robot clash-checked); "
         f"a front leg's sweep with solids (below); front hips swing {hipr('scoop')}"),
        ("mop_chassis", "mop_chassis (+ bought hook-and-loop pad)", "nose rail", "as the scoop, one M3 x 14", "no: fitted by hand",
         f"standing clash-free with the pad drawn {T6.SOFT_P:.0f} mm thick, pad on the ground in the drawn stance; front hips swing {hipr('mop_chassis')}"),
        ("mop_leg", "mop_leg_R (+ bought hook-and-loop pad)", "RIGHT claw, wedge handle; parked in the dock's right socket", "claw-held, no latch; magnet pair holds it in the dock",
         f"YES, at the dock: {dk('mop_leg')}", "the same four checks, run on the left side with the duster parked on the right (the mirror image of the robot as drawn)")]))
    A("\n**What shares the nose.** There is one nose rail and the dock, the chassis gripper, the scoop and the chassis mop all need the same floor space ahead of it, which is also where the claws swing in to take or park a tool. "
      "So ONE of the four is fitted at a time, each with the same single M3 x 14. Checked combinations:")
    A("- dock on: duster and leg mop parked or in the claws; the robot changes them by itself. No chassis gripper, scoop or chassis mop.")
    scoop_text(m, N, A)
    A("- gripper_chassis, scoop or mop_chassis on (dock off): the claws work as grippers, or carry the duster (left) and the leg mop (right), put into the claws by hand; standing clash-checked with both carried. The robot cannot put them down by itself until the dock is back.")
    A("\nMass and front knee torque by what is fitted (basket full; the nose weight moves the centre of mass forward, so the front foot of a trot pair carries more than half):\n")
    A(kit.md_table(("fitted", "tools add g", "robot g, basket empty", "basket full", "centre of mass mm", "front foot's share", "front knee kg.cm", "of stall"),
                   [(c["label"], f"{c['add']:.0f}", f"{c['empty']:.0f}", f"{c['full']:.0f}", f"{c['xcg']:+.1f}", f"{100 * c['share']:.0f} %", f"{c['knee']:.2f}", f"{100 * c['knee'] / b.RATED_KNEE:.0f} %") for c in cfg.values()]))
    A(f"\nRobot without any tool: {N['core']:.0f} g. Cloth and pads are taken as {m.SOFT_G['duster_soft']:.0f}, {m.SOFT_G['mop_leg_pad']:.0f} and {m.SOFT_G['mop_pad']:.0f} g, the gripper's screws, horn and lead as {m.GRIP_FIX_G:.0f} g (ASSUMED).\n")
    A("## Screws, nuts and bought parts\n")
    A(kit.md_table(("item", "qty", "where"), [
        ("M2 x 6 tapping (PHS, ROBOTIS)", 48, "horn side of every joint: 4 per joint, 12 joints, through a 3 mm plate"),
        ("M2 x 8 tapping", 48, "idler side of every joint: 4 per joint, through plate and boss"),
        ("M2 x 10 tapping", 32, "servo cases: 2 per hip (from below), 4 per knee (through the cradle walls), 2 per ankle (horn side)"),
        ("M2 x 12 tapping", 8, "ankle servo cases, idler side: 2 per leg"),
        ("M2 x 10 machine + M2 nut", 4, "micro servo ears, 2 per claw (loose nut under the ear, reached through the open pocket)"),
        ("M2 x 8 machine + M2 nut", 2, "claw caps (nut in a slot beside the thumb)"),
        ("M3 x 20 button head + M3 nut", 8, "four per cover: through cover, spacer, (left: main board,) standoff and well wall into a nut in a hex pocket on the well side"),
        ("M2.5 x 8 pan head + M2.5 nut", 8, "Pi Zero 2 W, four each: from the inside through the Pi and the cover's post into a nut in a hex pocket in the cover's outer face"),
        ("M2 x 8 + M2 nut", 8, "AI Cameras, four each: from behind through the camera board into the mount's bar; the nut slides into a slot from the bar's outer side"),
        ("M3 x 12 countersunk", 1, "camera mount: replaces the front hip cap's REAR M3 x 10 (same nut); the cap's front screw stays under the plate"),
        ("Raspberry Pi Zero 2 W (no header)", 2, "on the right cover; leads soldered to the header pads on the underside"),
        ("Raspberry Pi AI Camera", 2, "navigation and tooling, on the camera mount"),
        ("camera cable for the Pi Zero (22-way, 0.5 mm pitch), 300 mm", 2, "ASSUMED obtainable in this length and 11.5 mm wide throughout; the camera comes with 200 mm cables, which the drawn ways (see Electronics) exceed"),
        ("M3 x 10 countersunk + M3 nut", 4, "hip caps, 2 each (nuts in slots in the two columns between the hip servos)"),
        ("M3 x 14 + M3 nut", 1, "nose rail lock: the same screw and nut for the dock, gripper_chassis, scoop or mop_chassis, whichever is on"),
        ("disc magnet 6 x 2 mm", 4, "one in each socket roof, one in each tool's taper (duster, leg mop), glued, poles to attract (ASSUMED enough to hold a tool)"),
        ("MG92B / MG90S micro servo with single-arm horn and horn screw", 1, "in gripper_chassis (the two claws have one each, see Servos)"),
        ("M2 x 10 machine + M2 washer + M2 nut", 2, "gripper_chassis servo ears: from above through the mount plate (washer under the head, the hole is a slot), loose nut under the ear"),
        ("microfibre cloth strip, about 25 x 120 mm", 1, "duster: threaded through the tongue's three slots and wrapped round it (drawn 4 mm thick, ASSUMED)"),
        ("hook-and-loop tape, hook side, self-adhesive", "2 pieces", f"under mop_chassis ({G.MP_L:.0f} mm long, {2 * G.MP_WB:.0f} to {2 * G.MP_WF:.0f} wide) and under mop_leg ({TL.XP - TL.X0:.0f} x {TL.Y1 - TL.Y0:.0f} mm)"),
        ("microfibre pad cut to the two plates", 2, "mop_chassis and mop_leg (drawn 4 mm thick with the tape, ASSUMED)"),
        ("ROBOTIS X330 idler set (idler horn, cap, M2.6 x 6)", 12, "ASSUMED fitted to every servo"),
        ("glue for TPU", "-", "finger pads; shoes if loose")]))
    A("\nNo standoffs: the main board stands on printed bosses, the Pis on the right cover's printed posts.\n")
    electronics(m, N, A)

    A("## Servos\n")
    A("- 12 x Dynamixel XL330 size: 8 x XL330-M077 (hips, ankles), 4 strong ones at the knees (taken as XL330-M288, 5.3 kg.cm stall; an XC330-M288 fits the same cradle). One 5 V TTL bus.")
    A("- 3 x MG92B / MG90S micro servo: one per front claw and one in gripper_chassis, PWM, one 3-wire lead each to the main board.\n")
    A("## Lead ways (each checked empty with a keep-out solid)\n")
    A("- Camera ribbons and the Pis' leads: see Electronics.")
    A("- Main board (left pod) and Pis (right pod): slots in the foot of each well wall (two per side) lead from the 3 mm space under the basket into the pod, under the board's lower edge (3 mm) to its outer face.")
    A("- Hip: bay-side header, plug in from below through the notch in the pocket floor, through the window in the well's end wall into the well's corner (the basket is scalloped away there), down under the basket.")
    A("- Knee and claw: from under the basket up the 4 mm duct between the basket's end and the well's end wall, through a window beside the inner column into the gap between the two hip servos, up through the hip cap's hole (12 x 5.5 mm), free loop to the notch in the cradle's tail.")
    A("- Ankle: knee servo's upper header, over the thigh's cross bar (slot), to the foot servo's upper header (base).")
    A("- gripper_chassis: out of the servo's upper end, back beside the saddle, through the clip (a slit in the saddle's right side), up over the nose and down the right hip cap's lead hole with the knee and claw leads.")
    A("## Assembly order\n")
    for i, t in enumerate((
            "Hip servos (idler sets on) down into the tub pockets, 2 x M2 x 10 each from below; plug each lead from below and pass it through the window into the well.",
            "Nuts into the four column slots (from above, through the gap between the columns); knee and claw leads up the gaps; hip caps on, 2 x M3 x 10 countersunk each.",
            f"Legs as the base: bracket onto the hip's horn and idler (4 + 4 screws, before the knee servo), knee servo into the cradle (4; turn the hip to {R['knee_screw_deg'] or 0:.0f} deg for these, at 45 deg a pod is in the driver's way), thigh (4 + 4), foot servo (2 + 2), shin (4 + 4). Claws on the bench first: finger, micro servo, ear screws, cap, pads, shoe.",
            "Camera mount, after the front legs (with it on, a driver cannot reach the front knee servos' inner case screws; it comes off with one M3), on the bench: navigation camera against the uprights (4 x M2 x 8 from behind, nuts in the side slots), then the tooling camera on the arms; plug both ribbons. Mount onto the front hip cap (tongue into the top of the nose's nut slot), M3 x 12 through plate and cap; ribbons back over the plate, down the front duct, under the basket (one flat fold), out through the right front foot slot.",
            "Right side: both Pis onto the right cover's posts, parts towards the cover (4 x M2.5 x 8 each from inside, nuts in the outer pockets); solder or plug their leads, plug the ribbons, then the cover on and four M3 x 20. To get at a Pi, its SD card or its USB and HDMI sockets later: four M3 out, the cover comes away with both Pis; no leg is touched.",
            "Left side: leads through the foot slots; board onto its four standoffs from outside, plug it; cover on over it; four M3 x 20 from outside, each into a nut held in its pocket from inside the well.",
            "Bail: squeeze its arms together and let the pins spring into the flange's ears. Lower the basket into the well; its flange lands on the two roofs.",
            "Dock down the nose rail onto its stop, M3 x 14 from the front; magnets glued in; hang the duster in the left socket and the leg mop in the right from below.",
            "gripper_chassis, on the bench: micro servo up into the mount plate's window (shaft down), 2 x M2 x 10 with washers from above into nuts held under the ears; horn on the shaft, moving jaw up onto the horn, horn screw from below. Lead into the saddle's clip.",
            "To change what is on the nose: undo the M3, lift the dock or tool up off the rail, slide the other one down, M3 back in. Cloth through the duster's slots; hook tape and pads under the two mop plates.")):
        A(f"{i + 1}. {t}")
    A("\n## Headline numbers\n")
    s, s2 = N["size"], N["size2"]
    A(f"- Standing size: {s[0]:.0f} x {s[1]:.0f} x {N['top']:.0f} mm with the dock and parked tools ({s2[0]:.0f} mm long with nothing on the nose; " + ", ".join(f"{nose[n]['size'][0]:.0f} with {n}" for n in nose) + ").")
    A(f"- Body {2 * m.HWO:.0f} mm wide over the covers. Belly {m.ZF0 - b.FLOOR:.0f} mm above the floor (base 24).")
    A(f"- Heights above the floor: leg tops {b.KZ + b.W / 2 + 3.0 - b.FLOOR:.0f}, basket rim {m.RIM - b.FLOOR:.1f}, folded bail {m.ZC1 + 0.3 + m.BAR_H - b.FLOOR:.1f}, the two ears {m.PIVZ + m.EAR_R - b.FLOOR:.1f} mm.")
    A(f"- Hip axes at X +-{m.XH:.0f}, Y +-{m.YH:.0f}: {m.XH - 64.8:.1f} mm further out fore and aft than the base, so that the 60 mm tall board (and the two Pis, one above the other, opposite) pass between the knee cradles' circles.")
    A(f"- Mass without battery: {N['core']:.0f} g with nothing on the nose (12 servos {12 * b.SERVO_G:.0f}, 2 micro servos {2 * b.MICRO_G:.0f}, electronics {m.BOARDS_G:.0f} ASSUMED, screws, magnets, idlers and leads {m.FIX_G:.0f} ASSUMED, prints the rest); "
      f"{cfg['dock']['empty']:.0f} g with the dock and its two tools; heaviest on the front knees: {cfg[N['heavy']]['label']}, {N['mass']:.0f} g. All printed files together weigh {N['g_nylon'] + N['g_tpu']:.0f} g, but they are never all on the robot at once.")
    A(f"- Basket: {N['cav']:.0f} ml, {N['nbr']} LEGO 2x4 bricks loose (volume x 0.45 / 5.73 ml); inside {2 * (m.HXB - m.WT):.0f} x {2 * (m.HYB - m.WT):.0f} mm less the four scallops, {m.RIM - m.ZB - m.WT:.0f} mm deep; mouth {2 * (m.HXC - m.WT):.0f} x {2 * (m.HYC - m.WT):.0f} mm over the pods; lifts straight out by its bail.")
    tq = N["tq"]
    A(f"- Front knee torque standing in a trot (two feet down), heaviest combination ({cfg[N['heavy']]['label']}): {tq['empty'][0]:.2f} kg.cm empty, {tq['full'][0]:.2f} with the basket full ({N['full']:.0f} g), against {b.RATED_KNEE} kg.cm stall (XL330-M288): {100 * tq['full'][0] / b.RATED_KNEE:.0f} %, {'under' if tq['full'][0] < 0.5 * b.RATED_KNEE else 'OVER'} half. Table under Tools.")
    A(f"- Ankle torque in the same stance: {tq['full'][1]:.2f} kg.cm on the claw's sole against {b.RATED_M077} (XL330-M077): {100 * tq['full'][1] / b.RATED_M077:.0f} %. The shin is plumb.")
    A(f"- Clear joint ranges, dock on and tools parked (solids, servos, lead keep-outs and screw heads included, 1 deg): front claw leg {rng(cl)}; rear leg {rng(rr)}.")
    A(f"  Forward hip swing of a front leg stops at: {', '.join(cl[0][2]) or 'nothing'}; backward at: {', '.join(cl[0][3]) or 'nothing'}.")
    A(f"- Finger opens {R['finger'][0]:.0f} deg against its own claw, {R['finger'][1]:.0f} deg in the drawn stance.")
    A(f"- Tool dock: a claw stands over its tool with the hip at {m.TH_D:+.0f} deg (toed in), thigh {m.AL_S:.0f} deg up and the shin plumb. The tool goes up {m.CONE + 1:.0f} mm into its socket by knee and ankle together; "
      f"sideways drift on that path at most {max(abs(p[2]) for p in R['path']):.2f} mm, never less than {R['path_margin']:.2f} mm inside the socket's clearance (10 deg taper, {m.SLK} mm per side when seated). "
      f"To let go the finger opens and the hip alone turns {R['release_deg']:.0f} deg; to take a tool the same backwards. No latch: the handle is a wedge, wider at the bottom, between the thumb's pad and the finger's pad.\n")
    A("## Changes from the concept (r4_boards_on_edge)\n")
    A(f"- Resized for the XL330 base: hips at X +-{m.XH:.0f} (concept +-86), pods {2 * m.HWO:.0f} mm apart outside (concept 104), belly pan 4 mm lower than the base's so that the roofs stay under the leg tops.")
    A("- Dock moved from a mast on the left cover to a block on the nose rail with two downward sockets (as r4_sorting_bins): duster for the left claw, leg mop for the right.")
    A("- Tool set of 2026-12-24: rake, magnet wand and sweep blade are gone; gripper_chassis, scoop, mop_chassis, duster and mop_leg are new (`tools6.py`; the scoop, a plain tray that a front leg sweeps into, is in `scoop3.py`). The dock block and its sockets are unchanged; the nose rail is shared one at a time.")
    A("- Walls 2.0 mm (concept 1.6); board standoffs 10 mm with a hex nut pocket that keeps 1.6 mm round the nut; covers without sunk heads (button heads stand 1.7 mm proud) and with symmetric slots, so one cover file serves both sides.")
    A("- Basket: flat flange on the roofs with a 3 mm lip instead of the concept's sloped collar and 12 mm rim; 4 mm shorter at each end for the lead ducts. Handle: a sprung bail on printed pins (concept: two M3 pivots), because the lip is too low for a screw pivot.")
    A("- Hip caps with a lead hole each side of the centre; hip end stops shortened to tabs so that an EH plug passes between the hips.")
    A("- Base leg parts corrected for thin sections (see `fixes.py`).\n")
    A("## Assumed, checked, not checked\n")
    A("ASSUMED: everything the base README lists (idler sets on all 12 servos, usable thread depth in the case, knee servo = XL330-M288, MG92B horn fit in the finger, EH plug turning in the 5 mm gap); 11.4 mm is enough for the tallest part or plug on a board's outer face and 3 mm behind it; connector positions (cover windows are placeholders); boards 60 g; fixings and leads 35 g; a 6 x 2 mm magnet pair holds a tool in its socket; joint accuracy good enough for the 0.15 to 1.9 mm lead-in; cloth and pads 4 mm thick and their weights; the MG92B horn fit in the chassis gripper's jaw (same recess as the claws'); where the MG92B lead leaves its case; the horn fit in the scoop's finger (same recess again); that a brick slides rather than turns or jams when the finger pushes it; a 2x4 brick is 31.8 x 15.8 x 9.6 mm.\n")
    A("CHECKED by the script:")
    A(f"- every STEP re-imported: one valid solid, volume as built ({len(rows)} files): {'all good' if N['okall'] else 'FAILED'}")
    A("- size rule (2 x 2 x 10 mm) and thinnest section of every part (table above)")
    A("- whole robot standing with the dock on and both tools parked, every solid against every other (printed parts, servos, horns, lead keep-outs, screw heads, boards with placeholder parts, cloth and pads)")
    A("- the same with gripper_chassis, scoop and mop_chassis in turn on the rail and the duster and leg mop held in the claws; each nose tool slid down the rail, its lock's driver path, and the front hip's clear swing with it on")
    A("- gripper_chassis: jaw opened in 10 deg steps, shut on a brick on the floor, servo and jaw put in, ear screws' driver path, lead way")
    A("- scoop: robot lowered onto it; a front leg's sweep as a chain of real poses, leg and brick as solids against everything, and the support triangle (see The scoop)")
    A("- the lead ways above, as keep-out solids against every part")
    A("- knee cradles swept -5..150 deg against chassis and basket; bail swung 0..90 deg; basket lifted out 0.5..80 mm with the bail up")
    A("- dock, for the duster and for the leg mop (each tried in the left claw with the other parked on the right): claw shut on the seated tool (whole robot); the insertion path in 1 mm steps with the tool in the claw; the tool carried away below the dock by 48 deg of hip; release (finger opening, then 33 deg of hip in 3 deg steps) against the parked tool, the dock, the other tool, chassis and legs; the tool's lowest point stays above the floor on the path")
    A("- joint ranges above; finger shut on the pad")
    A("- assembly, by moving solids along their paths: the base's eight proofs for one leg (hip servo into its pocket in THIS tub, bracket onto horn and idler with the cap on, knee servo, thigh, foot servo, both shins, finger, micro servo); board onto its standoffs, cover over it, hip cap onto the servos, basket into the well with everything else in place, dock down the rail")
    A("- driver path (3.2 mm shaft, 45 mm long): the base's nine sets with this tub and the caps, the eight board screws from outside with the robot standing, the dock lock from the front\n")
    A("NOT checked: strength and stiffness (the dock is a 40 mm cantilever on one M3 and the rail); print tolerances; the bail's spring-in (worked out by hand: about 0.7 % strain for 2.4 mm per arm); the lead loops themselves; both leg tools were checked in the left claw only (the right claw is its mirror image); "
      "picking, balance and brick packing (the concept's searches were not re-run for this size); the other hand's approach while one claw holds a tool; whether the magnets hold a tool while walking; how well a 0.7 deg over-shut jaw holds a brick (no pad on the chassis gripper's jaws); whether cloth and pads stay on; "
      "walking with a tool held in a claw (its underside is 2 mm below the sole, so that foot cannot be stood on flat); the mop plate dragging on a real floor; the scoop on a real floor and with real friction (the leg sweep is a push-out model without friction or turning, and the brick is drawn level as it crosses the lip); whether the micro servo's torque is enough for several bricks at once; the stiffness of the scoop's servo bracket and fence; the front-foot share in the torque table is a plain lever estimate, not a gait simulation.")
    open(os.path.join(m.OUT, "PARTS.md"), "w").write("\n".join(L) + "\n")
    print("PARTS.md written", flush=True)


def electronics(m, N, A):
    b, R, EL = m.b, N["R"], m.EL
    vw, sw = R["view"], R["swing"]
    xh80 = math.ceil(m.XH - (100 - 80) / 2)
    A("## Electronics (changed 2026-12-24: one main board, two Pi Zero 2 W, two AI Cameras; no second board, thermal camera or lidar)\n")
    A(f"- **Main board** (100 x 60 x 1.6 mm placeholder, hole pattern as before): on edge in the LEFT pod, 3 mm behind it and {m.COMP:.0f} mm for parts on its outer face (was 11.4; both covers moved out 0.6 mm for this).")
    A(f"- **Both Pis** in the RIGHT pod, one above the other (tooling below, navigation above), camera connector forward, header edge up. They are screwed to eight posts on the right cover (`cover_pi.step`), parts towards the cover ({m.POST} mm posts, the Pi's 4 mm of parts fit between), "
      "so the cover comes off with both Pis on it: four M3 screws, no leg removed (pulled off 35 mm in steps against the standing robot: clear). "
      "No header can be fitted on the top face (5.2 mm to the cover); leads go to the header pads on the underside, which faces the well wall. "
      "USB, HDMI and the SD card cannot be used with the cover on; with the cover in the hand they are free.")
    A(f"- **Cameras** on one printed mount (`cam_mount.step`) on the front hip cap, centre line. Navigation camera: level, lens {vw['nav_h']:.0f} mm above the floor, its front just behind the nose's face so that nose tools still slide down the rail. "
      f"Tooling camera: above and ahead of it, {m.PITCH_T:.0f} deg below level, lens {vw['tool_h']:.0f} mm above the floor; it overhangs the rail, which a nose tool is free of after 25.5 mm of lift (checked to 26 mm). "
      "It is the highest thing on the robot. Lower is not possible here: beside the centre line the knee cradles sweep past, and one camera board (25 mm) fills the strip they leave, so the two cameras sit one above the other.")
    A(f"- **Ribbons** (drawn {vw['rib']['nav']:.0f} mm navigation, {vw['rib']['tool']:.0f} mm tooling; 300 mm cables, the rest is the slack that lets the Pi cover come off): from the cameras back over the mount's plate, down the front end duct between basket and well wall, back under the basket, one flat fold, "
      "out through the right front foot slot, up the well wall's outer face, a second fold forward, round the Pi's front end into its connector. Every bend 3 mm radius or more (ASSUMED minimum; the folds are flat creases, as such cables are commonly routed, also ASSUMED acceptable). They cross no joint. "
      "Pis' leads: down the Pis' undersides, through the foot of the well walls, under the basket to the main board.")
    A("\n**What the tooling camera sees** (share of sample points inside its field of view / share inside it and not hidden; 66.3 x 52.3 deg from the product brief). "
      f"It sees the floor from {vw['foot'][0][0]:.0f} mm ahead of the nose ({2 * abs(vw['foot'][0][1]):.0f} mm wide there) to {vw['foot'][2][0]:.0f} mm ahead ({2 * abs(vw['foot'][2][1]):.0f} mm wide). "
      f"A claw's pick spot is a 20 mm disc on the floor under its jaw; \"stance\" is the drawn stance (hip {b.SPLAY:.0f} deg), \"reach\" the claw reaching in and forward, sole {vw['reach_xy'][0]:.0f} mm ahead of the nose and {vw['reach_xy'][1]:.0f} mm out (hip {vw['reach']:.0f} deg), finger open.\n")
    keys = ["left claw, stance", "right claw, stance", "left claw, reach", "right claw, reach"]
    f = lambda v: f"{100 * v[0]:.0f} / {100 * v[1]:.0f} %" + (f" ({', '.join(sorted({x.split(':')[-1] for x in v[2]}))})" if v[2] else "")
    rows = []
    for cn, row in vw["V"].items():
        ex = [k for k in row if k not in keys and k != "nav blocked"]
        rows.append((cn,) + tuple(f(row[k]) for k in keys) + ((ex[0] + ": " + " / ".join(f(v) for v in row[ex[0]])) if ex else "-", f"{100 * row['nav blocked'][0]:.0f} %" + (f" ({', '.join(row['nav blocked'][1])})" if row['nav blocked'][1] else "")))
    A(kit.md_table(("on the nose", "left claw, stance", "right claw, stance", "left claw, reach", "right claw, reach", "nose tool's work area", "navigation camera's view blocked within 400 mm (walking, by)"), rows))
    A("\nIn brackets: what hides the rest. Geometry only: no lens distortion, focus (20 cm to infinity per the brief, so the work area is nearer than best focus) or lighting.\n")
    A(f"**Front hip swing** (angle of the leg seen from above, 0 = straight ahead, 90 = straight out to the side; drawn stance {b.SPLAY:.0f} deg; smaller is forward). Clear range of each front hip with everything else standing; legs with servos, lead keep-outs, claw and held tool included:\n")
    rows = []
    for cn, d in sw.items():
        hold = "empty" if cn in ("dock", "cameras only") else "duster / leg mop held"
        rows.append((cn, hold) + tuple(f"{d[s][0]:+.0f} to {d[s][1]:+.0f} ({b.SPLAY - d[s][0]:.0f} forward, {d[s][1] - b.SPLAY:.0f} back; stops: {', '.join(d[s][2]) or 'none'} | {', '.join(d[s][3]) or 'none'})" for s in ("left", "right")))
    A(kit.md_table(("on the nose", "claws", "front left hip", "front right hip"), rows))
    A("\nThe script fails if any of these is less than 15 deg either way.\n")
    A(f"**If the main board became 80 x 50 mm** (estimate, not built): the pods are as long as the board and the hips sit just beyond them, so the hip axes could move in from X +-{m.XH:.0f} to about +-{xh80} and the robot would be about {2 * (m.XH - xh80):.0f} mm shorter. "
      f"The basket loses the same length: roughly {N['cav'] * (1 - (m.XH - xh80) / m.HXB):.0f} ml instead of {N['cav']:.0f}. "
      "Height and width would not change: the Pi pod needs 61 mm for two Pis one above the other whatever the board's height, and the width comes from the 12 + 3 mm allowance, not the outline. "
      "A Pi (65 mm) with its ribbon's turn in front of it still fits an 80 mm pod, with about 4 mm to spare.\n")
    A(f"**Could the body be smaller now?** Not for free. The second board's pod is still needed for the Pis, at the same height and length. Its depth could drop by 5 to 6 mm, "
      "which would make the body that much narrower on the right only and the tub, basket and flange lopsided; not done. The cameras add height instead (above).\n")
    A("Sources of every bought part's dimension, and what is ASSUMED, are listed at the top of `elec.py`.\n")


def scoop_text(m, N, A):
    b, sc, S3 = m.b, N["R"]["scoop"], m.S3
    SW, SUP = sc["SW"], sc["SUP"]
    A(f"\n**The scoop** (changed again 2026-12-24, evening: no finger and no servo; the legs do the scooping). A plain tray {sc['wide']:.0f} mm wide and {sc['deep']:.0f} mm long inside, lying ahead of the nose, "
      f"with a back wall (at the nose) and a front wall {S3.WH:.0f} mm high and NO side walls: each long side is a mouth with a lip {S3.LIP} mm high and a 45 deg ramp. "
      f"Why at the sides: a front hip cannot turn its leg further in than about 6 deg short of straight ahead (the hip bracket meets the tub), so a front foot never reaches the centre line ahead of the nose and cannot pull a thing straight back over a front lip. "
      f"It can set its foot down outside a thing lying beside the tray and draw it inward over the side lip. The left leg serves the left mouth, the right leg the right one. "
      f"The tray is only as wide as a foot can push across ({sc['wide']:.0f} mm): the foot stops with the hip {-sc['hip_in']:.0f} deg inside straight ahead.")
    A(f"\nTo pick up, the robot stands still, lowers its body {sc['up']:.0f} mm (thighs {b.A0:.1f} -> {sc['al']:.1f} deg) so that the tray lies on the floor, sets the rear foot of the sweeping side forward (rear hip to {SUP['rl']:.0f} deg), lifts the front foot, "
      f"puts it down beyond the thing with the sole {sc['foot_up']} mm above the floor and draws it straight inward. Angles: hip as under Front hip swing; thigh = angle of the thigh above level; shin = angle between thigh and shin (the script's own three joint angles). "
      f"The XL330 turns all the way round, so the limits are what touches: every pose below was clash-checked as solids, and the thigh was kept above {sc['lim'][0]:.0f} deg (single-joint clear range ends at -30).\n")
    rows = []
    for label, d in SW.items():
        q0, q1 = d["q"]
        rows.append((label, f"hip {q0[0]:+.0f}..{q1[0]:+.0f}, thigh {q0[1]:+.0f}..{q1[1]:+.0f}, shin {q0[2]:+.0f}..{q1[2]:+.0f}", ", ".join(d["leg"]) or "clear", ", ".join(d["brick"]) or "clear",
                     f"{d['n'] - len(d['fail'])} of {d['n']}" + (f" (not: {'; '.join(d['fail'])})" if d["fail"] else "")))
    A(kit.md_table(("sweep", "joint angles used, deg", "leg (and held tool) against tray, nose, cameras, chassis, other legs, floor", "brick against everything", "bricks ending wholly on the tray's floor"), rows))
    A(f"\nBricks tried: a 2x4 with its centre 20, 30 and 40 mm outside the side lip, long side towards the tray and along it, at the tray's middle and 15 mm ahead of and behind it. "
      f"Model: the brick's outer edge is never beyond the leg's inner face (taken from the leg's solids at each 3 mm step); no friction, no turning of the brick. For the brick 15 mm ahead of the middle the foot is 4 mm behind the brick's own middle (it does not reach further out there), so a real brick would turn a little. "
      f"A brick lying where the front foot stands (the feet stand 5 to 33 mm ahead of the nose, 62 to 90 mm out) is in the sweep's way only until the foot is lifted.")
    A(f"\nSupport with one front foot in the air: centre of mass {SUP['xcg']:.1f} mm ahead of the middle (basket empty, ASSUMED on the centre line). Three feet as they stand: {SUP['plain']:+.1f} mm from the support triangle's edge (negative = outside, the robot would tip onto the tray). "
      f"With the rear foot of the sweeping side set forward: {SUP['prep']:+.1f} mm; with the sweeping leg stretched out as well: {SUP['out']:+.1f} mm; counting the tray, which lies on the floor: {SUP['tray']:+.1f} mm.\n")
