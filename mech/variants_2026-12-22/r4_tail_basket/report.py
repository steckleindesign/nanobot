"""Prints the labelled numbers of r4_tail_basket from the analysis. Called by r4_tail_basket.py; returns the ones the sheet uses."""
import math
import numpy as np
from geo import *
def numbers(G):
    R, info, PTS, s, mass, com0, bn, ml, LOAD_AT = (G[k] for k in ("R", "info", "PTS", "s", "mass", "com0", "bn", "ml", "LOAD_AT"))
    KG, full = mass / 1000, G["CAPACITY"]["g"]
    dn = Tr(0, 0, -FLOOR)
    legs = [(n, dn @ M) for n, M in scene() if n not in BODY + MOVED]
    robot = [(n, dn @ M) for n, M in scene() if n not in ("rack", "mast", "camera") + MOVED]
    every = [(n, dn @ M) for n, M in scene()]
    lo, hi = extent(PTS, robot); la, ha = extent(PTS, every)
    clo, chi = extent(PTS, [(n, dn) for n in ("tub", "deck", "rail_tail", "rail_front")])
    legtop = max(info[n][2][2] for n in ("coxa", "knee")) - FLOOR
    ff, fr = foot_goal(True), foot_goal(False)
    foot_x = XH + ff[0]
    h, hu, hn, k, j = (R[q] for q in ("hip", "hip_up", "hip_nose", "knee", "ankle"))
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.0f} mm with the basket, without tools, rack and mast (stock 279 x 229 x 102); with them {ha[0]-la[0]:.0f} x {ha[1]-la[1]:.0f} x {ha[2]:.0f}")
    print(f"chassis: {chi[0]-clo[0]:.0f} x {2*(YH+cc.OFF):.0f} x {DZ1-ZF0:.1f} mm; the basket stands {hi[0]-chi[0] if 0 else info['basket'][2][0]-chi[0]:.0f} mm past it")
    print(f"stance: {2*XH+ff[0]+fr[0]:.0f} x {2*(YH+ff[1]):.0f} mm; tail feet at X {foot_x:.0f}, basket from {X0:.0f} to {info['basket'][2][0]:.0f}, so it ends {info['basket'][2][0]-foot_x:.0f} mm behind them")
    print(f"belly: {ZF0-FLOOR:.1f} mm, same under the basket")
    print(f"body top: lid {DZ1-FLOOR:.1f} mm, basket rim {RIM0-FLOOR:.0f} to {RIM1-FLOOR:.0f}, parked tools {max(mv(M_DOCK, PTS['rake'])[:, 2].max(), 0)-FLOOR:.0f}, mast {info['mast'][2][2]-FLOOR:.0f}")
    print(f"leg top: {legtop:.1f} mm")
    cr, tl = R["crouch"], R["tall"]
    print(f"lowest crouch: {cr['h']:.1f} mm without tools, rack and mast" if cr else "lowest crouch: none found")
    if cr: print(f"    (grid search over knee and ankle) with the mast {info['mast'][2][2]-cr['floor']:.0f}, with parked tools {mv(M_DOCK, PTS['rake'])[:, 2].max()-cr['floor']:.0f}; full basket's rim {RIM0-cr['floor']:.0f}")
    print(f"tallest stand: belly {tl['belly']:.1f} mm, knee {tl['tq']:.1f} kg.cm" if tl else "tallest stand: none")
    tot = pcs = 0
    for n, q in PRINTED:
        v = info[n][0] + (info["rail_shin"][0] if n == "shin" else 2 * info["rail_tail"][0] if n == "tub" else 0)
        tot += q * v / 1000 * NYLON; pcs += q
        print(f"    {n:7s} {v/1000*NYLON:5.1f} g x{q}")
    tpu = sum(q * grams(n, info) for n, q in (("shoe", 2), ("fpad", 2), ("boot", 2)))
    print(f"printed: {tot:.0f} g nylon in {pcs} pieces, TPU {tpu:.0f} g in 6")
    print(f"hip swing: rear (claw) {SPLAY-h[0]:.0f} towards the tail / {h[1]-SPLAY:.0f} towards the nose with the leg at walking height (stops {h[2]} / {h[3]}); thigh raised {SPLAY-hu[0]:.0f} / {hu[1]-SPLAY:.0f} (stops {hu[2]} / {hu[3]}); front (stock) {SPLAY-hn[0]:.0f} forward / {hn[1]-SPLAY:.0f} backward ({hn[2]} / {hn[3]})")
    print(f"knee range: {k[0]:+.0f} to {k[1]:+.0f} (stops {k[2]} / {k[3]})")
    print(f"ankle range: rear {j[0]:+.0f} to {j[1]:+.0f}, front stock -119 to +119")
    t0 = sc.torque(A0, PSI0, KG)
    wt = (centre(info, scene(), full, LOAD_AT)[1][0] + XH + fr[0]) / (2 * XH + ff[0] + fr[0])
    print(f"knee torque: {t0:.1f} kg.cm in a trot at {KG:.2f} kg, {sc.torque(A0, PSI0, KG+full/1000):.1f} with a full basket, of {RATED:.0f}; standing on four feet the tail pair carries {100*wt:.0f} % with a full basket")
    print(f"leg height: {legtop:.1f} mm")
    fo = R["fold"][1]
    print(f"folded: {fo['length']:.0f} x {fo['width']:.0f} x {fo['h']:.0f} mm with basket (hip {fo['theta']:+.0f}, thigh {fo['alpha']:+.0f}, shin {fo['psi']:+.0f}), front legs in that pose {R['fold_nose'][1] or 'clear'}; height without mast")
    rf = R["rake_floor"]
    print(f"reach: {XK+FEM+TIB:.0f} mm from the hip axis; highest touch {R['high'][0] if R['high'] else float('nan'):.0f} mm; with the rake on the floor {rf[0] if rf else float('nan'):.0f}")
    cl = [(n, M_thigh(0.0)) for n in ("link", "foot")] + [(n, M_shin(0.0, 0.0)) for n in CLAW_FIXED + CLAW_MOVING]
    lev = (sc.sole_pt(0, 0)[0] - XK) / 10
    print(f"payload: {(RATED/2-sc.own_moment(info, cl, XK))/lev*1000:.0f} g at the tip, knee at half rating; the claw's friction grip limits it to {2*sc.MU*sc.TQ/50.4/9.81*1000:.0f} g")
    print("tool mount: rear claws' jaws (cheeks and stop on the handle); 22 mm rail on every shin; nose rail free; tail rail holds the basket")
    print(f"per leg: rear {sum(grams(n, info) for n in ('coxa','link','cshin','cap','finger')):.0f} g nylon in 5 + 2 TPU, 1 micro servo; front {sum(grams(n, info) for n in ('coxa','link','shin','rail_shin')):.0f} g in 3")
    ld = R["lid"]
    print(f"lid space: {ld[1]-ld[0]:.0f} x {2*ld[2]:.0f} mm clear of the drawn-posture sweep; {legtop-DZ1+FLOOR:.1f} mm high; the rack's base takes 14 x 63 of it, the basket none")
    cp = np.array(inset(PLAN, BW))
    print(f"basket: {np.ptp(cp[:,0]):.0f} long x {2*21-2*BW:.0f}-{2*cp[:,1].max():.0f} wide x {RIM0-floor_z(X0,1):.0f} deep at the body, {RIM1-floor_z(PLAN[-1][0],1):.0f} at the far end; {ml:.0f} ml, {bn['bricks']} bricks loose (volume x 0.45 / 5.73 ml), {full:.0f} g; emptied by hand: slides up off the tail rail; rim {RIM0-FLOOR:.0f} mm above the floor; floor slopes {math.degrees(math.atan2(ZS2-ZB, PLAN[-1][0]-XS)):.0f} deg to the body")
    # why not the front claws
    nose_hip = -XH; need = math.hypot(X0 + BW - nose_hip, YH) - 0
    best = 0.0
    for al in np.arange(90, 112.1, 1.0):
        for ps in np.arange(-111, 85.1, 1.0):
            p = sc.sole_pt(al, ps)
            if p[2] >= RIM0: best = max(best, -p[0])
    print(f"front claws: a front claw would have to put its tip {X0+BW-nose_hip:.0f} mm behind its own hip axis to cross the basket's front wall; at rim height it gets {best:.0f}")
    d = R["drop"]; sh = R["shift"]; se = R["shift_empty"]
    bad = [x for x in R["path_hits"] + R["mid_hits"] if x]
    print(f"pick to basket: rear claw, either side. Drop: hip {d['theta']:.0f} (straight back = 0, minus = inwards), thigh {d['alpha']:.0f}, ankle {d['psi']:.0f}; brick centre {d['centre'][0]-X0:.0f} mm into the basket, {d['centre'][1]:+.0f} off its middle, falls {d['low']-floor_z(d['centre'][0],1):.0f} mm to the empty basket's floor; with a heap in the way it can let go higher, up to {d['high'][0]:.0f} mm (that pose not clash-checked by itself)")
    print(f"    body shift {math.hypot(*sh):.0f} mm ({-sh[0]:.0f} towards the nose, {-sh[1]:.0f} sideways) for a full basket, {math.hypot(*se):.0f} for an empty one; margin over the path {min(R['m_path'][0]):.1f} empty, {min(R['m_path'][1]):.1f} full; tips at {R['tip_pick']:.0f} g in the basket")
    print(f"    {len(R['path_hits'])} poses + {len(R['mid_hits'])} halfway: clashes {bad or 'none'}; standing legs {R['stance_hits'] or 'clear'}")
    for o in OBJ:
        q = R["grasp"][o]
        if q: print(f"    {o}: friction margin {q['margin']:+.0f} deg, lifts {q['F']*2*sc.MU/9.81*1000 if 0 else 0 or q['F']:.1f} N squeeze, floor pose {q['hits'] or 'clear'}, way to the basket {[x for x in R['obj_drop'].get(o, []) if x] or 'clear'}")
        else: print(f"    {o}: no grasp found")
        if q:                            # let go from above the rim: pose 10 of the path, before the claw dips in
            p = R["path"][10]
            V = mv(leg_mats(p[0], p[1], p[2])["shin"] @ sc.obj_matrix(q), PTS[SOL.get(o, o)])
            hit = [] if o == "brick" else R["obj_drop"][o][9]
            print(f"        let go above the rim (thigh {p[1]:.0f}, ankle {p[2]:.0f}): {'inside the basket in plan' if sc.pip(V[:, :2], np.array(inset(PLAN, BW))).all() else 'NOT fully inside in plan'}, {V[:, 2].min()-RIM1:.0f} mm above the rim, {hit or R['path_hits'][10] or 'clear'}")
    nm = dict(all="all four feet down", FL="a rear leg lifted (right; the left is its mirror image)", FR="the other rear leg", RL="a front leg lifted", RR="the other front leg")
    print("balance (margin of the centre of mass inside the feet, mm; tipping load = grams in the basket at zero margin):")
    for n, q in R["table"].items():
        if n == "all": print(f"    {nm[n]}: {q['m0']:.0f} empty, {q['mf']:.0f} full; tips at {q['tip']/1000:.1f} kg")
        else: print(f"    {nm[n]}: no shift {q['m0']:.1f} empty / {q['mf']:.1f} full; needs {math.hypot(*q['s0']):.0f} mm shift empty / {math.hypot(*q['sf']):.0f} full for 12; then tips at {'more than 20 kg' if q['tip'] is None else str(round(q['tip'])) + ' g'}")
    print("tool swap: chassis, basket, rack, tools against each other:", R["body_bad"] or "none")
    for e, sd, hh in zip(R["dock_err"], R["dock_side"], R["dock_hits"]):
        print(f"    {e[0]:4.0f} mm to go: off {sd:+5.2f} mm, tilt {e[2]:.1f} deg, twist {e[3]:.1f}, {hh or 'clear'}")
    print("    room before the open claw touches the handle [to go, +y, -y, finger side, thumb side]:", R["room"])
    print(f"    way in {[x for x in R['approach_hits'] if x] or 'clear'} ({len(R['approach_hits'])} poses); shut {R['shut_hits'] or 'clear'}; lift-out {len(R['lift_hits'])} poses {[x for x in R['lift_hits'] if x] or 'clear'}; least margin in the swap, same shift, {R['swap_margin']:.1f} mm")
    for n in ("rake", "brush"):
        m = info[n][0] / 1000 * NYLON; z = info[n][3][2]
        if n == "brush": z = (z * m + info["bristles"][3][2]) / (m + 1); m += 1
        print(f"    {n} {m:.0f} g, centre at {z:.1f} along the shaft, trough {TROUGH[0]:.0f} to {TROUGH[1]:.0f}: {'rests by itself' if TROUGH[0] < z < TROUGH[1] else 'does NOT rest by itself'}")
    print("tools carried: 2 on the lid rack (rake, brush), one per rear claw; nose rail and shin rails free for more, fitted by hand")
    print("servos: 12 bus + 2 micro (MG90S / MG92B class) on their own 3-wire PWM leads")
    print("mast camera (wide lens ASSUMED), brick on the floor: points of 5 seen at the grip, then mm from the grip (or from the basket) at which it is first seen:", R["view"])
    print(f"mass: {mass:.0f} g with empty basket, tools, mast, no battery; centre of mass {com0[0]:+.1f} mm towards the tail")
    return dict(ml=ml, bricks=bn["bricks"], full=full, mass=mass, size=hi - lo, all=ha - la, height=ha[2], shift=math.hypot(*sh), shift0=math.hypot(*se), tips=R["table"], past=info["basket"][2][0] - foot_x, best=best, need=X0 + BW - nose_hip)
