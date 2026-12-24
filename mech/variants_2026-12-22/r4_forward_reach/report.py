# Numbers of r4_forward_reach; run by r4_forward_reach.py after its checks (shares its names).
ext = lambda it: d.extent(pts, it)
Z0 = Tr(0, 0, -FLOOR)
lo, hi = ext(robot(docked=None, P=Z0))
lot, hit = ext(robot(P=Z0))
blo, bhi = ext([(n, Z0) for n in BODY + BASKET])
hiptop = max(info[n][2][2] for n in ("coxa", "knee")) - FLOOR
legtop = ext([x for x in robot(P=Z0) if x[0] in d.GROUPS_C["coxa"] + d.GROUPS_C["thigh"] + d.CLAW_FIXED])[1][2]
mast = info["cover"][2][2] - FLOOR
rail = lambda n: info["rail_shin"][0] if n == "shin" else info["rail_nose"][0] if n == "tub" else 0.0
gp = sum(k * (info[n][0] + rail(n)) / 1000 * NYLON for n, k in PRINTED)
np_ = sum(k for _, k in PRINTED)
W1 = lambda n: grams(n, info)
tpu = sum(k * W1(n) for n, k in d.RUBBER) + W1("pads") + 2 * W1("spad")
front, rear_g = sum(W1(n) for n in ("coxa", "link_f", "cshin", "cap", "finger")), W1("coxa") + W1("link") + (info["shin"][0] + info["rail_shin"][0]) / 1000 * NYLON
M0, c0 = centre(info, robot(docked=None))
MT, _ = centre(info, robot())
KG = M0 / 1000
hm = foot_home()
clear = lambda x: x or "clear"
rf = contact(AF, PF)[0]
tq = lambda kg, r: kg / 2 * (r - XK) / 10
cr, tl, fo = C["crouch"], C["tall"], C["fold"]
okst = {o: o in good and G[o]["margin"] >= 0 and not any(r[0] for r in T[o]) and min(r[1] for r in T[o]) >= -0.05 for o in OBJ}
oksit = {o: bool(U.get("pick " + o)) and not any(r[0] for r in U["pick " + o]) and min(r[1] for r in U["pick " + o]) >= -0.05 for o in OBJ}
allm = [m for v in E["m"].values() for m in v]
swbad = sorted({h for v in S["in_empty"].values() for h in v} | set(S["seated"]) | {h for v in S["out"].values() for h in v} | {h for t in ("rake", "wand") for v in S["down_" + t] for h in v[0]} | {h for v in S["wand"] for h in v} | set(T["swap"]))
vmax, smax, tmax = max(x["clash"] for x in S["steps"]), max(x["side"] for x in S["steps"]), max(x["tilt"] for x in S["steps"])
swok = not swbad and vmax < 0.5 and smax < FIT + LEAD
ballok = [round(r["g"]["lift"]) for r in U["ball"] if r["g"] and not r["g"]["hits"]]
bg = U["ball"][0]["g"]
bagok = bool(U["bag"]) and not any(U["bag"]["hits"])
if __name__ == "__main__":
    print("=" * 30)
    print(f"overall standing: {hi[0]-lo[0]:.0f} x {hi[1]-lo[1]:.0f} x {hi[2]:.1f} mm, basket on, no tools aboard (dock masts {mast:.1f} high, front ankles {legtop:.1f}, hip stacks {hiptop:.1f}); with both tools parked {hit[0]-lot[0]:.0f} x {hit[1]-lot[1]:.0f} x {hit[2]:.1f}")
    print(f"chassis: {bhi[0]-blo[0]:.0f} x {2*max(info['tub'][2][1], info['cover'][2][1]):.0f} x {RT-ZF0:.1f} mm, basket rim to {RIM-ZF0:.1f}; front hips at +{XHF:.0f}, rear at -{XHR}")
    print(f"stance: {hm['FL'][0]-hm['RL'][0]:.0f} long; {2*hm['FL'][1]:.0f} wide in front, {2*hm['RL'][1]:.0f} behind")
    print(f"belly: {ZF0-FLOOR:.1f} mm, {PADZ-FLOOR:.1f} under the rubber pads")
    print(f"body top: basket rim {RIM-FLOOR:.1f}, pods {RT-FLOOR:.1f}, dock masts {mast:.1f}")
    print(f"leg top: {legtop:.1f} mm (front ankles; hip stacks {hiptop:.1f})")
    print(f"leg height: {legtop:.1f} mm")
    print("lowest crouch: " + (f"{cr['h']:.1f} mm to the dock masts, {max(cr['legs'], RIM - cr['zf']):.1f} without them, 5+ mm under the pads; front thigh {cr['front'][1]:.0f} ankle {cr['front'][2]:.0f}, rear {cr['rear'][1]:.0f} / {cr['rear'][2]:.0f}; or sitting on the pads {TOPB-PADZ:.0f}" if cr else "NOT FOUND"))
    print("tallest stand: " + (f"{tl['belly']+PADZ*0:.1f} mm under the pads ({ZF0-tl['zf']:.1f} belly), knee front {tl['front'][3]:.1f} / rear {tl['rear'][3]:.1f} kg.cm" if tl else "NOT FOUND"))
    print("folded: " + (f"{fo['length']:.0f} x {fo['width']:.0f} mm, {fo['h']:.0f} high (basket on, tools off, on its pads)" if fo else "NOT FOUND"))
    print(f"printed: {gp:.0f} g solid nylon in {np_} pieces (tub {W1('tub')+W1('rail_nose'):.0f}, covers with docks {W1('cover')+W1('cover2'):.0f}, basket {W1('basket'):.0f}); TPU / rubber {tpu:.0f} g in {8 + len(PADS)}; tools extra: rake {W1('rake'):.0f}, wand {W1('wand'):.0f} g without its magnet")
    print(f"hip swing: front leg {-H0:.0f} inward and {H1:.0f} outward of straight ahead ({SPF-H0:.0f} forward, {H1-SPF:.0f} backward from the drawn {SPF:.0f}); stops {A['hip'][2]} / {A['hip'][3]}; lifted {-A['hip_up'][0]:.0f} / {A['hip_up'][1]:.0f}; rear {SPR-A['hip_rear'][0]:.0f} / {A['hip_rear'][1]-SPR:.0f} (stock 51 / 115, i.e. only 6 inward)")
    print(f"knee range: front {kr[0]:+.0f} to {kr[1]:+.0f}, rear {A['knee_rear'][0]:+.0f} to {A['knee_rear'][1]:+.0f}")
    print(f"ankle range: front {A['ankle'][0]:+.0f} to {A['ankle'][1]:+.0f}, rear -119 to +119")
    print(f"knee torque: front {tq(KG, rf):.1f}, rear {tq(KG, sk.XA0):.1f} kg.cm in a trot at {KG:.2f} kg; front {tq((MT+fullg)/1000, rf):.1f} loaded, of 17 (stock 3.0)")
    print(f"reach: {XK+FEF+TIB+EXT:.0f} mm front from the hip axis (stock 148); highest touch {C['high'] or float('nan'):.0f} mm")
    lev = (d.sole_pt(0, 0)[0] - XK) / 10
    own = sum(W1(n) / 1000 * (mv(M, info[n][3][None])[0, 0] - XK) / 10 for n, M in [(n, d.M_thigh(0.0)) for n in ("link_f", "foot_f")] + [(n, d.M_shin(0.0, 0.0)) for n in d.CLAW_FIXED + d.CLAW_MOVING])
    print(f"payload: {(d.RATED/2-own)/lev*1000:.0f} g at the front sole, leg level, knee at half rating (stock-length claw 571)")
    print("tool mount: claw on a wedge handle (one tool per claw); 22 mm rails on four shins and the nose rail (cut to 12.5 mm, taken by the camera housing), M3 + nut, by hand")
    print(f"per leg: front {front:.0f} g in 5 + 2 TPU, 1 micro servo; rear {rear_g:.0f} g in 3 + tip")
    print("lid space: none, the basket's mouth is the top")
    print(f"against stock: better: the claws reach the same floor ({AREA['work'][1]:.0f} cm2 both reach, {AREA['work_stockhip'][1]:.0f} with stock hips), basket, camera housing, payload zone in the picture")
    print(f"  worse: {hi[0]-lo[0]-279:.0f} mm longer, {hi[1]-lo[1]-229:.0f} wider, front knee torque x{tq(KG, rf)/3.0:.1f}, front ankles {legtop-102.1:.0f} mm above the stock leg top, {gp-309:.0f} g more print, no flat lid")
    print(f"basket: inside {2*(g0.HXB-WT):.0f} x {2*(g0.HYB-WT):.0f} mm at its widest, collar {2*(HXC-WT):.0f} x {2*(HYC-WT):.0f}, {RIM-ZB-WT:.1f} deep; {ml:.0f} ml; {bn['bricks']} bricks loose (volume x 0.45 / 5.73); rim {RIM-FLOOR:.1f} above the floor; emptied by hand, lifted out by the handle")
    print(f"  lift-out against chassis and legs {clear(A['lift_off'])}; with tools parked {clear(A['lift_tools'])}; handle swing {clear(A['handle'])}; parts {clear(A['self'])}; standing {clear(A['stand'])}")
    print(f"pick to basket: on three feet, body lowered {WORK-FLOOR:.0f} mm, front left claw, hip {TH_PICK:.0f}, both tools parked: " + ", ".join(f"{NAME.get(o, o)} {'YES' if okst[o] else 'NO'}" for o in OBJ))
    print(f"  body shift {E['shift']} mm (X {E['shift']*E['nrm'][0]:+.1f}, Y {E['shift']*E['nrm'][1]:+.1f}); worst margin {min(allm):.1f} mm ({E['m0']:+.1f} unshifted); shifted stance {clear(T['stance'])}")
    for o in OBJ:
        g = G[o]
        if o in good:
            q = g["drop"]["q"]
            print(f"  {NAME.get(o, o)}: friction margin {g['margin']:+.0f} deg, floor {TH_PICK:.0f}/{g['alpha']:.0f}/{g['psi']:.0f}, drop {q[0]:.0f}/{q[1]:.0f}/{q[2]:.0f} at x {g['drop']['centre'][0]:+.0f} y {g['drop']['centre'][1]:+.0f} ({XHF-g['drop']['centre'][0]:.0f} behind the hip), object {g['drop']['over']:+.0f} and claw tip {g['drop']['dip']:+.0f} against the rim; {len(T[o])} poses {clear(sorted({h for r in T[o] for h in r[0]}))}, lowest {min(r[1] for r in T[o]):.1f}; sitting {clear(sorted({h for r in (U.get('pick '+o) or [[['OUT OF RANGE'],0]]) for h in r[0]}))}")
        else:
            print(f"  {NAME.get(o, o)}: FAILED with the tools parked ({g and g['drop']['n']} poses put it over the mouth, none clear in the best 120); docks empty: {(g or {}).get('drop_empty', {}).get('q') or 'no clear pose either'}")
    print("  furthest back a bare claw lets a brick go: " + ", ".join(f"{k} x {v[0]:+.0f}" if v else f"{k} none found" for k, v in BK.items()) + f" (basket from {-g0.HXB:.0f} to {g0.HXB:.0f})")
    print("  SITTING on the pads, no body shift: " + ", ".join(f"{NAME.get(o, o)} {'YES' if oksit[o] else 'NO'}" for o in OBJ) + f"; margin {U['pick_m']:.0f} mm at worst; sitting stance {clear(U['stance'])}, idle arm {clear(U['idle'])}")
    print(f"two claws on one object: the ball (65 mm, {BALL_G:.0f} g): one claw alone {'can hold it, margin %.0f deg' % ball_alone['margin'] if ball_alone and ball_alone['margin'] >= 0 and ball_alone['reach'] else 'CANNOT'}; both shut claws press on its sides, hips {bg['th']:+.1f} deg, contact on {list(bg['touch'])}; clear with the ball lifted {ballok} mm, of {len(U['ball'])} poses"
          f"; hits {[ (r['up'], r['g'] and r['g']['hits']) for r in U['ball'] if not r['g'] or r['g']['hits']]}; each hip can push {bg['force']:.0f} N at half rating, {BALL_G/1000*9.81/(2*MU):.1f} N needed; margin sitting {min(r['g']['margin'] for r in U['ball'] if r['g']):.0f} mm")
    print("  ball to the basket: NO. The press comes from the hips, and its lever is zero where the claws pass over the hip axes.")
    print(f"  bag 80 x 35 x 20 mm held at both ends, both arms making the same move, sitting: " + (f"{'YES' if bagok else 'NO'} ({U['bag']['tag']}), drop at x {U['bag']['centre'][0]:.0f}, clashes {clear([h for h in U['bag']['hits'] if h])}, margin {U['bag']['margin']:.0f} mm" if U["bag"] else "no clear drop pose"))
    print(f"both front feet off the floor: standing is impossible (two rear feet only, centre of mass {U['stand_two_up']:.0f} mm ahead of them); it sits on eight rubber pads, margin {U['com_sit']:.0f} mm at rest")
    print("camera: level, lens " + f"{CAMZ-FLOOR:.0f} mm above the floor standing, {CAMZ-WORK:.0f} lowered to work, {CAMZ-SIT:.0f} sitting; nearest floor in the picture {near['stand']:.0f} / {near['work']:.0f} / {near['sit']:.0f} mm ahead of the lens")
    for k in ("stand", "work", "sit"):
        print(f"  {k}: claws reach {RC_[k][0]:.0f} to {RC_[k][1]:.0f} mm from their hips for a brick; shared floor {AREA[k][1]:.0f} cm2, {seen[k]:.0f}% of it in the picture")
    print(f"  what each change buys (cm2 of floor both claws reach, body lowered): stock legs and hips {AREA['stock_work_stockhip'][1]:.0f}, hips turned {AREA['stock_work'][1]:.0f}, + 25 mm shin {AREA['shin_only'][1]:.0f}, + 14 mm thigh {AREA['work'][1]:.0f}; reach from the hip {RC_['stock_work'][1]:.0f} / {RC_['shin_only'][1]:.0f} / {RC_['work'][1]:.0f} mm")
    for k, v in V.items():
        print(f"  {k}: " + (f"{100*v['hidden']:.0f}% of the pictured shared floor hidden, {100*v['wide']:.0f}% of all pictured floor within 250 mm of the lens" if "hidden" in v else f"{100*v['visible']:.0f}% of the side facing the lens visible ({100*v['in_picture']:.0f}% inside the frame), {v['dist']:.0f} mm away"))
    print(f"tool swap: by itself {'YES in geometry' if swok else 'NO'}, one dock per front claw (rake left, wand right); clashes {clear(swbad)}")
    print(f"  tongue in slot, worst overlap {vmax:.2f} mm3; error with every joint {JERR} deg off (ASSUMED) " + "; ".join(f"{x['mm']} mm: {x['side']:.1f} mm {x['tilt']:.1f} deg" for x in S["steps"][::3]) + f"; lead-in {FIT+LEAD:.1f} mm then {FIT} per side: worst {smax:.1f} {'inside' if smax < FIT+LEAD else 'OUTSIDE'}; commanded path error {max(x['zero'][1] for x in S['steps']):.2f} mm")
    print(f"  steps: shift, claw back over basket, hip {OUT-THD:.0f} deg in, shut claw, hip out, lower; 6-8 s ESTIMATE")
    print("tools carried: 4: two claws, rake and magnet wand in the two docks")
    print("servos: 14: 12 Hiwonder bus servos + 2 micro servos (MG92B size) on their own PWM leads")
    print(f"mass: {M0:.0f} g empty basket, no tools; {MT:.0f} with both tools; full basket adds {fullg:.0f} g; centre of mass x {c0[0]:+.0f}")
    if spp:
        exec(open(os.path.join(HERE, "pictures.py")).read())
