import sys, collections, json; from rig import *
name = None if sys.argv[1] == "now" else sys.argv[1]; kw = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
L = Leg(name, slide=58.0, **kw); G = L.M @ np.array([64.0, 0, 11.8, 1]); bend = L.par.get("bend", 0)
out = [f"{sys.argv[1:]} grip point in shin frame {G[:3].round(1).tolist()}"]
for t in (-32, 0, 40, 90):
    first = next(((a, sorted(L.hits(45, t, a))[:2]) for a in range(-20, 181, 4) if L.hits(45, t, a)), None); out.append(f"  thigh {t} fold blocked at {first}")
a0 = -32 + 90 - bend; out.append(f"  standing: fold {a0}, hits {sorted(L.hits(45, -32, a0))}, lowest point {L.low(45, -32, a0) - 0:.1f} (now -41.4 = belly 41.4)")
hl = next((h for h in range(40, -91, -2) if any("drawer" in p or "pan" in p or "lid" in p for p in L.hits(h, 60, 60))), None); out.append(f"  hip turning inwards with the drawer out is blocked at {hl}")
ok = []; why = collections.Counter(); n = 0
for h in range(-90, 61, 4):
    for t in range(-40, 117, 4):
        for a in range(0, 181, 4):
            c = (frames(0, h, t, a)[2] @ G)[:3]
            if not (70 < c[0] < 112 and abs(c[1]) < 44 and 40 < c[2] < 110): continue
            bb = L.brick(h, t, a).bounds
            if bb[0][0] < 67 or bb[1][0] > 116.5 or max(abs(bb[0][1]), abs(bb[1][1])) > 49 or bb[0][2] < 37: continue
            n += 1; o = L.hits(h, t, a, L.shut, True)
            if o:
                for p in o: why[p] += 1
            else: ok.append((a, h, t, c.round(0).tolist()))
inr = [r for r in ok if r[1] >= -53]
out.append(f"  poses with the brick over the pulled-out drawer: {n}; clear of everything: {len(ok)}, of those with hip inside -53: {len(inr)} | blocked by {why.most_common(5)}")
for r in sorted(inr or ok, key=lambda r: (-r[1] if not inr else abs(r[1] + 30), r[0]))[:4]: out.append(f"     fold, hip, thigh, brick at {r}")
print("\n".join(out))
