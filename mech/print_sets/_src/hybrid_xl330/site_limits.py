"""Which joint positions collide, for the website's 3D viewer. Front and rear left leg against body, tray, own links; right legs are mirror images.
Grid 4 deg (claw 15 deg). -> limits.json: bit tables, 1 = blocked. Run: python site_limits.py <out dir>"""
import sys, json, base64, multiprocessing as mp
from sreach import *; from sreach import _O
ST = 4; HIP = list(range(-72, 97, ST)); KNEE = list(range(-40, 121, ST)); ANK = list(range(-116, 117, ST)); CLAWG = list(range(0, 151, 15))
def rig(leg):
    SC = R.cm(dict(STAT, tray=tm(cq.importers.importStep(str(_O / "tray.step"))))); P = {}
    for n, (f, m) in K.PARTS.items():
        if f == "fixed" or (leg == 0 and n in ("shin", "boot")) or (leg == 2 and n in CLAW): continue
        m = m.copy()
        if n in CLAW: m.apply_transform(np.diag([1, 1, -1, 1.]))
        if leg == 2: m.apply_transform(np.diag([1, -1, 1, 1.]))
        P[n] = (3 if n in ("finger", "fpad") else f, m)
    G = [R.cm({n: m for n, (f, m) in P.items() if f == k}) if any(f == k for f, _ in P.values()) else None for k in range(4)]
    return SC, P, G
def test(rg, leg, h, t, a, op=None, base=()):
    SC, P, G = rg; fr = list(frames(leg, h, t, a)); k0 = (0, 1, 2)
    if op is not None: fr.append(fr[2] @ openby(op, -1)); k0 = (0, 1, 3)
    for n, (f, m) in P.items():
        if f in k0: G[f].set_transform(n, fr[f])
    o = set(); ks = k0 if op is None else (3,)
    for k in ks: o |= {tuple(sorted(x)) for x in SC.in_collision_other(G[k], return_names=True)[1]}
    for i, j in (((2, 0), (2, 1), (1, 0)) if op is None else ((3, 0), (3, 1))): o |= {tuple(sorted(x)) for x in G[i].in_collision_other(G[j], return_names=True)[1]}
    return o - set(base)
def work(arg):
    leg, h = arg; rg = rig(leg); base = test(rg, leg, 45, -32, 58); bits = []; cl = []
    for t in KNEE:
        for a in ANK:
            b = bool(test(rg, leg, h, t, a, None, base)); bits.append(b)
            if leg == 0: cl += [b or bool(test(rg, leg, h, t, a, o)) for o in CLAWG]
    return bits, cl
if __name__ == "__main__":
    out = dict(step=ST, hip=[HIP[0], len(HIP)], knee=[KNEE[0], len(KNEE)], ankle=[ANK[0], len(ANK)], claw=[15, len(CLAWG)])
    pk = lambda b: base64.b64encode(np.packbits(np.array(b, bool), bitorder="little").tobytes()).decode()
    with mp.Pool(14) as p: res = p.map(work, [(l, h) for l in (0, 2) for h in HIP], chunksize=1)
    n = len(HIP); F_, C_, B_ = sum((r[0] for r in res[:n]), []), sum((r[1] for r in res[:n]), []), sum((r[0] for r in res[n:]), [])
    out.update(front=pk(F_), rear=pk(B_), claws=pk(C_)); print("blocked share front %.2f rear %.2f claw %.2f" % (np.mean(F_), np.mean(B_), np.mean(C_)), {k: len(v) for k, v in out.items() if isinstance(v, str)})
    (pathlib.Path(sys.argv[1]) / "limits.json").write_text(json.dumps(out, separators=(",", ":")))
