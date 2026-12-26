"""Cables, servo headers and board connectors of the hybrid (rev F names). Board connectors and parts come from the real layout (hardware/rev_f/heights.json).
Run directly: cable lengths, longest reach over the joint ranges, clashes with printed parts and servos."""
from sreach import *; from sreach import _O
YC = 55.8; ZG = 14.0
BUS = {0: "A", 1: "A", 2: "B", 3: "B"}; JLEG = {0: "J11", 1: "J12", 2: "J13", 3: "J14"}; LEGN = ("front left", "front right", "rear left", "rear right")
COLOR = dict(A=(.95, .55, .02), B=(.02, .55, .85), claw=(.80, .05, .55), pi=(.05, .60, .15), ribbon=(.92, .90, .80), power=(.75, .02, .02), usb=(.25, .25, .28))
# board (hardware/rev_f): 72 x 56 mm, top z 7.6, board point (u, v) -> x = -5.5 - v, y = 36 - u.  PARTS: ref -> (centre x, y, size x, y, height, side)
import json as _json, pathlib as _pl
_H = _json.load(open(_pl.Path(__file__).resolve().parents[4] / "hardware/rev_f/heights.json"))
PARTS_B = {r: (-5.5 - (v0 + v1) / 2, 36 - (u0 + u1) / 2, v1 - v0, u1 - u0, h, sd) for r, (u0, v0, u1, v1, sd, h) in _H.items()}
PIN = {"J11": (-17.5, 29.3), "J12": (-17.5, -29.3), "J13": (-49.1, 29.3), "J14": (-49.1, -29.3), "J21": (-39.2, 33.6), "J22": (-39.2, -33.6), "J23": (-41.7, -19.6), "J1": (-48.9, 20.05), "J2": (-57.8, 7.45), "J3": (-57.8, -12.25),
       "J31": (-8.6, 0.0), "SW201": (-59.7, -2.4), "J24": (-36.0, -3.0), "J25": (-45.0, -3.0), "J41": (-36.0, -13.0), "J42": (-45.0, -13.0), "J5": (-57.1, -22.0)}      # connector centres on the board, body frame
CONN = {n: (x, y) for n, (x, y) in PIN.items()}
def cbox(c, e): m = trimesh.creation.box(e); m.apply_translation(c); return m
def smooth(P, n=8):
    P = np.array(P, float); Q = np.vstack([2*P[0]-P[1], P, 2*P[-1]-P[-2]]); out = []
    for i in range(1, len(Q)-2):
        a, b, c, d = Q[i-1:i+3]; tb = np.linalg.norm(c-b)
        m1 = (c-a)/max(np.linalg.norm(c-a), 1e-6)*tb*.8; m2 = (d-b)/max(np.linalg.norm(d-b), 1e-6)*tb*.8
        for t in np.linspace(0, 1, n, endpoint=False): h = (2*t**3-3*t**2+1, t**3-2*t**2+t, -2*t**3+3*t**2, t**3-t**2); out.append(h[0]*b+h[1]*m1+h[2]*c+h[3]*m2)
    return np.array(out + [P[-1]])
def length(p): return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
def tube(p, r=1.3, k=10):
    d = np.gradient(p, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]; u = np.cross(d[0], [.3, .5, .81]); V_, F_ = [], []
    for i in range(len(p)):
        u = u - (u@d[i])*d[i]; u /= np.linalg.norm(u); w = np.cross(d[i], u)
        for a in np.arange(k)*2*np.pi/k: V_.append(p[i] + r*(np.cos(a)*u + np.sin(a)*w))
    for i in range(len(p)-1):
        for j in range(k): a, b = i*k+j, i*k+(j+1) % k; F_ += [(a, b, a+k), (b, b+k, a+k)]
    F_ += [(0, j+1, j) for j in range(1, k-1)] + [((len(p)-1)*k, (len(p)-1)*k+j, (len(p)-1)*k+j+1) for j in range(1, k-1)]
    return trimesh.Trimesh(np.array(V_), F_, process=False)
def at(fr, p): return (fr @ np.append(np.array(p, float), 1))[:3]
def headers(leg, q):
    """White header blocks: two per X330, in the notches of the idler face. -> list of (mesh, used?)"""
    A, B, C = frames(leg, *q); my = -1 if leg in (1, 2) else 1; out = []
    H = T((1,1,-1,-1)[leg]*HX, (1,-1,1,-1)[leg]*HY, HB) @ RZ((0,0,180,180)[leg])
    for M, cs, e in ((H, [(-9, s*8, 2.3) for s in (1, -1)], (9.8, 3.6, 1.8)), (A, [(K.XK-9, -9.2*my, K.KZ0+s*8) for s in (1, -1)], (9.8, 1.8, 3.6)), (B, [(K.FEM-9, -9.2*my, s*8) for s in (1, -1)], (9.8, 1.8, 3.6))):
        for c in cs: m = cbox(c, e); m.apply_transform(M); out.append(m)
    return out
def leg_wires(leg, q):
    """-> name -> (kind, points). Every lead of one leg in its pose, body frame."""
    sx, sy = (1, 1, -1, -1)[leg], (1, -1, 1, -1)[leg]; my = -1 if leg in (1, 2) else 1; W = lambda x, y, z: np.array([sx*x, sy*y, z])
    A, B, C = frames(leg, *q); a = lambda x, y, z: at(A, (x, y*my, z)); b = lambda x, y, z: at(B, (x, y*my, z)); c = lambda x, y, z: at(C, (x, y*my, z))
    cx, cy = CONN[JLEG[leg]][:2]; S_ = np.sign(cy)
    out = {}                                           # side-entry plug: it sticks out of the board's edge into the cable channel
    trunk = [(cx, S_*37.5, 10.3), (cx, S_*46, 10.5), (cx + 4, S_*51.5, 13.5), (cx + 12, S_*YC, 16.5), (20, S_*YC, 17), (30, S_*YC, 17), (44, S_*YC, 15)] if sx > 0 else [(cx, S_*37.5, 10.3), (cx + 1, S_*44, 10.6), (-40, S_*47.5, 12), (-25, S_*49, 16), (-20, S_*52.5, 20), (-18, S_*YC, 21), (-30, S_*YC, 17), (-44, S_*YC, 15)]       # rear legs: forward beside the board to the window in the bay wall (x -24..-8), back along the channel
    split = np.array(trunk[-1], float)
    out["trunk"] = (BUS[leg], trunk)                   # chained 2026-12-25: board -> hip (inner socket); hip (outer socket) -> knee; knee -> ankle. One board plug per leg, three plain leads
    out["hip"] = (BUS[leg], [split, W(52, YC - .9, 8.0), W(60, YC - .9, 7.0), W(67, YC, 8.6), W(70, YC, 13.6)])          # board -> hip servo, inner socket (the only lead from the board)
    def corner(z): return [W(54.2, 52.6, z), W(60.8, 45.6, z)] + ([W(68, 39.6, z+.6)] if q[0] > 40 else []) if q[0] >= 25 else []       # round the tray's corner, outside it
    out["knee"] = (BUS[leg], [W(70, YC + 16, 13.6), W(68.6, YC + 15.6, 9.2), W(65.2, YC + 13, 8.6), W(64.7, YC + 7, 8.8), W(64.7, YC + 3.2, 9.4), W(63.4, YC + 1.2, 10.0), W(60, YC + 1.1, 10.4), W(53, YC + 1.1, 10.6), W(48.5, YC + .6, 13), W(46.6, YC+.3, 24), W(46.4, YC+.4, 37), W(47.6, YC+.9, 41.5)] + corner(43.6) + [a(-19.5, -16.4, 32.6), a(-12, -16.2, 32.8), a(-7.0, -14.4, 33.0), a(-4.5, -10.4, 33.2)])
    kz = K.KZ0
    out["foot"] = (BUS[leg], [a(-3.5, -10.4, kz+8), a(-4, -13.4, kz+10.5), a(-3, -13.8, kz+16), b(12, -13.6, 15.5), b(27, -13.8, 15), b(33.5, -13.4, 11.5), b(36, -10.4, 8)])
    if leg < 2:
        jx, jy = CONN["J21" if leg == 0 else "J22"][:2]
        out["claw"] = ("claw", [(jx, jy, 12), (jx, jy, 24), (jx + 2, S_*39, 27), (-30, S_*46.5, 25.5), (-21.5, S_*50, 24), (-17, S_*52.5, 23.5), (-11, S_*(YC-.2), 24), (20, S_*(YC-.2), 25), W(41, YC, 28), W(43.0, YC+.2, 37), W(45.5, YC+1.2, 45)] + corner(47)
                       + [a(-20.5, -16.6, 36.5), a(-12, -17.0, kz-2), a(-4, -21.3, kz+1), b(10, -21.6, 2), b(28, -21.6, 0), b(40, -21.8, 0), c(4, -22.0, -4), c(12, -24.0, -12), c(20, -23.6, -18), c(23, -18, -20.5), c(23, -13, -18.5)])
    return out
def fixed_wires():
    return {"power (J1)": ("power", [(-62.5, 20.05, 10.3), (-76, 20.05, 10.3), (-96, 22, 8)])}        # the Pi plugs straight onto the board: no cable
def ribbon():                                          # camera ribbon: Pi camera connector (robot's left) up through the lid slot, across, forward on the lid, down to the camera
    m = [cbox(((-26+53.4)/2, 0, 38.9), (79.4, 11.6, .6)), cbox((-20.1, 17.1, 38.9), (12, 45.8, .6)), cbox((-20.1, 39.7, 28.4), (12, .6, 21.6)), cbox((-20.1, 36.2, 17.9), (12, 7.6, .6)), cbox((53.1, 0, 40.4), (.6, 11.6, 3.6))]
    return trimesh.util.concatenate(m)
if __name__ == "__main__":
    solids_ = {n: tm(cq.importers.importStep(str(_O / (n + ".step")))) for n in ("pan", "lid", "drawer", "tray")}
    ST = (45, -32.3, 57.7)
    for leg in (0, 2):
        cm = R.cm(solids_); fr = frames(leg, *ST); my = np.diag([1, -1 if leg == 2 else 1, 1, 1.])
        H = T((1,1,-1,-1)[leg]*HX, (1,-1,1,-1)[leg]*HY, HB) @ RZ((0,0,180,180)[leg])
        for n, (f, m) in K.PARTS.items():
            if (leg < 2 and n in ("shin", "boot")) or (leg > 1 and n in CLAW): continue
            m = m.copy(); 
            if n in CLAW: m.apply_transform(np.diag([1, 1, -1, 1.]))
            m.apply_transform((H if f == "fixed" else fr[f]) @ my); cm.add_object(n, m)
        for n, (k, p) in leg_wires(leg, ST).items():
            q = smooth(p); bad = {}
            for i in range(0, len(q)-1):
                s = trimesh.creation.icosphere(1, 1.0); s.apply_translation(q[i]); h, nm = cm.in_collision_single(s, return_names=True)
                for x in nm: bad.setdefault(x, []).append(tuple(q[i].round(0).astype(int).tolist()))
            print(LEGN[leg], n, "length %.0f" % length(q), "touches", {x: (len(v), v[0], v[-1]) for x, v in bad.items()})
        ran = {}
        for h in range(-50, 91, 20):
            for t in range(-40, 117, 26):
                for a in (-100, -50, 0, 50, 84):
                    for n, (k, p) in leg_wires(leg, (h, t, a)).items(): ran.setdefault(n, []).append(length(np.array(p, float)))
        print(LEGN[leg], "straight-line path length over the joint ranges", {n: (round(min(v)), round(max(v))) for n, v in ran.items()})
