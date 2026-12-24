"""Cone coupling of r4_cone_coupling: shape (as convex pieces, shared with the solids) and the error simulation. numpy/scipy only.
Frame: shin frame (ankle axis at the origin, tool towards -z, x away from the hip, y = the way the leg swings into the dock).
Simulation: rigid parts, the leg goes exactly where its (wrong) joint angles say, the nest hangs on springs. Each step finds the
nest position of least spring energy without overlap (no friction); friction is a separate test (jam_free)."""
import math
import numpy as np
from scipy.spatial import ConvexHull
from scipy.optimize import fsolve
try:
    from numba import njit                   # only for speed
except ImportError:
    njit = lambda **k: (lambda f: f)

FEM, XK, XH, YH, KZ = 56.0, 12.0, None, None, None        # hip and knee places are filled in by the main script (stock values)
MZ = -62.0                           # socket mouth = seat plane
LE, RT, HB, RC = 14.0, 4.0, 9.0, 3.0 # taper length, tip radius, half width of the rounded-square base, its corner radius
CL = 0.12                            # play per side when seated
CH = 1.5                             # chamfer of the mouth
SQ = 12.5                            # half width of the socket head and of the tool's collar
COL_T, NECK_T, FLG_T = 3.0, 8.0, 2.0 # tool head below the seat: collar, groove for the fork, flange
NK, FQ = 5.5, 8.5                    # half width of neck and flange
G1, G0 = MZ - COL_T, MZ - COL_T - NECK_T
STACK = COL_T + NECK_T + FLG_T
GAP, GZ = 0.3, 0.70                  # fork to the neck sideways, to the groove up and down
XO1 = 14.6                           # outer faces of the fork
YR0, YR1, YP0, YP1 = -9.0, -20.0, 17.0, 20.0              # fork: straight from YR0 to the nest plate YP0..YP1, flare YR0..YR1
FLARE, NOSE = 6.0, 0.8               # how far the flare opens each side; thickness of its nose
BGAP = 1.2                           # latch opener to the socket head
SPG = 12.0                           # spring gap behind the nest plate
MNT = np.array([3.0, YP1 + SPG / 2, (G0 + MZ) / 2 - 6.5])  # middle of the four springs
SX, SZ = 12.0, 15.0                  # spring places from there
KA, KS = 0.50, 0.13                  # one spring, N/mm along and across its axis (ASSUMED: 4.2 mm coil, 0.36 mm wire, 14 mm long, 4.5 turns)
FLOAT, FLOATY, PULL = 8.5, 10.5, 4.0 # stops: post in its hole (up, down, in, out), springs solid, washer behind the frame
OVER = 4.5                           # the leg is told to go this far past the seat, against the springs
PADZ = (MZ + 10.5, MZ + 13.5)        # latch pad, height
HEAD1 = MZ + 20.0                    # top of the socket head
NS = 24

def rsq(h, r, n=NS):                 # rounded square (h = r: a circle), n points at matching angles
    P = []
    for k in range(4):
        for j in range(n // 4):
            t = math.radians(90 * k + 90.0 * j / (n // 4 - 1))
            c = (h - r) * np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)][k])
            P.append(c + r * np.array([math.cos(t), math.sin(t)]))
    return np.array(P)

def at(P, z):
    return np.column_stack([P, np.full(len(P), z)])

def plug_pts():                      # tapered plug: round tip, square foot
    k = (HB - RT) / LE
    z1 = LE - 0.4
    r = RT + k * (LE - z1)
    zc = z1 - 0.9
    return [at(rsq(HB, RC), MZ), at(rsq(RT + k * (LE - zc), RT + (RC - RT) * (LE - zc) / LE), MZ + zc), at(rsq(r - 0.9, r - 0.9), MZ + z1)]

def cavity_pts():                    # the socket: same taper plus play, chamfered mouth
    k = (HB - RT) / LE
    f = lambda z: rsq(RT + k * (LE - z) + CL, RT + (RC - RT) * (LE - z) / LE + CL)
    return [at(rsq(HB + CL + CH, RC + CL + CH), MZ), at(f(CH), MZ + CH), at(f(LE), MZ + LE)]

def boxp(x0, x1, y0, y1, z0, z1):
    return np.array([(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)

def chbox(h, y0, y1, z0, z1, c):     # block with its upright and level outer edges chamfered by c
    P = [(s * (h - a), y, z) for s in (1, -1) for a, z in ((c, z0), (0, z0 + c), (0, z1 - c), (c, z1)) for y in (y0 + c, y1 - c)]
    P += [(s * (h - c), y, z) for s in (1, -1) for y in (y0, y1) for z in (z0 + c, z1 - c)]
    return np.array(P, float)

def socket_pieces():
    c = cavity_pts()
    o = lambda P: P[:, :2] / np.abs(P[:, :2]).max(1)[:, None] * SQ
    out = []
    for a, b, za, zb in ((c[0], c[1], MZ, MZ + CH), (c[1], c[2], MZ + CH, MZ + LE)):
        oa, ob = at(o(c[0]), za), at(o(c[0]), zb)
        for i in range(NS):
            j = (i + 1) % NS
            if np.linalg.norm(a[i] - a[j]) + np.linalg.norm(b[i] - b[j]) < 1e-6:
                continue
            out.append(np.vstack([a[[i, j]], b[[i, j]], oa[[i, j]], ob[[i, j]]]))
    out.append(boxp(-SQ, SQ, -SQ, SQ, MZ + LE, HEAD1))
    return out

def tool_pieces():                   # the part of every tool that fork and socket touch
    c = chbox(SQ, -SQ, SQ, G1, MZ, 1.4)
    return [np.vstack(plug_pts()), c, boxp(-NK, NK, -NK, NK, G0 - 0.1, G1 + 0.1), chbox(FQ, -FQ, FQ, G0 - FLG_T, G0, 0.95)]

R0 = None                            # hip axis -> socket axis at groove height, set per loop
def arc(P, r0, ang):                 # turn section points (given at y = 0) about the hip axis: x = -r0 is the hip
    a = math.radians(ang)
    x = P[:, 0] + r0
    return np.column_stack([x * math.cos(a) - r0, x * math.sin(a) + P[:, 1], P[:, 2]])

def nest_pieces(r0, tilt):
    """Fork, back stops, plate and latch opener. r0: hip axis to groove; the fork follows the hip's circle (tilted loop: about the
    leg's upright axis, given in this frame by tilt)."""
    c_, s_ = math.cos(math.radians(tilt)), math.sin(math.radians(tilt))
    B = np.array([[c_, 0, s_], [0, 1, 0], [-s_, 0, c_]])           # shin frame -> upright frame (x away from the hip, z up)
    zc = (G0 + G1) / 2
    def sec(s, lead):                # section of one rail, s = +1 outer, -1 inner
        dz = (NECK_T / 2 - GZ) * (1 - lead) + NOSE / 2 * lead
        xi = NK + GAP + FLARE * lead
        xo = max(XO1, xi + 1.5) if s > 0 else max(XO1, xi + 1.5)
        return np.array([(s * x, 0, zc + z) for x in (xi, xo) for z in (-dz, dz)])
    def turn(P, y):
        ang = math.degrees(y / r0)
        U = (P - [0, 0, zc]) @ B.T
        return arc(U, r0, ang) @ B + [0, 0, zc]
    out = []
    for s in (1, -1):
        ys = [(YR1, 1.0), (YR0, 0.0), (-1.0, 0.0), (7.0, 0.0), (YP0 + 1.0, 0.0)]
        for (ya, la), (yb, lb) in zip(ys, ys[1:]):
            out.append(np.vstack([turn(sec(s, la), ya), turn(sec(s, lb), yb)]))
        out.append(boxp(*sorted((s * 3.7, s * 7.0)), NK + 0.15, YP0 + 1, G0 + 1.5, G1 - 1.5))         # back stops either side of the latch hook
    out.append(boxp(MNT[0] - XO1, MNT[0] + XO1, YP0, YP1, MNT[2] - SZ - 4.0, MNT[2] + SZ + 4.0))                        # nest plate
    yb, top = SQ + BGAP, PADZ[1] + 0.5
    out.append(np.array([(x, y, z) for x in (-1.6, 1.6) for y, z in ((yb, PADZ[0] - 1.0), (yb, top), (YP0 + 0.1, top + 4.0), (YP0 + 0.1, PADZ[0] - 9.0))]))   # latch opener with a ramp on top
    out.append(boxp(-3.5, 3.5, YP0, YP1, MNT[2] + SZ + 3.0, top + 4.0))                               # its back; both stay outside the circle the foot servo sweeps
    return out

# ---------------------------------------------------------------- contact between two sets of convex pieces
class Body:
    def __init__(s, pieces, n=2, shut=0):             # shut = +1 / -1: faces looking up / down never push (the far side of a wall)
        s.H, s.real, s.P, s.pts = [], [], [], pieces
        for P in pieces:
            h = ConvexHull(P)
            E = np.unique(np.round(h.equations, 5), axis=0)
            s.H.append(E)
            V, ed = P[h.vertices], {}
            for f, sm in enumerate(h.simplices):
                for a, b in ((0, 1), (1, 2), (0, 2)):
                    ed.setdefault(tuple(sorted((sm[a], sm[b]))), []).append(f)
            ed = [k for k, f in ed.items() if len(f) < 2 or h.equations[f[0]][:3] @ h.equations[f[1]][:3] < 0.9999]    # no lines across flat faces
            s.P.append(np.vstack([V] + [P[a][None] + (P[b] - P[a])[None] * np.linspace(0, 1, n + 2)[1:-1, None] for a, b in ed]))
        for i, E in enumerate(s.H):                      # faces glued to a neighbour do not push
            r = np.ones(len(E), bool)
            for k, e in enumerate(E):
                f = s.pts[i][np.abs(s.pts[i] @ e[:3] + e[3]) < 1e-3]
                q = f + 0.1 * (f.mean(0) - f) + 0.03 * e[:3]           # all its corners must be buried, not only the middle
                r[k] = not all(any(j != i and (F[:, :3] @ v + F[:, 3]).max() < 0 for j, F in enumerate(s.H)) for v in q)
            if shut:
                r &= E[:, 2] * shut < 0.7
            s.real.append(r)
        s.F, s.Rf = np.vstack(s.H), np.concatenate(s.real)
        s.i0 = np.cumsum([0] + [len(E) for E in s.H])[:-1]
        s.own = np.repeat(np.arange(len(s.H)), [len(E) for E in s.H])
        s.Q = np.unique(np.round(np.vstack(s.P), 4), axis=0)
        s.lo, s.hi = np.array([P.min(0) for P in s.pts]), np.array([P.max(0) for P in s.pts])
    def depth(s, Q):                                     # points inside -> (point index, depth, outward normal)
        lo, hi = s.lo.min(0), s.hi.max(0)
        k0 = np.nonzero(((Q > lo) & (Q < hi)).all(1))[0]
        if len(k0):
            X = Q[k0]
            k0 = k0[((X[:, None] > s.lo[None]) & (X[:, None] < s.hi[None])).all(2).any(1)]
        if not len(k0):
            return k0, np.zeros(0), np.zeros((0, 3))
        d = Q[k0] @ s.F[:, :3].T + s.F[:, 3]             # negative = inside
        p, i = np.nonzero(np.maximum.reduceat(d, s.i0, axis=1) < 0)
        if not len(p):
            return k0[:0], np.zeros(0), np.zeros((0, 3))
        g = np.maximum.reduceat(np.where(s.Rf, d, -1e9), s.i0, axis=1)[p, i]
        f = np.array([s.i0[b_] + int(np.argmax(np.where(s.Rf, d[a_], -1e9)[s.own == b_])) for a_, b_ in zip(p, i)])
        return k0[p], -g, s.F[f, :3]

def contacts(A, TA, B, TB):
    """A fixed (leg), B movable (nest). World points on B, depth, direction that pushes B out."""
    Ai, Bi = np.linalg.inv(TA), np.linalg.inv(TB)
    q = B.Q @ TB[:3, :3].T + TB[:3, 3]
    i, d, n = A.depth(q @ Ai[:3, :3].T + Ai[:3, 3])
    p1, n1 = q[i], n @ TA[:3, :3].T
    q = A.Q @ TA[:3, :3].T + TA[:3, 3]
    i, e, n = B.depth(q @ Bi[:3, :3].T + Bi[:3, 3])
    return np.vstack([p1, q[i]]), np.concatenate([d, e]), np.vstack([n1, -(n @ TB[:3, :3].T)])

def rot(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K

def pose(q):                         # nest move: shift of the spring middle, then turn about it
    T = np.eye(4)
    T[:3, :3] = rot(q[3:])
    T[:3, 3] = MNT + q[:3] - T[:3, :3] @ MNT
    return T

def stiff():
    K = np.zeros(6)
    K[:3] = 4 * KS, 4 * KA, 4 * KS
    K[3], K[4], K[5] = 4 * KA * SZ ** 2, 4 * KS * (SX ** 2 + SZ ** 2), 4 * KA * SX ** 2       # about x, y, z
    return K

def stops(q, H, g):                  # the nest's end stops, as stiff as a contact
    R = rot(q[3:])
    for a in (0, 2):
        o = abs(q[a]) - FLOAT
        if o > 0:
            H[a, a] += KC; g[a] += KC * o * math.copysign(1, q[a])
    if q[1] < -PULL:
        H[1, 1] += KC; g[1] += KC * (q[1] + PULL)
    for x in (-SX, SX):
        for z in (-SZ, SZ):
            c = np.array([x, 0.0, z])
            w = R @ c
            o = q[1] + w[1] - c[1] - FLOATY
            if o > 0:
                J = np.array([0, 1.0, 0, -w[2], 0, w[0]])
                H += KC * np.outer(J, J); g += KC * o * J

KC = 400.0                           # contact stiffness in the solver, N/mm
DAMP = np.array([5.0, 5, 5, 600, 600, 600])            # solver damping only, does not move the answer
@njit(cache=True)
def _asm(Q, X, sgn, lo, hi, F, Rf, i0, q, TA, TBo, TB, dAi, mu, H, g, KC, MNT):
    """Points Q (world) and X (the same in the other part's frame) against its convex pieces; adds the push and friction on the nest
    to the matrix H and load g. sgn +1: the points belong to the nest, -1: to the leg. Returns the deepest overlap."""
    deep = 0.0
    np_, nh = len(lo), len(lo)
    m = MNT + q[:3]
    TBr, TBt = TB[:3, :3], TB[:3, 3]
    N = TA if sgn > 0 else TB
    gl, gh = np.array([lo[:, k].min() for k in range(3)]), np.array([hi[:, k].max() for k in range(3)])
    n, n2, r, u = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
    J = np.zeros(6)
    for i in range(len(Q)):
        x = X[i]
        if x[0] < gl[0] or x[0] > gh[0] or x[1] < gl[1] or x[1] > gh[1] or x[2] < gl[2] or x[2] > gh[2]:
            continue
        for j in range(nh):
            if x[0] < lo[j, 0] or x[0] > hi[j, 0] or x[1] < lo[j, 1] or x[1] > hi[j, 1] or x[2] < lo[j, 2] or x[2] > hi[j, 2]:
                continue
            best, kb, inside = -1e9, -1, True
            for k in range(i0[j], i0[j + 1]):
                e = x[0] * F[k, 0] + x[1] * F[k, 1] + x[2] * F[k, 2] + F[k, 3]
                if e >= 0:
                    inside = False
                    break
                if Rf[k] and e > best:
                    best, kb = e, k
            if not inside or kb < 0:
                continue
            d = -best
            deep = max(deep, d)
            for a in range(3):
                n[a] = sgn * (N[a, 0] * F[kb, 0] + N[a, 1] * F[kb, 1] + N[a, 2] * F[kb, 2])
                r[a] = Q[i, a] - m[a]
            J[0], J[1], J[2] = n[0], n[1], n[2]
            J[3], J[4], J[5] = r[1] * n[2] - r[2] * n[1], r[2] * n[0] - r[0] * n[2], r[0] * n[1] - r[1] * n[0]
            for a in range(6):
                g[a] -= KC * d * J[a]
                for b in range(6):
                    H[a, b] += KC * J[a] * J[b]
            if mu > 0:
                w = Q[i] - TBt                                              # nest coordinates of the point, then where that was before
                l0 = TBr[0, 0] * w[0] + TBr[1, 0] * w[1] + TBr[2, 0] * w[2]
                l1 = TBr[0, 1] * w[0] + TBr[1, 1] * w[1] + TBr[2, 1] * w[2]
                l2 = TBr[0, 2] * w[0] + TBr[1, 2] * w[1] + TBr[2, 2] * w[2]
                un = 0.0
                for a in range(3):
                    own = Q[i, a] - (TBo[a, 0] * l0 + TBo[a, 1] * l1 + TBo[a, 2] * l2 + TBo[a, 3])
                    leg = Q[i, a] - (dAi[a, 0] * Q[i, 0] + dAi[a, 1] * Q[i, 1] + dAi[a, 2] * Q[i, 2] + dAi[a, 3])
                    u[a] = own - leg
                    un += u[a] * n[a]
                L = 0.0
                for a in range(3):
                    u[a] -= un * n[a]
                    L += u[a] * u[a]
                k_ = mu * KC * d / (math.sqrt(L) + 0.03)
                g[0] += k_ * u[0]; g[1] += k_ * u[1]; g[2] += k_ * u[2]
                g[3] += k_ * (r[1] * u[2] - r[2] * u[1]); g[4] += k_ * (r[2] * u[0] - r[0] * u[2]); g[5] += k_ * (r[0] * u[1] - r[1] * u[0])
                for c in range(3):
                    for a in range(3):
                        n2[a] = (1.0 if a == c else 0.0) - n[c] * n[a]
                    J[0], J[1], J[2] = n2[0], n2[1], n2[2]
                    J[3], J[4], J[5] = r[1] * n2[2] - r[2] * n2[1], r[2] * n2[0] - r[0] * n2[2], r[0] * n2[1] - r[1] * n2[0]
                    for a in range(6):
                        for b in range(6):
                            H[a, b] += k_ * J[a] * J[b]
    return deep

def _inv(T):
    I = np.eye(4)
    I[:3, :3] = T[:3, :3].T
    I[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return I

def _parts(s):
    if not hasattr(s, "_p"):
        s._p = (s.lo, s.hi, s.F, s.Rf, np.append(s.i0, len(s.F)))
    return s._p

def settle(A, TA, B, q, pull=None, mu=0.0, T_old=None, it=150, soft=1.0):
    """Nest position q after the leg part A moved from T_old to TA. mu: Coulomb friction against the slip of this step
    (smoothed below 0.03 mm). Returns q, deepest overlap left, converged."""
    K, TBo = stiff(), pose(q)
    dAi = T_old @ _inv(TA) if T_old is not None else np.eye(4)
    if T_old is None:
        mu = 0.0
    QA, Ai = A.Q @ TA[:3, :3].T + TA[:3, 3], _inv(TA)
    XX = Ai[:3, :3].T
    done = False
    for n in range(it + 1):
        TB = pose(q)
        H, g = np.diag(K + DAMP * (soft if soft > 1 else max(0.08, 0.85 ** n)) * (1.0 if pull is not None else 0.2)), K * q
        QB, Bi = B.Q @ TB[:3, :3].T + TB[:3, 3], _inv(TB)
        dp = _asm(QB, QB @ XX + Ai[:3, 3], 1.0, *_parts(A), q, TA, TBo, TB, dAi, mu, H, g, KC, MNT)
        dp = max(dp, _asm(QA, QA @ Bi[:3, :3].T + Bi[:3, 3], -1.0, *_parts(B), q, TA, TBo, TB, dAi, mu, H, g, KC, MNT))
        if done or n == it:
            break
        stops(q, H, g)
        if pull is not None:                             # magnet: force on the nest at a point
            f, p = pull(TB)
            g = g - np.concatenate([f, np.cross(p - MNT - q[:3], f)])
        s = -np.linalg.solve(H, g)
        s *= min(1.0, 0.7 / (np.abs(s[:3]).max() + 1e-9), 0.04 / (np.abs(s[3:]).max() + 1e-9))
        q = q + s
        done = bool(np.abs(s[:3]).max() < 4e-3 and np.abs(s[3:]).max() < 4e-4)
    return q, float(dp), done

# ---------------------------------------------------------------- the leg
def Ry(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a), 0], [0, 1, 0, 0], [math.sin(a), 0, math.cos(a), 0], [0, 0, 0, 1.0]])
def Tr(x, y, z):
    M = np.eye(4); M[:3, 3] = x, y, z
    return M
def Rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0, 0], [math.sin(a), math.cos(a), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
def shinM(th, al, ps):               # hip axis frame, z from the knee axis
    return Rz(th) @ Tr(XK, 0, 0) @ Ry(al) @ Tr(FEM, 0, 0) @ Ry(90.0 - ps)

def path_angles(al0, h, dx=0.0):     # knee and ankle that put the mouth h above its seat, on the socket's axis (dx off it)
    T = np.linalg.inv(shinM(0, al0, 90.0))
    f = lambda v: ((T @ shinM(0, v[0], v[1]) @ np.array([0, 0, MZ, 1.0]))[[0, 2]] - [dx, MZ + h])
    return tuple(fsolve(f, (al0 + h, 90.0 + h)))

def r_groove(al0):
    return float((shinM(0, al0, 90.0) @ np.array([0, 0, (G0 + G1) / 2, 1.0]))[0])

# ---------------------------------------------------------------- magnets
def disc_force(gap, r=3.0, t=4.0, Br=1.30):
    """Two equal coaxial discs attracting (N35-N42, Br 1.30 T), N, by the charged-face integral on the axis symmetry."""
    from scipy.integrate import quad
    from scipy.special import j1
    I = lambda z: quad(lambda k: (j1(k) ** 2) / k * math.exp(-k * z / r), 1e-9, 60, limit=300)[0]
    mu0 = 4e-7 * math.pi
    # face charge sigma = Br/mu0; F = mu0/2 * ... summed over the four face pairs
    pre = math.pi * Br ** 2 / mu0 * (r * 1e-3) ** 2
    g = lambda z: quad(lambda k: j1(k) ** 2 / k * math.exp(-k * z / r), 1e-9, 200, limit=500)[0]
    return pre * (g(gap) - 2 * g(gap + t) + g(gap + 2 * t))

class Dock:
    """One loop: nest in the frame of the docked shin (thigh at al0)."""
    def __init__(s, al0, th0=149.0):
        s.al, s.th, s.r = al0, th0, r_groove(al0)
        s.T0 = np.linalg.inv(shinM(th0, al0, 90.0))
        s.sock, s.tool = Body(socket_pieces(), shut=1), Body(tool_pieces())
        s.nest = Body(nest_pieces(s.r, al0))
        s.both = Body(nest_pieces(s.r, al0) + tool_pieces(), shut=-1)
    def leg(s, h, e, th=None):       # shin pose in the dock frame, commanded h above the seat, joint errors e (hip, knee, ankle)
        a, p = path_angles(s.al, h)
        return s.T0 @ shinM((s.th if th is None else th) + e[0], a + e[1], p + e[2])

def slack(q):                        # share of the nest's free travel in use, 1 = on a stop
    R = rot(q[3:])
    y = [q[1] + (R @ [x, 0, z])[1] for x in (-SX, SX) for z in (-SZ, SZ)]
    return float(max(abs(q[0]) / FLOAT, abs(q[2]) / FLOAT, max(y) / FLOATY, -q[1] / PULL))

def tail(A, B, T, q):                # seated? gap, sideways, tilt, twist of the socket against the tool
    R = np.linalg.inv(pose(q)) @ T
    m = R @ np.array([0, 0, MZ, 1.0])
    tilt = math.degrees(math.acos(min(1.0, R[2, 2])))
    return float(m[2] - MZ), float(math.hypot(m[0], m[1])), tilt, math.degrees(math.atan2(R[1, 0] - R[0, 1], R[0, 0] + R[1, 1]))

WIG = 1.0                            # deg, the shake at the end of each push: hip, then ankle, each way and back
SHAKE = [np.array(v, float) * WIG for v in ((1, 0, 0), (0, 0, 0), (-1, 0, 0), (0, 0, 0), (0, 0, 1), (0, 0, 0), (0, 0, -1), (0, 0, 0))]
def advance(A, B, leg, v0, v1, q, pull, mu, level=0):
    """Move the leg from command v0 to v1; if the solver leaves an overlap, take the way in smaller bites."""
    M0, M1 = (leg(v0) if v0 is not None else None), leg(v1)
    q1, pen, done = settle(A, M1, B, q, pull and pull(M1), mu, M0)
    if pen > 0.06 and level < 3 and v0 is not None:
        vm = (np.asarray(v0) + np.asarray(v1)) / 2
        q1, p0, _ = advance(A, B, leg, v0, vm, q, pull, mu, level + 1)
        q1, pen, done = advance(A, B, leg, vm, v1, q1, pull, mu, level + 1)
        pen = max(p0 if level < 2 else 0.0, pen)
    elif pen > 0.06:
        q2, p2, d2 = settle(A, M1, B, q, pull and pull(M1), mu, M0, 400, 6.0)
        if p2 < pen:
            q1, pen, done = q2, p2, d2
    return q1, pen, done

def fetch(D, e, over=None, mu=0.0):
    """Bare socket pushed onto the parked tool: down past the seat, a small shake, back to seat height. Returns result dict."""
    q, rows, v0, e = np.zeros(6), [], None, np.asarray(e, float)
    over = OVER if over is None else over
    def pull(M):                     # magnet pair, only when close
        t = (M @ np.array([0, 0, MZ + LE + 0.1, 1.0]))[:3]
        def f(T):
            p = (T @ np.array([0, 0, MZ + LE - 0.4, 1.0]))[:3]
            v = t - p
            n = np.linalg.norm(v)
            return v / (n + 1e-9) * float(np.interp(max(n - 0.5, 0.0), MAGX, MAGF)), p
        return f
    z = (0.0, 0.0, 0.0)
    way = [(h,) + z for h in list(np.arange(26.0, 10.0, -2.0)) + list(np.arange(10.0, -over - 0.01, -1.0))]
    way += [(-over,) + tuple(w) for w in SHAKE]          # a small shake, to let friction go
    way += [(h,) + z for h in np.arange(-math.floor(over), 0.1, 1.0)]     # back to the seat height: held down, the springs behind the fork would lever the joint open
    leg = lambda v: D.leg(v[0], e + np.asarray(v[1:]))
    for v in way:
        q, pen, done = advance(D.sock, D.both, leg, v0, v, q, pull, mu)
        v0, M = v, leg(v)
        rows.append((v[0], pen) + tail(None, None, M, q) + (slack(q),))
    r = rows[-1]
    ok = r[1] < 0.15 and r[2] < 0.25 and max(w[1] for w in rows) < 0.6
    return dict(ok=bool(ok), gap=r[2], side=r[3], tilt=r[4], twist=r[5], pen=r[1], float=max(w[6] for w in rows), q=q, rows=rows, M=M)

MAGX = np.array([0, .3, .6, 1, 1.5, 2, 3, 5, 8, 30.])
MAGF = np.array([disc_force(0.3 + g) for g in MAGX])          # 0.3 mm of play and glue between the discs when seated

def drop(D, e, yover=5.5, mu=0.0):
    """Leg slides its tool into the empty fork by the hip, past the stop, and shakes up and down. Lifting off is fetch backwards."""
    q, rows, v0, e = np.zeros(6), [], None, np.asarray(e, float)
    way = [(y, 0.0) for y in list(np.arange(-32.0, -16.0, 4.0)) + list(np.arange(-16.0, -4.0, 1.5)) + list(np.arange(-4.0, yover + 0.1, 1.0))]
    way += [(yover, w) for w in (-WIG, 0.0, WIG, 0.0)]
    leg = lambda v: D.leg(0.0, e + [0, v[1], v[1]], D.th + math.degrees(v[0] / D.r))        # knee and ankle together: straight up and down
    for v in way:
        q, pen, done = advance(D.tool, D.nest, leg, v0, v, q, None, mu)
        v0, M = v, leg(v)
        rows.append((v[0], pen) + tail(None, None, M, q) + (slack(q),))
    R = np.linalg.inv(pose(q)) @ M
    a = R @ np.array([0, 0, (G0 + G1) / 2, 1.0])
    ok = max(w[1] for w in rows) < 0.6 and rows[-1][1] < 0.15 and abs(a[0]) < 0.45 and abs(a[2] - (G0 + G1) / 2) < GZ + 0.3 and a[1] > -0.8
    return dict(ok=bool(ok), float=max(w[6] for w in rows), at=a[:3], q=q, M=M, rows=rows)

def samples(n, lim, seed=1):
    return np.random.default_rng(seed).uniform(-lim, lim, (n, 3))
CORNERS = np.array([(a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], float)

def _one(a):
    al, e, mu = a
    D = _D.setdefault(al, None) or _D.__setitem__(al, Dock(al)) or _D[al]
    f, g = fetch(D, e, mu=mu), drop(D, e, mu=mu)
    ent = min(f["rows"], key=lambda r: abs(r[0] - LE))
    return dict(al=al, e=[float(v) for v in e], mu=mu, fetch=f["ok"], drop=g["ok"], gap=f["gap"], twist=f["twist"], ffloat=f["float"], dfloat=g["float"], at=[float(v) for v in g["at"]])
_D = {}
def trial(al, E, mu, procs=3):
    import multiprocessing as mp
    with mp.get_context("fork").Pool(procs) as p:
        return p.map(_one, [(al, e, mu) for e in E], chunksize=2)
