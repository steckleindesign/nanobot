"""Open top tray, body frame (z = 0 at the pan's underside). flare = (ax, ay, r): a round lobe over each front hip axis,
centre = hip axis - (ax, ay), radius r (outside), blended to the tray by tangent lines. None = the owner's original outline."""
import cadquery as cq, numpy as np
X0, X1, Y1, Z0, ZR, WALL, FLOOR = -65.0, 59.0, 53.0, 41.8, 58.8, 2.0, 2.0
NX0, NY = 45.5, 17.0                 # camera notch: open to the front
HX, HY = 79.0, 63.8
def hull(pts):
    pts = sorted(set((round(float(a), 4), round(float(b), 4)) for a, b in pts))
    def half(ps):
        h = []
        for p in ps:
            while len(h) > 1 and (h[-1][0]-h[-2][0])*(p[1]-h[-2][1]) - (h[-1][1]-h[-2][1])*(p[0]-h[-2][0]) <= 0: h.pop()
            h.append(p)
        return h
    a, b = half(pts), half(pts[::-1]); return a[:-1] + b[:-1]
def outline(flare, inset=0.0, z=Z0, h=1.0):
    r0 = 6.0
    w = cq.Workplane("XY").workplane(offset=z)
    s = w.center((X0+X1)/2, 0).rect(X1-X0-2*inset, 2*Y1-2*inset).extrude(h).edges("|Z").fillet(max(r0-inset, 1.0))
    if flare:
        ax, ay, r = flare; r -= inset
        for sg in (1, -1):
            c = np.array([HX-ax, HY-ay]); t = np.linspace(0, 2*np.pi, 73)
            pts = [(c[0]+r*np.cos(k), c[1]+r*np.sin(k)) for k in t] + [(8.0, Y1-inset), (X1-inset, NY+6+inset), (8.0, NY+6+inset)]
            s = s.union(cq.Workplane("XY").workplane(offset=z).polyline([(x, sg*y) for x, y in hull(pts)]).close().extrude(h))
    n = cq.Workplane("XY").workplane(offset=z-1).center((NX0-inset+100)/2, 0).rect(100-NX0+inset, 2*(NY+inset)).extrude(h+2)
    return s.cut(n)
def tray(flare=None):
    return outline(flare, 0, Z0, ZR-Z0).cut(outline(flare, WALL, Z0+FLOOR, ZR-Z0))
