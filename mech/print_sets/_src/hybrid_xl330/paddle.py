"""Claw side cover (cap) with a sweeping paddle, in the shin frame of reach.py (x along the shin, -y = sweeping side).
Built on the printed cap of boards_on_edge_xl330 (cap_R fits the LEFT leg and the other way round: claws are swapped)."""
import cadquery as cq, pathlib
CAP = pathlib.Path(__file__).resolve().parents[2] / "boards_on_edge_xl330" / "cap_L.step"
OFF, X0, X1, Z0, Z1 = 34.0, -35.0, 28.0, -15.5, 7.5
def b(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))
def paddle(off=OFF, x0=X0, x1=X1, z0=Z0, z1=Z1):
    c = cq.importers.importStep(str(CAP)).rotate((0, 0, 0), (0, 1, 0), -90)          # step (x, y, z) -> (-z, y, x)
    c = c.mirror("XY")                                                               # claws swapped = mirrored in z
    p = b(x0, x1, -off, -off+2.0, z0, z1).edges("|Y").fillet(3.0)
    for x in (15.5, 29.0): p = p.union(b(x, x+2.0, -off+0.5, -21.0, max(z0, -14.0), z1-1.0))
    return c.union(p)
