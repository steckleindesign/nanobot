"""Writes the changed printed parts of the hybrid: tray, two claw covers with paddles, drawer with the longer lip."""
import cadquery as cq, pathlib, tray as TR, paddle as PD
SETS = pathlib.Path(__file__).resolve().parents[2]; OUT = SETS / "hybrid_xl330"
FLARE = (4, 4, 18)
def lip():                        # 2026-12-25: 20 mm longer (ends 98 mm from the body's centre) and full width, so that a front leg's sweep leaves things ON it (playground physics test)
    return cq.Workplane("XY").polyline([(58,-48),(66,-48),(74,-40),(92,-40),(98,-34),(98,34),(92,40),(74,40),(66,48),(58,48)]).close().extrude(1.6)\
        .cut(cq.Workplane("XZ").polyline([(92,1.6),(99,0.8-0.133),(99,3),(92,3)]).close().extrude(60, both=True))      # bevel: 0.8 at the edge
def drawer():
    d = cq.importers.importStep(str(SETS / "low_drawer_xl330/drawer.step")); b = d.val().BoundingBox()
    d = d.translate((65.0-b.xmax, -(b.ymin+b.ymax)/2, -b.zmin)); return d.union(lip())
if __name__ == "__main__":
    c = PD.paddle()
    for n, s in (("tray", TR.tray(FLARE)), ("cap_paddle_left_leg", c), ("cap_paddle_right_leg", c.mirror("XZ")), ("drawer", drawer())):
        cq.exporters.export(s, str(OUT / (n + ".step"))); b = s.val().BoundingBox()
        print(n, "solids", s.solids().size(), "valid", s.val().isValid(), [round(v,1) for v in (b.xlen,b.ylen,b.zlen)], round(s.val().Volume()/1000,1), "cm3")
