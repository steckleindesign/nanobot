"""Changed parts of the hybrid with stacked-knee legs: plain tray, two claw covers with the shorter paddle. drawer.step is from build.py."""
import cadquery as cq, pathlib, paddle as PD
from sreach import plain_tray
OUT = pathlib.Path(__file__).resolve().parents[2] / "hybrid_xl330"; c = PD.paddle(38, -10, 45)
for n, s in (("tray", plain_tray()), ("cap_paddle_left_leg", c), ("cap_paddle_right_leg", c.mirror("XZ"))):
    cq.exporters.export(s, str(OUT / (n + ".step"))); b = s.val().BoundingBox(); print(n, s.solids().size(), s.val().isValid(), [round(v, 1) for v in (b.xlen, b.ylen, b.zlen)])
