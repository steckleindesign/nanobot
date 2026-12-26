"""Six foot tips and two finger pads joined by one flat bar, for a printer whose smallest TPU part is 10 x 10 x 30 mm. Cut the parts off the bar with scissors."""
import cadquery as cq, sys
boot = cq.importers.importStep("both_tpu_boot.step"); pad = cq.importers.importStep("revF_tpu_fpad.step")
b = boot.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, -54.0))            # rim down on the bed: z 0..16
p = pad.rotate((0, 0, 0), (0, 1, 0), 90)                                       # flat: 2 mm high
pb = p.val().BoundingBox(); p = p.translate((-pb.xmin, -pb.ymin, -pb.zmin))    # corner at the origin
PITCH = 21.0; out = None; BARX = (7.5, 10.5)
for i in range(6): s = b.translate((0, i * PITCH, 0)); out = s if out is None else out.union(s)
for j in range(2): out = out.union(p.translate((BARX[1] - 0.8, 10 + j * 31.0, 0)))
out = out.union(cq.Workplane("XY").box(BARX[1] - BARX[0], 5 * PITCH + 4, 2.0, centered=False).translate((BARX[0], -2, 0)))
bb = out.val().BoundingBox(); print("solids", out.solids().size(), "valid", out.val().isValid(), "size %.1f x %.1f x %.1f" % (bb.xlen, bb.ylen, bb.zlen), "volume %.0f (6 boots + 2 pads = %.0f)" % (out.val().Volume(), 6 * boot.val().Volume() + 2 * pad.val().Volume()))
cq.exporters.export(out, "tpu_joined_6_boots_2_fpads.step")
