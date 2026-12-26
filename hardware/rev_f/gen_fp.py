#!/usr/bin/env python3
"""Two footprints KiCad does not have, from TI's land pattern drawings: RPA0010A (4224047/A, TPS56A37) and RPW0010A (4225183/A, TPS25947). Top view, y down."""
from pathlib import Path
O = Path(__file__).resolve().parent / "revf.pretty"
def pad(n, *rects):                                   # rects (cx, cy, w, h), y UP as in the drawing; one custom pad from the first rect + the others
    cx, cy, w, h = rects[0]; lay = '(layers "F.Cu" "F.Mask" "F.Paste")'
    if len(rects) == 1:
        return f'  (pad "{n}" smd roundrect (at {cx:g} {-cy:g}) (size {w:g} {h:g}) {lay} (roundrect_rratio {min(.2, .05 / min(w, h)):.3f}) (solder_mask_margin 0.05))'
    g = "".join(f'(gr_poly (pts {" ".join(f"(xy {x - cx:g} {-(y - cy):g})" for x, y in ((a - c / 2, b - d / 2), (a + c / 2, b - d / 2), (a + c / 2, b + d / 2), (a - c / 2, b + d / 2)))}) (width 0) (fill yes))' for a, b, c, d in rects[1:])
    return f'  (pad "{n}" smd custom (at {cx:g} {-cy:g}) (size {w:g} {h:g}) {lay} (solder_mask_margin 0.05) (options (clearance outline) (anchor rect)) (primitives {g}))'
def line(l, x0, y0, x1, y1, w): return f'  (fp_line (start {x0} {y0}) (end {x1} {y1}) (stroke (width {w}) (type solid)) (layer "{l}"))'
def fp(name, descr, pads, half, crt, dot):
    h, c = half, crt; o = [f'(footprint "{name}" (version 20241229) (generator "gen_fp") (layer "F.Cu") (descr "{descr}") (attr smd)',
      f'  (property "Reference" "REF**" (at 0 {-c - .8}) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))', f'  (property "Value" "{name}" (at 0 {c + .8}) (layer "F.Fab") (effects (font (size 0.6 0.6) (thickness 0.1))))']
    o += [line("F.CrtYd", *q, .05) for q in ((-c, -c, c, -c), (c, -c, c, c), (c, c, -c, c), (-c, c, -c, -c))] + [line("F.Fab", *q, .1) for q in ((-h + .5, -h, h, -h), (h, -h, h, h), (h, h, -h, h), (-h, h, -h, -h + .5), (-h, -h + .5, -h + .5, -h))]
    o.append(f'  (fp_circle (center {dot[0]} {dot[1]}) (end {dot[0] + .12} {dot[1]}) (stroke (width 0.12) (type solid)) (fill solid) (layer "F.SilkS"))')
    (O / f"{name}.kicad_mod").write_text("\n".join(o + pads) + "\n)\n")
fp("TI_RPA_VQFN-HR-10_3x3mm", "TI RPA0010A VQFN-HR 3x3 mm, land pattern 4224047/A",
   [pad(i + 1, (-1.4, .75 - .5 * i, .6, .25)) for i in range(4)] + [pad(5, (-.93, -1.4, .25, .6)), pad(6, (.37, -.85, .25, 1.7)), pad(7, (.87, -1.4, .25, .6)),
    pad(8, (.95, .65, .4, 2.1), *[(1.42, y, .56, .25) for y in (.75, .25, -.25)]), pad(9, (-.21, .65, .4, 2.1)), pad(10, (-.93, 1.4, .25, .6))], 1.5, 1.95, (-2.05, -1.25))
def side(s): return s
fp("TI_RPW_QFN-10_2x2mm", "TI RPW0010A VQFN-HR 2x2 mm, land pattern 4225183/A",
   [pad(1, (-.9, .7, .6, .3), (-.725, .875, .25, .65)), pad(2, (-.9, .225, .6, .25)), pad(3, (-.9, -.225, .6, .25)), pad(4, (-.9, -.7, .6, .3), (-.725, -.875, .25, .65)),
    pad(5, (-.25, 0, .3, 2.4)), pad(6, (.25, 0, .3, 2.4)), pad(7, (.9, -.7, .6, .3), (.725, -.875, .25, .65)), pad(8, (.9, -.225, .6, .25)), pad(9, (.9, .225, .6, .25)), pad(10, (.9, .7, .6, .3), (.725, .875, .25, .65))], 1.0, 1.45, (-1.55, -.95))
