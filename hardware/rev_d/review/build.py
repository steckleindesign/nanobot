#!/usr/bin/env python3
"""Build pdb_review.pdf: crop schematic blocks out of ../pdb.pdf, then compile the Typst doc.

Run:  uv run --with typst --with pillow python build.py
(re-export ../pdb.pdf first with `kicad-cli sch export pdf -o pdb.pdf pdb.kicad_sch`)
"""
import subprocess, tempfile
from pathlib import Path
from PIL import Image
import typst

HERE = Path(__file__).resolve().parent
PDB = HERE.parent
DPI = 300
PXMM = DPI / 25.4

# name: (schematic page, x0, y0, x1, y1) in mm on the A3 sheet
CROPS = {
    "input":     (1, 15, 40, 120, 76),
    "bulk":      (1, 112, 42, 200, 78),
    "ina226":    (1, 170, 51, 270, 109),
    "buck":      (2, 12, 21, 192, 74),
    "u7":        (3, 45, 20, 124, 92),
    "u8":        (3, 45, 100, 124, 172),
    "pulldowns": (3, 128, 32, 322, 72),
    "series":    (3, 128, 116, 322, 152),
    "headers":   (3, 20, 170, 345, 252),
    "mcu":       (4, 138, 36, 244, 240),
    "reg3v3":    (4, 14, 28, 142, 78.5),
    "usb":       (4, 22, 78, 130, 148),
    "swd":       (4, 22, 152, 112, 205),
    "buttons":   (4, 22, 206, 130, 262),
    "decoupling": (4, 250, 28, 412, 68),
    "crystal":   (4, 250, 74, 372, 112),
    "imu":       (4, 250, 122, 382, 182),
    "expansion": (4, 250, 186, 410, 252),
}
# Neighbouring parts that poke into a crop are painted out (sheet mm, same coords as CROPS).
MASKS = {
    "input":  [(111.5, 49, 120, 55)],
    "bulk":   [(112, 56, 120.5, 61), (186.5, 61.5, 200, 78), (183, 70, 200, 78)],
    "ina226": [(170, 51, 187.5, 70), (187.5, 51, 197, 61.2), (170, 70, 176, 79)],
}

with tempfile.TemporaryDirectory() as td:
    subprocess.run(["pdftoppm", "-r", str(DPI), "-png", str(PDB / "pdb.pdf"), f"{td}/pg"],
                   check=True, stderr=subprocess.DEVNULL)
    pages = {int(p.stem.split("-")[-1]): Image.open(p) for p in Path(td).glob("pg-*.png")}
    for name, (pg, x0, y0, x1, y1) in CROPS.items():
        box = tuple(round(v * PXMM) for v in (x0, y0, x1, y1))
        im = pages[pg].convert("RGB").crop(box)
        bg = im.getpixel((2, 2))
        for mx0, my0, mx1, my1 in MASKS.get(name, []):
            im.paste(bg, tuple(round((v - o) * PXMM) for v, o in ((mx0, x0), (my0, y0), (mx1, x0), (my1, y0))))
        im.save(HERE / "img" / f"{name}.png", optimize=True)

# PCB floor plan: the board outline inside the existing top render
for src, dst in (("render_top.png", "pcb_top.png"), ("render_bottom.png", "pcb_bottom.png")):
    Image.open(PDB / src).save(HERE / "img" / dst)

typst.compile(str(HERE / "pdb_review.typ"), output=str(HERE / "pdb_review.pdf"))
print("wrote", HERE / "pdb_review.pdf")
