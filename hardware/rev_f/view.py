#!/usr/bin/env python3
"""Quick picture of placement.json: both sides seen from above. python3 view.py out.svg"""
import json, sys, place as p
P = json.load(open(p.H / "placement.json")); S = 11; o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{int(2 * 74 * S)}" height="{int(58 * S)}" font-family="sans-serif"><rect width="100%" height="100%" fill="#fff"/>']
for k, side in enumerate("TB"):
    o.append(f'<g transform="translate({k * 74 * S + S},{S})"><rect width="{72 * S}" height="{56 * S}" fill="#eef5ee" stroke="#000"/>')
    for r, pl in P.items():
        a, b, c, d = p.crt(r, pl)
        if pl[3] == side:
            o.append(f'<rect x="{a * S}" y="{b * S}" width="{(c - a) * S}" height="{(d - b) * S}" fill="#cfe0ff" stroke="#335" stroke-width=".6"/>')
        for n, x, y, w, h, th in p.geom(p.N[r][1])[1]:
            if pl[3] == side or th:
                u, v = p.tf(x, y, pl); w, h = (h, w) if pl[2] % 180 else (w, h); net = p.N[r][2].get(n, "")
                o.append(f'<rect x="{(u - w / 2) * S}" y="{(v - h / 2) * S}" width="{w * S}" height="{h * S}" fill="{"#666" if net == "GND" else "#d33" if net.startswith(("+5V", "V", "XT")) else "#c90"}"/>')
        if pl[3] == side: o.append(f'<text x="{(a + c) / 2 * S}" y="{(b + d) / 2 * S + 3}" font-size="{8 if (c - a) * (d - b) < 8 else 13}" text-anchor="middle" fill="#003">{r}</text>')
    for x, y in p.HOLES: o.append(f'<circle cx="{x * S}" cy="{y * S}" r="{1.35 * S}" fill="#fff" stroke="#000"/>')
    o.append("</g>")
open(sys.argv[1], "w").write("\n".join(o) + "</svg>")
