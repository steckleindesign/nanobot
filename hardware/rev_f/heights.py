#!/usr/bin/env python3
"""heights.json {ref: [u0, v0, u1, v1, side, height mm]} for the body CAD check. Heights: datasheet values where known, else a safe class value."""
import json, place as p
P = json.load(open(p.H / "placement.json")); G = [("CP_Elec_6.3x5.4", 5.8), ("CP_Elec", 8.3), ("L_Changjiang", 5.2), ("JST_EH", 6.6), ("JST_PH", 6.2), ("BM04B", 4.4), ("PinSocket_2x20", 8.5), ("PinHeader_1x", 11.0), ("PinHeader_2x05", 6.0), ("XT30", 5.4), ("USB_C", 3.3), ("MSK12", 1.6),
    ("B3U", 1.7), ("D_SMB", 2.6), ("XAL4020", 2.1), ("1210", 2.7), ("2512", .8), ("LQFP", 1.6), ("Fuse_Littelfuse", 2.7), ("TDSON", 1.1), ("SOD-123", 1.35), ("SOT-23", 1.45), ("TSSOP", 1.2), ("VSSOP", 1.1), ("0805", 1.4), ("1206", 1.7)]
o = {}
for r, pl in P.items():
    h = next((b for a, b in G if a in p.N[r][1]), 1.1); o[r] = [round(q, 2) for q in p.crt(r, pl)] + [pl[3], h]
json.dump(o, open(p.H / "heights.json", "w"), indent=0); print("tallest top", max(v[5] for v in o.values() if v[4] == "T"), "tallest bottom", max((v[5], r) for r, v in o.items() if v[4] == "B"))
