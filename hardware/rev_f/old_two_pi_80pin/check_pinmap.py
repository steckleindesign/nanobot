#!/usr/bin/env python3
"""Check pinmap.py against the ST datasheet (DS12288, stm32g474qb.pdf converted with `pdftotext -layout`).

Usage: python3 check_pinmap.py /path/to/stm32g474.txt
Table 13 (alternate functions) is parsed by column position; ADC channels are looked up in Table 12.
The LQFP-80 pin numbers are checked against KiCad's STM32G474M_B-C-E_Tx symbol (made from ST's pin database).
"""
import re, sys
from pinmap import PINMAP, POWER, UNUSED
L = open(sys.argv[1]).read().split("\n")
t12 = next(i for i, l in enumerate(L) if "Table 12." in l and i > 3000)
t13 = next(i for i, l in enumerate(L) if "Table 13. Alternate function" in l and i > 5000)
end = next(i for i, l in enumerate(L) if i > t13 and "Electrical characteristics" in l and re.match(r"^\s*5\s", l))
AF, cols = {}, None
for i in range(t13, end):
    l = L[i]
    if re.search(r"AF0\s+AF1\s+AF2", l):
        cols = [(m.start() + m.end()) / 2 for m in re.finditer(r"AF\d+", l)]
    m = re.match(r"^(\s*(?:Port [A-G]\s+)?)(P[A-G]\d+)\b", l)
    if not (m and cols):
        continue
    blk, j = [], i - 1
    while j > t13 and L[j].strip() and not re.search(r"\bP[A-G]\d+\b", L[j][:m.end() + 2]):
        blk.insert(0, L[j]); j -= 1
    blk.append(l[:m.start(2)] + " " * len(m.group(2)) + l[m.end(2):])
    j = i + 1
    while j < end and L[j].strip() and not re.match(r"^\s*(?:Port [A-G]\s+)?P[A-G]\d+\b", L[j]):
        blk.append(L[j]); j += 1
    cells = [""] * 16
    for b in blk:
        for t in re.finditer(r"\S+", b):
            c = (t.start() + t.end()) / 2
            k = min(range(16), key=lambda q: abs(cols[q] - c))
            if abs(cols[k] - c) < 9:
                cells[k] += t.group(0)
    AF[m.group(2)] = cells
ADC = {}
for i in range(t12, t13):
    m = re.search(r"\b(P[A-G]\d+)(?:-\S+)?\s+I/O\s", L[i])
    if m:
        ADC[m.group(1)] = set(re.findall(r"ADC\d+_\s?IN\d+", " ".join(L[i - 6:i + 7])))
sym = open("/usr/share/kicad/symbols/MCU_ST_STM32G4.kicad_sym").read()
a = sym.find('(symbol "STM32G474M_B-C-E_Tx"'); sym = sym[a:sym.find('\n\t(symbol "', a + 10)]
kpin = {nu: nm for nm, nu in re.findall(r'\(name "([^"]*)".*?\(number "([^"]*)"', sym, re.S)}
bad, seen = 0, set()
for num, port, net, fn, af in PINMAP:
    ok = kpin.get(str(num)) == port and num not in seen and num not in POWER
    seen.add(num)
    if af is not None:
        ok = ok and fn in AF[port][af]
        src = f"AF{af} cell = {AF[port][af]}"
    elif fn.startswith("ADC"):
        ok = ok and fn in ADC.get(port, ())
        src = f"Table 12: {sorted(ADC.get(port, ()))}"
    else:
        src = "GPIO / system pin"
    bad += not ok
    print(f"{'ok ' if ok else 'BAD'} {num:3d} {port:5s} {net:10s} {fn:14s} {src}")
for num, name in list(POWER.items()):
    if not re.match(r"V(BAT|DD|SS|DDA|SSA|REF\+)$", kpin[str(num)]):
        bad += 1; print("BAD power pin", num, kpin[str(num)])
print(f"{len(PINMAP)} signal pins, {bad} problems; unused: {UNUSED}")
sys.exit(1 if bad else 0)
