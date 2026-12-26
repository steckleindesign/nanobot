#!/usr/bin/env python3
"""route.dsn -> route2.dsn without the plane layers In1, In3, In4 (planes only, already tied by vias): the router may use F, In2 and B."""
import re
L = open("route.dsn").read().split("\n"); out = []; i = 0
def depth(l): l = l.replace('(string_quote ")', ""); l = re.sub(r'"[^"]*"', "", l); return l.count("(") - l.count(")")
while i < len(L):                                   # a form = a line and the lines up to where its brackets close
    if re.search(r"\((?:layer|circle|polygon|path|rect) In[134]\.Cu\b", L[i]):
        d = depth(L[i])
        while d > 0: i += 1; d += depth(L[i])
        assert d == 0, (i, L[i])
    else: out.append(L[i])
    i += 1
s = "\n".join(out); assert "In1.Cu" not in s and "In3.Cu" not in s and "In4.Cu" not in s and sum(map(depth, out)) == sum(map(depth, L)), sum(map(depth, out))
import json                                         # finished plane vias and their tracks as keep-outs
k = "".join(f"\n    ({w} \"\" (polygon {l} 0 " + " ".join(f"{x} {y}" for x, y in p + p[:1]) + "))" for l, p, w in json.load(open("keepouts.json")))
m = re.search(r"\n    \(boundary.*?\n    \)", s, re.S); s = s[:m.end()] + k + s[m.end():]
open("route2.dsn", "w").write(s); print("ok", s.count("(net "), "nets,", len(L) - len(out), "lines removed")
