"""Netlist reader shared by the layout scripts: PARTS[ref] = (value, footprint, {pin: net})."""
import re
from pathlib import Path
def _sx(t):
    out = []; st = [out]
    for m in re.finditer(r"\"((?:[^\"\\]|\\.)*)\"|([()])|([^\s()\"]+)", t):
        if m.group(2) == "(": n = []; st[-1].append(n); st.append(n)
        elif m.group(2) == ")": st.pop()
        else: st[-1].append(m.group(1) if m.group(1) is not None else m.group(3))
    return out[0]
def _g(n, k): return next((c for c in n if isinstance(c, list) and c[0] == k), None)
def load(path=Path(__file__).resolve().parent / "rev_f.net"):
    """-> {ref: (value, footprint, {pin: net}, (sheet uuid path, symbol uuid))}"""
    t = _sx(path.read_text()); P = {}
    for c in _g(t, "components")[1:]: P[_g(c, "ref")[1]] = (_g(c, "value")[1], _g(c, "footprint")[1], {}, (_g(_g(c, "sheetpath"), "tstamps")[1], _g(c, "tstamps")[1]))
    for n in _g(t, "nets")[1:]:
        nm = _g(n, "name")[1]
        for d in n:
            if isinstance(d, list) and d[0] == "node": P[_g(d, "ref")[1]][2][_g(d, "pin")[1]] = nm
    return P
def short(n): return n if n.startswith("unconnected-") else n.rsplit("/", 1)[-1]
if __name__ == "__main__":
    for r, (v, f, n, _) in load().items(): print(r, v, f.split(":")[1][:22], " ".join(f"{p}={short(x)}" for p, x in n.items() if not x.startswith("unc")) if len(n) < 15 else f"{len(n)} pins")
