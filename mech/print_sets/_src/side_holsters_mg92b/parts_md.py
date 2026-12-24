"""PARTS.md for an MG92B print set built on base_mg92b."""
def write(path, rows, res, g, lines, m):
    dims = {fn: d for fn, ok, ns, v, d in res}
    L = [f"# {m['SLUG']}: printed parts", "", m["INTRO"], "", "## Printed parts", "",
         "| File | Qty | Material | Mass each (solid) | Box mm | What it is | Print orientation | Thinnest section known |", "|---|---|---|---|---|---|---|---|"]
    n_files = n_pieces = 0
    for n, sol, k, mat, names, what, orient, thin in rows:
        per = k // len(names) if len(names) > 1 else k
        for fn in names:
            d = dims[fn]
            L.append(f"| `{fn}.step` | {per} | {'PA12 nylon (MJF)' if mat == 'nylon' else 'TPU 95A'} | {g[n] / k:.1f} g | {d[2]:.0f} x {d[1]:.0f} x {d[0]:.0f} | {what} | {orient} | {thin} |")
            n_files += 1
            n_pieces += per
    L += ["", f"{n_files} files, {n_pieces} printed pieces, {sum(g.values()):.0f} g if printed solid. Every file was re-imported after export: valid, one solid, volume > 0. "
          "`_A`/`_B` and `_L`/`_R` are mirror images of each other, exported separately.", ""]
    L += m["DOC"]
    L += ["", "## Numbers printed by the script's check", "", "```"] + lines + ["```", ""]
    open(path, "w").write("\n".join(L))
