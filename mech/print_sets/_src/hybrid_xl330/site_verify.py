"""Full-CAD collision check of joint sets made in the website viewer. python site_verify.py <rand.json>"""
import sys, json, multiprocessing as mp
arg = sys.argv.pop(1)
from site_model import *
def one(q): return sorted(map(str, clashes(assembly(dict(legs=q, belly=60)))))
if __name__ == "__main__":
    Q = json.load(open(arg))
    with mp.Pool(12) as p: R_ = p.map(one, Q, chunksize=4)
    bad = [(i, r) for i, r in enumerate(R_) if r]; print("checked", len(Q), "colliding", len(bad))
    for x in bad[:25]: print(x)
