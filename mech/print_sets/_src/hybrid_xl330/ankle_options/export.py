import sys, opts, pathlib, cadquery as cq
for n, kw in (("beside", {}), ("straddle", dict(dz=-12, dx=-10)), ("bent", dict(dz=-22, dx=-16, bend=45))):
    sol, _ = opts.solids(**dict(opts.PRESET[n], **kw)); a = cq.Assembly()
    for i, s in enumerate(sol["cshin"]): a.add(s, name=f"p{i}")
    a.save(str(pathlib.Path(sys.argv[1]) / f"claw_shin_{n}_concept.step")); print(n, "ok")
sys.argv[1:] = ["lip", "sit", "x"]
