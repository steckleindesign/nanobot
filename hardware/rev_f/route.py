#!/usr/bin/env python3
"""Autoroute route.dsn with Freerouting -> route_<tag>.ses. python3 route.py tag passes [extra freerouting args]"""
import glob, re, subprocess, sys
from pathlib import Path
H = Path(__file__).resolve().parent; T = Path.home() / ".local/share/pcb-tools"; J = glob.glob(str(T / "jdk-25*/bin/java"))[0]; tag, n = sys.argv[1], sys.argv[2]
ses = H / f"route_{tag}.ses"; ses.unlink(missing_ok=True); log = H / f"route_{tag}.log"
with open(log, "w") as f: subprocess.run(["timeout", "-k", "5", sys.argv.pop(3), J, "-Xmx4g", "-Djava.awt.headless=true", "-jar", str(T / "freerouting.jar"), "-de", str(H / "route2.dsn"), "-do", str(ses), "--router.autorouter.max_passes=" + n, "--gui.enabled=false", "--router.conduction_is_obstacle=true", *sys.argv[3:]], stdout=f, stderr=subprocess.STDOUT)
print(tag, *[re.sub(r"^.*?(Auto-routing|Optimi)", r"\1", l).strip() for l in open(log) if "completed in" in l or "stage completed" in l][-2:], ses.exists())
