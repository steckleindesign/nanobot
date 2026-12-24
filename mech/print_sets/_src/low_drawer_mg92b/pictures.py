"""assembly.png of low_drawer_mg92b (called by low_drawer_mg92b.py): the robot sweeping, from above-front, and the parts laid out flat."""
import os, sys
import numpy as np

COL = dict(pan="#c9c5bc", lid="#d6d2c8", drawer="#93c572", peg="#f2c230", sweeper="#f0609a", coxa="#f39a2b", cap="#f39a2b", thigh="#2a9d8f", shin="#a183dc", shin_tool="#a183dc",
           foot="#1a1a1c", servo="#2b2d31", horn="#f2f2f0", scr="#8d9095", piv="#8d9095", board="#1d6a45", board2="#1d6a45", pillars="#b9a04a", lid_screws="#8d9095",
           brick_r="#cc140f", brick_y="#f2b80d", brick_b="#0f40bf")
def colour(n):
    for k in sorted(COL, key=len, reverse=True):
        if n.startswith(k): return COL[k]
    return "#888888"

def render(d, H, T, q, NT, spp):
    """Six panels drawn by tools6.render: each tool fitted and labelled, and one of each STEP file laid flat."""
    sys.path.insert(0, os.path.join(d.MECH, "leg_concept"))
    import leg_concept as lc
    import tools6 as t6
    st, cr, t = q["st"], q["cr"], NT["torque"]
    t6.render(H, T, NT, os.path.join(d.OUT, "assembly.png"), "low_drawer_mg92b with the six tools: basket, scoop, two grippers, two mops, duster",
              [f"Sits and sweeps at {d.ZTOP:.1f} mm, crouches at {cr['h']:.1f}, stands at {st['h']:.1f}. Drawer {q['basket']['ml']} ml, {q['basket']['bricks']} loose 2x4 bricks. About {q['m']:.0f} g without tools or battery, "
               f"{t['kg']*1000:.0f} g with both grippers (knee {100*t['knee']/t['stall_knee']:.0f} % of stall in a trot). {sum(k for _, k in d.PRINTED)} printed pieces from {len(d.PRINTED)} STEP files.",
               "Nose tools hang on the drawer's header bar (one M3); leg tools go on the front left shin socket (tongue + one M3); only the door is changed by the robot itself. CAD only, nothing printed."],
              spp, lc, d.TMP, "ldm")
