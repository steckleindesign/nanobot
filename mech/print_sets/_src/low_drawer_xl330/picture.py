"""assembly.png for the low_drawer_xl330 print set: eight panels drawn by tools6.render and ld_elec.panels (each tool fitted and labelled, and every printed piece laid out)."""
import os
import tools6 as t6

def render(m, H, T, N, NT, spp):
    st, bk, t = N["st"], N["basket"], NT["torque"]
    t6.render(H, T, NT, os.path.join(m.OUT, "assembly.png"), "Low drawer, XL330 size: six tools, one main board, two Pi Zero 2 W, two AI Cameras",
              [f"Sitting on its belly {N['work']:.1f} mm with the cameras (deck {m.ZL1:.1f}), lowest crouch {N['cr']['h']:.1f}, standing {st['h']:.1f} mm; {N['size'][0]:.0f} x {N['size'][1]:.0f} mm standing. About {N['mass']:.0f} g without tools or battery, "
               f"{t['kg']*1000:.0f} g with both grippers (knee {100*t['knee']/t['stall_knee']:.0f} % of stall in a trot). Drawer {bk[3]} ml, {bk[4]} loose 2x4 bricks.",
               f"{N['pieces']} printed pieces from {len(m.PRINTED)} files, {N['grams']:.0f} g. Nose tools hang on the drawer's header bar (one M3); leg tools go on the front left ankle socket (tongue + one M3); only the door is self-changed. Pis, cameras and ribbons are on the lid. CAD only."],
              spp, m.lc, m.TMP, "ldx")
