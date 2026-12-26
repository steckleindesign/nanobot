"""Connection diagram of the hybrid, rev F connector names."""
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt, pathlib
from matplotlib.patches import FancyBboxPatch
fig, ax = plt.subplots(figsize=(17, 10.4)); ax.set_xlim(0, 170); ax.set_ylim(0, 104); ax.axis("off")
A, B, C, G, R, N = "#e08a00", "#0088c8", "#b8007a", "#0a8a2a", "#b80000", "#444444"
def bx(x, y, w, h, t, fc="#ffffff", ec="#333333", fs=10.5, tc="black"): ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1", fc=fc, ec=ec, lw=1.6)); ax.text(x+w/2, y+h/2, t, ha="center", va="center", fontsize=fs, color=tc)
def ln(P, c, lw=3): ax.plot(*zip(*P), color=c, lw=lw, solid_capstyle="round", zorder=0)
bx(66, 16, 38, 74, "", "#e9f4ea", "#1f6b35"); ax.text(85, 53, "MAIN BOARD\nrev F", ha="center", va="center", fontsize=17, weight="bold", color="#1f6b35")
def leg(y, j, name, bus, col, side, claw=None):
    s = -1 if side == "L" else 1; X = lambda d, w: 85 + s*d - (w if s < 0 else 0)
    bx(X(11, 8), y, 8, 6, j, "white", col, 11); ln([(85+s*19, y+3), (85+s*23, y+3)], col); ln([(85+s*35, y+3), (85+s*39, y+3)], col); ln([(85+s*51, y+3), (85+s*56, y+3)], col)
    bx(X(23, 12), y, 12, 6, "hip X330", "#dbe4fb"); bx(X(39, 12), y, 12, 6, "knee X330", "#dbe4fb"); bx(X(56, 13), y, 13, 6, "ankle X330", "#dbe4fb")
    ax.text(85+s*46, y+8.2, f"{name}, bus {bus}", ha="center", fontsize=12, weight="bold", color=col)
    if claw: bx(X(11, 8), y-16, 8, 6, claw, "white", C, 11); ln([(85+s*19, y-13), (85+s*56, y-13)], C); bx(X(56, 13), y-16, 13, 6, "claw micro\nservo", "#f7dcef", fs=9.5)
leg(78, "J11", "Leg 1, front left", "A", A, "L", "J21"); leg(78, "J12", "Leg 2, front right", "A", A, "R", "J22")
leg(43, "J13", "Leg 3, rear left", "B", B, "L"); leg(43, "J14", "Leg 4, rear right", "B", B, "R")
bx(66, 21, 8, 6, "J31", "white", G, 11); ln([(66, 24), (52, 24)], G, 9); bx(34, 20, 18, 8, "Pi Zero 2 W", "#dff3e3"); ln([(34, 24), (22, 24)], "#b9ab6c", 7); bx(5, 20, 17, 8, "AI Camera", "#eeeeee")
ax.text(59, 26.2, "plugs on,\nno cable", ha="center", va="bottom", fontsize=9.5, color=G); ax.text(28, 26, "ribbon", ha="center", fontsize=9.5, color="#7a6e33")
for y, j, t, c in ((29, "J1", "XT30: 9 to 20 V in", R), (22, "J2", "USB-C: power in (20 V, 60 W charger)", N), (17, "J3", "USB-C: programming", N)): bx(96, y, 8, 4.4, j, "white", c, 10.5); ln([(104, y+2.2), (113, y+2.2)], c); ax.text(114.5, y+2.2, t, va="center", fontsize=11, color=c)
ax.text(4, 8.5, "Pins   J11-J14 (JST EH, 3 pins): 1 GND, 2 +5 V, 3 DATA     J21, J22 (2.54 mm, 3 pins): S signal, + 5 V, - GND, printed beside each pin     J31: 40-pin socket, the Pi sits on it face down", fontsize=10.3)
ax.text(4, 4.5, "Each leg is one chain of three plain cables: board -> hip -> knee -> ankle. Every X330 has two sockets, wired together inside.     Also on the board, not drawn: J23 nose tool, J24 / J25 lights, J41 / J42 distance sensors, J5 debug.", fontsize=10.3)
ax.text(85, 100, "Hybrid wiring: main board to every servo", ha="center", fontsize=16, weight="bold")
fig.savefig(pathlib.Path(__file__).resolve().parents[2] / "hybrid_xl330/wiring_diagram.png", dpi=95, bbox_inches="tight")
