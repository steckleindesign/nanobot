"""Microphone positions for the acoustic imaging array, and what that layout can resolve.

Run:  uv run --with numpy --with matplotlib python gen_array.py
Out:  array_layout.svg, beam_patterns.svg, mic_positions.csv, and a table on stdout.

Layout: sunflower (Fermat) spiral, equal area per microphone, with a clear centre for a camera.
An irregular layout like this has no repeating spacing, so it gives no full-strength ghost images
above the frequency where a square grid of the same pitch would.
Beam pattern: plain delay-and-sum, far field, steered straight ahead. Simulation only.
"""
import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

N = 64
R_OUT = 44.0        # outermost microphone radius, mm
R_IN = 9.0          # clear centre for a camera, mm
BOARD = 100.0       # board edge, mm (square)
C = 343.0e3         # speed of sound, mm/s
FREQS = [5e3, 10e3, 20e3, 40e3]
GOLDEN = np.pi * (3 - np.sqrt(5))


def positions():
    i = np.arange(N)
    r = np.sqrt(R_IN ** 2 + (R_OUT ** 2 - R_IN ** 2) * (i + 0.5) / N)
    th = i * GOLDEN
    return np.c_[r * np.cos(th), r * np.sin(th)]


def pattern(p, f, n=401):
    k = 2 * np.pi * f / C
    u = np.linspace(-1, 1, n)
    ux, uy = np.meshgrid(u, u)
    af = np.zeros_like(ux, dtype=complex)
    for x, y in p:
        af += np.exp(1j * k * (x * ux + y * uy))
    af = np.abs(af) / len(p)
    af[ux ** 2 + uy ** 2 > 1] = np.nan
    return u, ux, uy, af


if __name__ == "__main__":
    p = positions()
    d = np.sqrt(((p[:, None] - p[None]) ** 2).sum(-1)); d[d == 0] = 1e9
    print("microphones %d, aperture %.0f mm, nearest neighbours %.1f to %.1f mm" % (N, 2 * R_OUT, d.min(), d.min(1).max()))
    with open("mic_positions.csv", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["mic", "x_mm", "y_mm"])
        for i, (x, y) in enumerate(p): w.writerow([i, "%.3f" % x, "%.3f" % y])

    fig, ax = plt.subplots(figsize=(5, 5))
    ax.add_patch(plt.Rectangle((-BOARD / 2, -BOARD / 2), BOARD, BOARD, fill=False, ec="k"))
    ax.add_patch(plt.Circle((0, 0), R_IN - 2.5, fill=False, ec="tab:red", ls="--"))
    ax.text(0, 0, "camera", ha="center", va="center", fontsize=7, color="tab:red")
    ax.scatter(p[:, 0], p[:, 1], s=28, c="tab:blue")
    ax.set_aspect("equal"); ax.set_xlim(-60, 60); ax.set_ylim(-60, 60); ax.set_xlabel("mm"); ax.set_ylabel("mm")
    ax.set_title("64 microphones, %.0f mm across, on a %.0f mm board" % (2 * R_OUT, BOARD), fontsize=9)
    fig.savefig("array_layout.svg", bbox_inches="tight"); plt.close(fig)

    fig, axs = plt.subplots(1, len(FREQS), figsize=(13, 3.4))
    print("freq_kHz  wavelength_mm  beamwidth_deg  worst_ghost_dB")
    for ax, f in zip(axs, FREQS):
        u, ux, uy, af = pattern(p, f)
        rr = np.sqrt(ux ** 2 + uy ** 2)
        cut = af[len(u) // 2, len(u) // 2:]                    # along +x from the centre
        below = np.where(cut < 10 ** (-3 / 20))[0]
        bw = 2 * np.degrees(np.arcsin(u[len(u) // 2 + below[0]])) if len(below) else float("nan")
        u0 = 1.6 * (C / f) / (2 * R_OUT)                      # just outside the main lobe
        side = af[(rr > u0) & (rr <= 1)]
        msl = 20 * np.log10(np.nanmax(side)) if side.size else float("nan")
        print("%7.0f  %13.1f  %13.1f  %14.1f" % (f / 1e3, C / f, bw, msl))
        db = 20 * np.log10(np.maximum(af, 1e-3))
        im = ax.imshow(db, extent=(-90, 90, -90, 90), vmin=-25, vmax=0, cmap="viridis", origin="lower")
        ax.set_title("%.0f kHz: beam %.0f deg wide" % (f / 1e3, bw), fontsize=9)
        ax.set_xticks([]); ax.set_yticks([])
    fig.colorbar(im, ax=axs, shrink=0.8, label="dB below the true source")
    fig.savefig("beam_patterns.svg", bbox_inches="tight"); plt.close(fig)
