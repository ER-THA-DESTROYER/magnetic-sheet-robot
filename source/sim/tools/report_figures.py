"""Report versions of Figures 2 to 4 with the text twice its printed size on the website figures.

    python sim/tools/report_figures.py

Writes docs/figures/fig2_field.png, fig3_refinement.png and fig4_jump.png. Reads data/compare/,
data/tracked/ and docs/figures/jump_study.json. Same data as the website figures
(media/20261210_field_vs_height.png, refinement_three_recordings.png and jump_study.png); only layout and text size change. Each figure is drawn at the width it is printed in
the report (6.5 in), so a font size here is the printed size. AI-assisted code.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/figures"
W = 6.5                                    # printed width [in]
# Printed text on the website figures, at their report widths: about 3.9 pt (Fig. 2), 4.0 pt
# (Fig. 3) and 4.7 pt (Fig. 4) for labels and ticks. Doubled:
FS = {"fig2": 7.8, "fig3": 8.0, "fig4": 9.5}


def style(fs):
    plt.rcParams.update({"font.size": fs, "axes.titlesize": fs, "axes.labelsize": fs,
                         "xtick.labelsize": fs, "ytick.labelsize": fs, "legend.fontsize": 0.9 * fs,
                         "figure.titlesize": 1.1 * fs, "lines.linewidth": 1.2, "lines.markersize": 4})


# ---- Figure 2: field above the magnet (data and cube model from web/source/sim/tools/sixheights_20261210)
Br, A = 1.45, 19.05 / 2


def bz_axis(z):
    ab = A * A
    f = lambda u: np.arctan(ab / (u * np.sqrt(2 * ab + u * u)))
    return Br / np.pi * (f(z - A) - f(z + A)) * 1000


def bx_side(z, n=200):
    s = (np.arange(n) + .5) / n * 2 * A - A
    Y, Z = np.meshgrid(s, s)
    dA = (2 * A / n) ** 2
    B = 0
    for xs, sg in ((A, 1), (-A, -1)):
        rx, ry, rz = 0 - xs, -Y, z - Z
        B += sg * np.sum(rx / (rx * rx + ry * ry + rz * rz) ** 1.5) * dA
    return Br / (4 * np.pi) * B * 1000


def dip(z):
    m = Br * (2 * A) ** 3 / (4 * np.pi)
    return 2 * m / z ** 3 * 1000, m / z ** 3 * 1000


def fig2():
    style(FS["fig2"])
    plt.rcParams.update({"axes.titlesize": 1.2 * FS["fig2"], "figure.titlesize": 1.2 * FS["fig2"]})
    h10 = np.array([21.3, 29.3, 37.3, 45.3, 53.3, 61.3])
    bz10 = np.array([149.5, 61.3, 30.2, 16.9, 10.4, 6.9])
    bx10 = np.array([89.0, 31.9, 15.3, 8.5, 5.3, 3.4])
    h8 = np.array([21.3, 29.3, 45.3, 61.3])
    bz8 = np.array([np.nan, 61.7, 17.6, 6.9])
    bx8 = np.array([77.1, 30.8, 8.8, 3.6])
    z = np.linspace(19, 66, 200)
    cz = np.array([bz_axis(v) for v in z])
    cx = np.array([abs(bx_side(v)) for v in z])
    dz = np.array([dip(v)[0] for v in z])
    dx = np.array([dip(v)[1] for v in z])
    fig, ax = plt.subplots(1, 2, figsize=(W, 3.1))
    for a, c, d, m8, m10, t in ((ax[0], cz, dz, bz8, bz10, "Pole pointing at the sensor (Bz)"),
                                (ax[1], cx, dx, bx8, bx10, "Pole sideways (Bx)")):
        a.semilogy(z, c, label="exact cube model")
        a.semilogy(z, d, "--", label="point dipole model")
        a.plot(h8, m8, "o", mfc="white", mec="k", ms=5, mew=1, label="Exp. 2, spinning in place")
        a.plot(h10, m10, "ko", ms=3.5, label="Exp. 3, during rolling runs")
        a.set_title(t)
        a.set_xlabel("magnet centre to sensor (mm)")
        a.grid(True, which="both", alpha=.3)
    ax[0].set_ylabel("field amplitude (mT)")
    ax[0].legend(loc="upper right")
    fig.suptitle("Field of the cube magnet above its centre\n(N52, Br = 1.45 T from the grade, nothing fitted)")
    fig.tight_layout()
    fig.savefig(OUT / "fig2_field.png", dpi=300)


# ---- Figure 3: video against model in the three recordings (data as sim/tools/plot_refinement.py)
RUNS = [("20261208_sideview-21mm_01", "21.3 mm (Exp. 2, clip 1)"),
        ("20261203_sideview-magnet_01", "29.3 mm (Exp. 1)"),
        ("20261208_sideview-45mm_01", "45.3 mm (Exp. 2, clip 2)")]


def fig3():
    style(FS["fig3"])
    fig, axes = plt.subplots(1, 3, figsize=(W, 3.0))
    for ax, (stem, title) in zip(axes, RUNS):
        runs = {s: json.load(open(ROOT / f"data/compare/{stem}_size{s}.json")) for s in ("1.00", "1.25")}
        trk = np.genfromtxt(ROOT / f"data/tracked/{stem}_robot.csv", delimiter=",", names=True)
        t0, t1 = runs["1.00"]["window_s"]
        keep = (trk["t_video_s"] >= t0) & (trk["t_video_s"] <= t1)
        h_vid, = ax.plot(trk["t_video_s"][keep], trk["x_mm"][keep], color="k", lw=1.1)
        hs, lines = [], []
        for s, st, name in (("1.00", ":", "article"), ("1.25", "--", "refined")):
            m = runs[s]["metrics"]
            h, = ax.plot(runs[s]["t"], runs[s]["x_sim_mm"], st, lw=1.3)
            hs.append(h)
            lines.append(f"{name} {m['travel_per_magnet_turn_sim_mm']:.2f}, RMS {m['rms_x_mm']:.2f}")
        vid = runs["1.00"]["metrics"]["travel_per_magnet_turn_video_mm"]
        ax.set_title(f"{title}\nvideo {vid:.2f} mm per turn")
        ax.text(0.03, 0.97, "\n".join(lines), transform=ax.transAxes, va="top", fontsize=0.8 * FS["fig3"],
                bbox=dict(fc="white", ec="0.8", lw=0.5, pad=2))
        ax.set_xlabel("video time (s)")
        lo, hi = ax.get_ylim()
        ax.set_ylim(lo, hi + 0.32 * (hi - lo))           # headroom for the numbers box
    axes[0].set_ylabel("robot x from start (mm)")
    fig.legend([h_vid] + hs, ["video (tracked robot)", "article model (published size)",
                              "refined model (size factor 1.25)"],
               loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle("SIMULATION against EXPERIMENT: robot position, model driven by the tracked magnet")
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(OUT / "fig3_refinement.png", dpi=300)


# ---- Figure 4: jump study (summary from docs/figures/jump_study.json, traversal rerun)
def fig4():
    sys.path.insert(0, str(ROOT / "sim/notebooks"))
    sys.path.insert(0, str(ROOT / "sim"))
    import study_jump as sj
    res = json.loads((ROOT / "docs/figures/jump_study.json").read_text())
    sheet, out, nodes = sj.traversal()
    style(FS["fig4"])
    fig = plt.figure(figsize=(W, 5.3))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 1])
    ax = fig.add_subplot(gs[0, 0])
    wall = sj.WALL
    ax.add_patch(plt.Rectangle((wall[0] * 1e3, 0), (wall[1] - wall[0]) * 1e3, wall[2] * 1e3, color="0.45"))
    ax.axhline(0, color="0.3", lw=1)
    stop = int(np.argmax(out.t > 0.15))
    picks = list(range(0, stop, 8))
    for k, i in enumerate(picks):
        ax.plot(nodes[i, :, 0] * 1e3, nodes[i, :, 1] * 1e3, color=plt.cm.viridis(k / len(picks)), lw=1.1)
    ax.plot(out.centroid[:stop, 0] * 1e3, out.centroid[:stop, 1] * 1e3, color="0.6", lw=0.7, ls="--")
    ax.set_aspect("equal")
    ax.set_xlim(-3, 22)
    ax.set_ylim(-1, 25)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    tr = res["traversal"]
    fig.suptitle(f"SIMULATION: jump from rest over a {wall[2] * 1e3:.0f} mm wall, uniform {sj.B_JUMP * 1e3:.0f} mT "
                 f"switched on at t = 0\n(shape every 4 ms, dark to light, peak clearance "
                 f"{tr['peak_clearance_mm']:.1f} mm)")
    wall_h = wall[2] * 1e3
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot([s["B_mT"] for s in res["strength"]], [s["peak_clearance_mm"] for s in res["strength"]], "o-")
    ax2.set_xlabel("field strength (mT)")
    ax2.set_ylabel("peak clearance (mm)")
    ax3 = fig.add_subplot(gs[1, 0])
    ax3.semilogx([max(s["T_ms"], 0.1) for s in res["reversal_time"]],
                 [s["peak_clearance_mm"] for s in res["reversal_time"]], "o-")
    ax3.set_xlabel("field rise time (ms; 0.1 = instant)")
    ax3.set_ylabel("peak clearance (mm)")
    ax4 = fig.add_subplot(gs[1, 1])
    for d in (30.0, 45.0):
        rows = [r for r in res["cube_magnet_below"] if r["distance_mm"] == d]
        ax4.semilogx([max(r["T_ms"], 0.1) for r in rows], [r["best_peak_clearance_mm"] for r in rows], "o-",
                     label=f"cube {d:.0f} mm below")
    ax4.set_xlabel("pole reversal time (ms; 0.1 = instant)")
    ax4.set_ylim(-0.6, 15)
    ax4.legend(loc="upper right")
    for a in (ax2, ax3, ax4):
        a.axhline(wall_h, color="0.45", ls=":")
    fig.tight_layout(h_pad=0.8, w_pad=1.5)
    fig.savefig(OUT / "fig4_jump.png", dpi=300)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    which = sys.argv[1:] or ["fig2", "fig3", "fig4"]
    for name in which:
        globals()[name]()
        print("wrote", name)
