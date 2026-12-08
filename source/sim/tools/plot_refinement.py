"""Baseline against refined model on the three hardware recordings.

    plot_refinement.py

Reads data/compare/STEM_size1.00.json and STEM_size1.25.json (written by
simulate_video.py with --size-scale 1.0 and with the calibrated size factor) and
the tracked robot in data/tracked/. Writes docs/figures/refinement_three_recordings.png
and prints the table used on the website.
"""
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from _common import ROOT

RUNS = [("20261208_sideview-21mm_01", "21.3 mm below the table (8 December, clip 1)"),
        ("20261203_sideview-magnet_01", "29.3 mm (3 December)"),
        ("20261208_sideview-45mm_01", "45.3 mm (8 December, clip 2)")]


def main():
    fig, axes = plt.subplots(3, 1, figsize=(9, 10))
    for ax, (stem, title) in zip(axes, RUNS):
        runs = {s: json.load(open(ROOT / f"data/compare/{stem}_size{s}.json")) for s in ("1.00", "1.25")}
        trk = np.genfromtxt(ROOT / f"data/tracked/{stem}_robot.csv", delimiter=",", names=True)
        t0, t1 = runs["1.00"]["window_s"]
        keep = (trk["t_video_s"] >= t0) & (trk["t_video_s"] <= t1)
        ax.plot(trk["t_video_s"][keep], trk["x_mm"][keep], color="k", lw=1.6, label="video (tracked robot)")
        for s, style, name in (("1.00", ":", "baseline model (design size)"), ("1.25", "--", "refined model (size factor 1.25)")):
            r = runs[s]
            m = r["metrics"]
            ax.plot(r["t"], r["x_sim_mm"], style, lw=1.6,
                    label=f"{name}: {m['travel_per_magnet_turn_sim_mm']:.2f} mm per turn, RMS {m['rms_x_mm']:.2f} mm")
            print(f"{stem} size {s}: per turn {m['travel_per_magnet_turn_sim_mm']:.2f} "
                  f"(video {m['travel_per_magnet_turn_video_mm']:.2f}), RMS {m['rms_x_mm']:.2f} mm")
        ax.set_title(f"Magnet {title}; video {runs['1.00']['metrics']['travel_per_magnet_turn_video_mm']:.2f} mm per magnet turn",
                     fontsize=10)
        ax.set_ylabel("robot x from start (mm)")
        ax.legend(fontsize=8)
    axes[-1].set_xlabel("video time (s)")
    fig.suptitle("SIMULATION against EXPERIMENT: robot position, model driven by the tracked magnet", fontsize=11)
    fig.tight_layout()
    fig.savefig(ROOT / "docs/figures/refinement_three_recordings.png", dpi=140)


if __name__ == "__main__":
    main()
