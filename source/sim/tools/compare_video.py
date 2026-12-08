"""Compare a tracked video with the simulation at the same actuation.

Usage (from sim/):  python tools/compare_video.py ../data/dummy/<stem>_meta.json
For every tracked frame the nominal-parameter model is solved at that frame's
magnet pose and the shape error is computed. Writes web/data/comparison.json
(used by the website) and docs/figures/comparison_<stem>.png.
"""
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from _common import ROOT, nominal_sheet, read_actuation, simulate_actuation
from model.compare import resample, shape_errors
from model.params import value

meta_path = Path(sys.argv[1]).resolve()
meta = json.loads(meta_path.read_text())
stem = meta_path.name.replace("_meta.json", "")
act = read_actuation(meta_path.parent / meta["actuation"])

tracked = {}
with open(meta_path.with_name(stem + "_tracked.csv"), newline="") as fh:
    for row in csv.DictReader(fh):
        tracked.setdefault(int(row["frame"]), []).append(
            (float(row["x_mm"]), float(row["y_mm"])))

L_mm = value("L") * 1e3
sim_shapes = simulate_actuation(nominal_sheet(N=40), act)
frames = []
for i, sim in enumerate(sim_shapes):
    if sim is None or i not in tracked:
        continue
    exp = np.array(tracked[i])
    sim41 = resample(sim, len(exp))
    err = shape_errors(sim41, exp, L=L_mm)
    frames.append({"frame": i, "t": float(act["t"][i]),
                   "distance_mm": float(np.hypot(act["magnet_x"][i], act["magnet_y"][i])),
                   "exp": np.round(exp, 4).tolist(), "sim": np.round(sim41, 4).tolist(),
                   **{k: round(v, 5) for k, v in err.items()}})

# three reported conditions: magnet 60, 50 and 40 mm from the sheet
conditions = []
for d in (60.0, 50.0, 40.0):
    f = min(frames, key=lambda fr: abs(fr["distance_mm"] - d))
    conditions.append({k: f[k] for k in ("frame", "t", "distance_mm", "rms_mm",
                                         "rms_pct_L", "max_mm", "tip_mm", "tip_angle_deg")})

is_dummy = "hidden_truth" in meta
out = {
    "source": meta["what"] if is_dummy else stem,
    "is_dummy": is_dummy, "video": meta["video"], "fps": meta["fps"],
    "px_per_mm": meta["px_per_mm"], "origin_px": meta["origin_px"],
    "frame_size": meta["frame_size"], "L_mm": L_mm,
    "t_mm": meta["sheet_thickness_mm"],
    "model": "nominal Hu et al. 2018 parameters, point-dipole magnet, N = 40 links",
    "conditions": conditions, "frames": frames,
}
(ROOT / "web" / "data").mkdir(parents=True, exist_ok=True)
(ROOT / "web" / "data" / "comparison.json").write_text(json.dumps(out))

fig, axes = plt.subplots(1, 4, figsize=(14, 3.6))
for ax, cond in zip(axes, conditions):
    f = next(fr for fr in frames if fr["frame"] == cond["frame"])
    e, s = np.array(f["exp"]), np.array(f["sim"])
    ax.plot(e[:, 0], e[:, 1], "k-", lw=3, label="tracked from video")
    ax.plot(s[:, 0], s[:, 1], "C1--", lw=2, label="simulation")
    ax.axhline(0, color="0.6", lw=1)
    ax.set_aspect("equal")
    ax.set_title(f"magnet at {cond['distance_mm']:.0f} mm\nRMS {cond['rms_mm']:.3f} mm "
                 f"({cond['rms_pct_L']:.1f}% L), tip {cond['tip_mm']:.3f} mm", fontsize=9)
    ax.set_xlabel("x [mm]")
axes[0].set_ylabel("height [mm]")
axes[0].legend(fontsize=7)
axes[3].plot([f["distance_mm"] for f in frames], [f["rms_pct_L"] for f in frames], "C0")
axes[3].set_xlabel("magnet distance [mm]")
axes[3].set_ylabel("RMS shape error [% of L]")
axes[3].invert_xaxis()
label = "DUMMY VIDEO (synthetic placeholder, not an experiment)" if is_dummy else stem
fig.suptitle(f"Simulation vs tracked video: {label}", fontsize=10)
fig.tight_layout()
fig.savefig(ROOT / "docs" / "figures" / f"comparison_{stem}.png", dpi=150)
for c in conditions:
    print(c)
