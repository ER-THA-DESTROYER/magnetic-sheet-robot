"""Track the sheet centerline in every frame of a side-view video.

Usage (from sim/):  python tools/track_video.py ../data/dummy/<stem>_meta.json
The meta JSON gives the calibration: fps, px_per_mm, origin_px (pixel of
x = 0 on the ground surface) and sheet_thickness_mm.
Writes <stem>_tracked.csv next to it: frame, t, point, x_mm, y_mm.
"""
import csv
import json
import sys
from pathlib import Path

import imageio.v2 as imageio

from _common import ROOT  # noqa: F401  (sets up the import path)
from model.tracking import track_centerline

meta_path = Path(sys.argv[1]).resolve()
meta = json.loads(meta_path.read_text())
video = meta_path.parent / meta["video"]
out = meta_path.with_name(meta_path.name.replace("_meta.json", "_tracked.csv"))

missed = 0
with open(out, "w", newline="") as fh, imageio.get_reader(video) as reader:
    wr = csv.writer(fh)
    wr.writerow(["frame", "t", "point", "x_mm", "y_mm"])
    for i, frame in enumerate(reader):
        pts = track_centerline(frame[..., 0], meta["px_per_mm"], meta["origin_px"],
                               meta["sheet_thickness_mm"], n_points=41)
        if pts is None:
            missed += 1
            continue
        for j, (x, y) in enumerate(pts):
            wr.writerow([i, round(i / meta["fps"], 4), j, round(x, 4), round(y, 4)])
print(out, f"{i + 1} frames, {missed} not tracked")
