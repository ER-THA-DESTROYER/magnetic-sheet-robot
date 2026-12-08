"""Make a DUMMY side-view video for developing the tracking + comparison pipeline.

The video is rendered from the simulation itself, with material parameters
deliberately shifted from the nominal ones (so the comparison has a nonzero
error to find), plus blur, uneven lighting and noise. It is a placeholder for
the real experiment recording and is labelled as such in every frame.
It is NOT experimental data and must be replaced before submission.

Run from sim/:  python tools/make_dummy_video.py
Writes data/dummy/<stem>.mp4, <stem>_actuation.csv, <stem>_meta.json
"""
import csv
import json

import imageio.v2 as imageio
import numpy as np

from _common import ROOT, nominal_sheet, simulate_actuation
from model.params import value
from model.render import render_side_view

STEM = "20261127_dummy-poleup_01"
FPS = 15
PPM = 100.0                 # pixels per mm
SIZE = (640, 360)
ORIGIN = (320, 300)         # pixel of x = 0 on the ground surface
HIDDEN = {"E_scale": 1.20, "M_scale": 0.90}   # "true" sample differs from nominal

out = ROOT / "data" / "dummy"
out.mkdir(parents=True, exist_ok=True)

# actuation: magnet under the sheet, pole up, 100 mm -> 40 mm in 8 s, then hold 1 s
t = np.arange(0, 9.0 + 1e-9, 1 / FPS)
dist_mm = np.where(t < 8.0, 100.0 - 60.0 * t / 8.0, 40.0)
act = {"t": t, "magnet_x": np.zeros_like(t), "magnet_y": -dist_mm,
       "magnet_z": np.zeros_like(t), "magnet_angle": np.full_like(t, 90.0)}
with open(out / f"{STEM}_actuation.csv", "w", newline="") as fh:
    wr = csv.writer(fh)
    wr.writerow(act.keys())
    wr.writerows(zip(*[np.round(v, 4) for v in act.values()]))

shapes = simulate_actuation(nominal_sheet(N=60, **HIDDEN), act)
rng = np.random.default_rng(20261127)
t_mm = value("t") * 1e3
with imageio.get_writer(out / f"{STEM}.mp4", fps=FPS, codec="libx264",
                        pixelformat="yuv420p", quality=8, macro_block_size=8) as video:
    for shape in shapes:
        frame = render_side_view(shape, t_mm, PPM, SIZE, ORIGIN, decorations=True,
                                 caption="DUMMY VIDEO: synthetic placeholder, not an experiment",
                                 rng=rng)
        video.append_data(np.dstack([frame] * 3))

meta = {
    "what": "DUMMY synthetic placeholder video rendered from the simulation; not an experiment",
    "video": f"{STEM}.mp4", "actuation": f"{STEM}_actuation.csv",
    "fps": FPS, "px_per_mm": PPM, "origin_px": ORIGIN, "frame_size": SIZE,
    "sheet_thickness_mm": t_mm, "view": "side view, x = travel direction, y = up",
    "hidden_truth": HIDDEN,
}
(out / f"{STEM}_meta.json").write_text(json.dumps(meta, indent=2))
print(out / f"{STEM}.mp4", len(shapes), "frames")
