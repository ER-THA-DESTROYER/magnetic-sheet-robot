"""Export the magnet and robot tracks of a hardware video for the website overlay.

    export_site_tracking.py STEM MAGNET_RAW.csv ROBOT_RAW_rows.npy OUT.json

Reads data/tracked/STEM_magnet.csv and STEM_robot.csv plus the raw caches written
by track_magnet.py (--raw) and track_robot.py (--raw). Pixel values in the output
are in the 1920 x 1080 frame of the web copy of the video (half of the 4K source).
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
GROUND_ROW = 1028.0          # mirror row in the plate frame, full-res px (from track_robot.py)
TEMPLATE_WH = (150, 255)     # servo-ear template size, half-res px (from track_magnet.py)
STEP = 2                     # keep every 2nd source frame (source 60 fps, web copy 30 fps)


def main():
    stem, mag_raw, rob_rows, out = sys.argv[1:5]
    mag = np.genfromtxt(ROOT / f"data/tracked/{stem}_magnet.csv", delimiter=",", names=True)
    rob = np.genfromtxt(ROOT / f"data/tracked/{stem}_robot.csv", delimiter=",", names=True)
    raw = np.genfromtxt(mag_raw, delimiter=",", names=True)
    rows = np.load(rob_rows)

    scale = abs(np.polyfit(mag["x_mm"], mag["x_px"], 1)[0])           # px/mm, full resolution
    # image x of the robot = plate-frame origin + x_mm * scale + camera shift
    ok = rob["found"] > 0
    origin = np.nanmedian(rows[ok, 2] - rob["x_mm"][ok] * scale - rob["plate_dx_px"][ok])
    img_x = lambda mm: (origin + mm * scale + rob["plate_dx_px"]) / 2  # noqa: E731
    ground = (GROUND_ROW + rob["plate_dy_px"]) / 2

    def col(a, nd):
        return [None if np.isnan(v) else round(float(v), nd) for v in a[::STEP]]

    data = {
        "stem": stem,
        "frame_px": [1920, 1080],
        "px_per_mm": round(scale / 2, 3),
        "template_wh": TEMPLATE_WH,
        "t": col(mag["t_video_s"], 3),
        "car_x": col(raw["car_x"], 1), "car_y": col(raw["car_y"], 1),
        "edge_x": col(raw["g_x"], 1), "edge_y": col(raw["g_y"], 1),
        "edge_deg": col(raw["g_axis_deg"], 1), "edge_len": col(raw["g_len"], 0),
        "magnet_x_mm": col(rob["magnet_x_mm"], 2),
        "magnet_angle_deg": col(mag["angle_deg"], 0),
        "log_x_mm": col(mag["log_x_mm"] - mag["log_x_mm"][0] + rob["magnet_x_mm"][0], 2),
        "robot_x_mm": col(rob["x_mm"], 2),
        "robot_height_mm": col(rob["height_mm"], 2),
        "robot_left": col(img_x(rob["x_left_mm"]), 1), "robot_right": col(img_x(rob["x_right_mm"]), 1),
        "plate_x0": col((origin + rob["plate_dx_px"]) / 2, 1),
        "robot_top": col(ground - rob["height_mm"] * scale / 2, 1), "ground": col(ground, 1),
    }
    Path(out).write_text(json.dumps(data, separators=(",", ":")))
    print(f"{out}: {len(data['t'])} samples, {Path(out).stat().st_size / 1e3:.0f} kB")


if __name__ == "__main__":
    main()
