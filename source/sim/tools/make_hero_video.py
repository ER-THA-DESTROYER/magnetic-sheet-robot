"""Make the looping video at the top of the home page (media/hero_real_with_sim.mp4).

    python make_hero_video.py [--root REPO] [--t0 28.8] [--t1 70.8] [--speed 1] [--plain-first]

The 3 December 2026 side-view recording at real speed, cropped around the robot and
the magnet stage, with the simulated sheet
(data/hardware_sim.json, the refined model driven by the tracked magnet motion)
drawn on top in magenta, placed exactly as hardware.js draws it on the
Experiments page. Needs ffmpeg, numpy and Pillow.
"""
import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

CROP = (480, 280, 960, 540)      # x, y, w, h in the 1920 x 1080 frame
OUT_W, OUT_H = 1280, 720
SIM_RGB = (232, 121, 249)        # same magenta as the overlay on the Experiments page


def nearest(times, t):
    i = int(np.searchsorted(times, t))
    if i <= 0:
        return 0
    if i >= len(times):
        return len(times) - 1
    return i if times[i] - t < t - times[i - 1] else i - 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(Path(__file__).resolve().parents[3]))
    ap.add_argument("--t0", type=float, default=28.8)
    ap.add_argument("--t1", type=float, default=70.8)
    ap.add_argument("--speed", type=int, default=1, help="1 = real time")
    ap.add_argument("--plain-first", action="store_true", help="play the clip once without the overlay first")
    a = ap.parse_args()
    root = Path(a.root)
    trk = json.loads((root / "data/hardware_tracking.json").read_text())
    sim = json.loads((root / "data/hardware_sim.json").read_text())
    t_trk, t_sim = np.array(trk["t"]), np.array(sim["t"])
    x, y, w, h = CROP
    s = OUT_W / w
    src = root / "media/20261203_sideview-magnet_01.mp4"
    dec = subprocess.run(
        ["ffmpeg", "-v", "error", "-ss", str(a.t0), "-t", str(a.t1 - a.t0), "-i", str(src),
         "-vf", f"crop={w}:{h}:{x}:{y},framestep={a.speed},scale={OUT_W}:{OUT_H}",
         "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], check=True, capture_output=True).stdout
    frames = np.frombuffer(dec, np.uint8).reshape(-1, OUT_H, OUT_W, 3)
    dst = root / "media/hero_real_with_sim.mp4"
    enc = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{OUT_W}x{OUT_H}",
         "-r", "30", "-i", "-", "-an", "-c:v", "libx264", "-preset", "slow", "-crf", "28",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(dst)], stdin=subprocess.PIPE)
    poster = None
    passes = [False, True] if a.plain_first else [True]
    for overlay in passes:
        for k, f in enumerate(frames):
            img = Image.fromarray(f.copy())
            T = a.t0 + k * a.speed / 30.0
            i, j = nearest(t_trk, T), nearest(t_sim, T)
            if overlay and trk["plate_x0"][i] is not None:
                ppm = trk["px_per_mm"]
                pts = [((trk["plate_x0"][i] + xm * ppm - x) * s, (trk["ground"][i] - ym * ppm - y) * s)
                       for xm, ym in sim["nodes_mm"][j]]
                ImageDraw.Draw(img).line(pts, fill=SIM_RGB, width=6, joint="curve")
            if overlay and k == len(frames) // 2:
                poster = img
            enc.stdin.write(np.asarray(img).tobytes())
    enc.stdin.close()
    enc.wait()
    poster.save(root / "media/hero_poster.jpg", quality=82)
    print(dst, len(frames), "frames")


if __name__ == "__main__":
    main()
