"""Track the real robot's horizontal position in the home page video, for the title reveal (hero-title.js).

    python sim/tools/track_hero_robot.py [path/to/hero_real_with_sim.mp4]

Looks in the table-line band (y 240 to 350 of 720) for dark pixels that are not the magenta simulation,
takes the column with the most of them, then a running median (9 frames) and Gaussian smoothing
(sigma 4 frames). Prints the position as a fraction of the frame width every 0.1 s, as pasted into
hero-title.js. AI-assisted code.
"""
import json, subprocess, sys
import numpy as np

src = sys.argv[1] if len(sys.argv) > 1 else "media/hero_real_with_sim.mp4"
raw = subprocess.run(["ffmpeg", "-v", "error", "-i", src, "-vf", "crop=1280:110:0:240", "-f", "rawvideo",
                      "-pix_fmt", "rgb24", "-"], capture_output=True, check=True).stdout
a = np.frombuffer(raw, np.uint8).reshape(-1, 110, 1280, 3).astype(np.int16)
xs = []
for f in a:
    g = f.mean(2)
    mag = (f[..., 0] - f[..., 1] > 30) & (f[..., 2] - f[..., 1] > 30)
    dark = (g < np.median(g) - 45) & ~mag
    c = np.convolve(dark.sum(0), np.ones(25), "same")
    xs.append(float(np.argmax(c)) if c.max() > 15 else np.nan)
x = np.array(xs)
i = np.arange(len(x)); ok = ~np.isnan(x); x = np.interp(i, i[ok], x[ok])
p = np.pad(x, 4, mode="edge"); med = np.array([np.median(p[k:k + 9]) for k in range(len(x))])
k = np.exp(-0.5 * (np.arange(-12, 13) / 4) ** 2); k /= k.sum()
sm = np.convolve(np.pad(med, 12, mode="edge"), k, "valid")
print(json.dumps([round(v / 1280, 4) for v in sm[::3]], separators=(",", ":")))
