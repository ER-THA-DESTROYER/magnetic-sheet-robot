"""Track the actuation magnet in a side-view video and compare with the serial log.

usage: track_magnet.py VIDEO LOG STEM [--raw RAW.csv]

Carriage position: template match of the servo's left mounting ear (taken from
the first frame). Magnet angle: robust line fit to the green plate edge behind
the magnet holder; the plate is square, so the edge angle repeats every 90 deg
and is unwrapped in time. Millimetres come from fitting the pixel track to the
log's x_mm, so the scale is NOT independent of the log.

Writes data/tracked/STEM_magnet.csv and docs/figures/STEM_magnet_tracking.png.
--raw reuses (or creates) the per-frame pixel measurements, which take about a
minute to compute from a 4K video.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model.magnet_tracking import fit_time_offset, read_serial_log, unwrap_periodic  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = (480, 630, 665, 920)        # x0, x1, y0, y1 in the first frame, half-resolution px
RAW_COLS = ["frame", "t_ms", "car_x", "car_y", "score", "g_x", "g_y", "g_axis_deg", "g_n", "g_len"]


def _subpixel(a, k):
    if 0 < k < len(a) - 1:
        d = a[k - 1] - 2 * a[k] + a[k + 1]
        if d != 0:
            return k + 0.5 * (a[k - 1] - a[k + 1]) / d
    return float(k)


def _stripe(half, car_x, rng):
    """Green plate edge: mid point (px) and direction (deg, mod 180) or NaNs."""
    import cv2
    y0, y1 = 640, 1000
    x0, x1 = max(0, int(car_x) + 150), min(half.shape[1], int(car_x) + 780)
    roi = half[y0:y1, x0:x1].astype(np.int16)
    green = cv2.GaussianBlur((roi[..., 1] - np.maximum(roi[..., 0], roi[..., 2])).astype(np.float32), (0, 0), 1.5)
    ys, xs = np.nonzero(green > 4.0)
    if len(xs) <= 150:
        return np.nan, np.nan, np.nan, 0, np.nan
    pts = np.column_stack([xs, ys]).astype(float)
    best = None
    for _ in range(150):                                     # RANSAC line
        a, b = pts[rng.integers(len(pts), size=2)]
        d = b - a
        length = np.hypot(*d)
        if length < 25:
            continue
        inliers = np.abs((pts - a) @ (np.array([-d[1], d[0]]) / length)) < 4.0
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() <= 120:
        return np.nan, np.nan, np.nan, 0, np.nan
    q = pts[best]
    for _ in range(2):                                       # refine by principal axis
        mean = q.mean(axis=0)
        _, vec = np.linalg.eigh(np.cov((q - mean).T))
        q = pts[np.abs((pts - mean) @ vec[:, 0]) < 4.0]
    mean = q.mean(axis=0)
    _, vec = np.linalg.eigh(np.cov((q - mean).T))
    axis = vec[:, 1]
    lo, hi = np.percentile((q - mean) @ axis, [2, 98])
    mid = mean + axis * 0.5 * (lo + hi)
    return mid[0] + x0, mid[1] + y0, np.degrees(np.arctan2(-axis[1], axis[0])) % 180.0, len(q), hi - lo


def track_raw(video):
    import cv2
    cap = cv2.VideoCapture(str(video))
    x0, x1, y0, y1 = TEMPLATE
    rng = np.random.default_rng(0)
    template, rows, i = None, [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t_ms = cap.get(cv2.CAP_PROP_POS_MSEC)
        half = cv2.resize(frame, (1920, 1080), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(half, cv2.COLOR_BGR2GRAY)
        if template is None:
            template = gray[y0:y1, x0:x1].copy()
        top = y0 - 25
        r = cv2.matchTemplate(gray[top:y1 + 25, :], template, cv2.TM_CCOEFF_NORMED)
        _, score, _, (mx, my) = cv2.minMaxLoc(r)
        cx, cy = _subpixel(r[my, :], mx), _subpixel(r[:, mx], my) + top
        rows.append((i, t_ms, cx, cy, score, *_stripe(half, cx, rng)))
        i += 1
    return np.array(rows, float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video"); ap.add_argument("log"); ap.add_argument("stem"); ap.add_argument("--raw")
    args = ap.parse_args()
    if args.raw and Path(args.raw).exists():
        raw = np.genfromtxt(args.raw, delimiter=",", skip_header=1)
    else:
        raw = track_raw(args.video)
        if args.raw:
            np.savetxt(args.raw, raw, delimiter=",", header=",".join(RAW_COLS), comments="")
    t, car_x, car_y, score = raw[:, 1] / 1e3, raw[:, 2], raw[:, 3], raw[:, 4]
    found = ~np.isnan(raw[:, 7])
    log = read_serial_log(args.log)

    # fit on the log after its last re-zero only (x_mm jumps there), and insist on a long overlap
    keep = log["t"] > (log["resets"][-1] + 1.5 if log["resets"] else -1)
    lt, lx = log["t"][keep], log["x_mm"][keep]
    need = int(0.4 * len(t))
    fit = fit_time_offset(t, car_x, lt, lx, np.arange(-t[-1], lt[-1], 0.25), min_overlap=need)
    fit = fit_time_offset(t, car_x, lt, lx, np.arange(fit["offset"] - 0.5, fit["offset"] + 0.5, 0.01), min_overlap=need)
    scale, off = fit["scale"], fit["offset"]
    x_mm = (car_x - fit["intercept"]) / scale
    y_mm = -(car_y - np.median(car_y[t < 20])) / abs(scale)
    angle = unwrap_periodic(t, raw[:, 7], 90.0)
    angle = np.interp(t, t[found], angle[found])
    angle -= np.median(angle[:60])
    t_log = t + off
    in_log = (t_log >= log["t"][0]) & (t_log <= log["t"][-1])
    log_x = np.where(in_log, np.interp(t_log, log["t"], log["x_mm"]), np.nan)
    log_ang_full = np.concatenate([[0], np.cumsum(0.5 * (log["rpm"][1:] + log["rpm"][:-1]) * 6.0 * np.diff(log["t"]))])
    log_ang = np.interp(t_log, log["t"], log_ang_full)
    log_ang = np.where(in_log, log_ang - log_ang[0], np.nan)
    m = in_log
    ratio = np.polyfit(log_ang[m], angle[m], 1)[0]
    spinning = m & (np.abs(np.gradient(angle, t)) > 60)
    mm_per_rev = np.polyfit(angle[spinning] / 360.0, x_mm[spinning], 1)[0]
    log_mm_per_rev = np.polyfit(log_ang[spinning] / 360.0, log_x[spinning], 1)[0]
    still = t < 20

    out = ROOT / "data" / "tracked" / f"{args.stem}_magnet.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["frame", "t_video_s", "t_log_s", "x_px", "y_px", "x_mm", "y_mm", "angle_deg", "stripe_found",
                    "match_score", "log_x_mm", "log_angle_deg"])
        for i in range(len(t)):
            w.writerow([int(raw[i, 0]), f"{t[i]:.4f}", f"{t_log[i]:.4f}", f"{2 * car_x[i]:.2f}", f"{2 * car_y[i]:.2f}",
                        f"{x_mm[i]:.3f}", f"{y_mm[i]:.3f}", f"{angle[i]:.2f}", int(found[i]), f"{score[i]:.3f}",
                        "" if np.isnan(log_x[i]) else f"{log_x[i]:.3f}", "" if np.isnan(log_ang[i]) else f"{log_ang[i]:.1f}"])

    print(f"frames {len(t)}, stripe found in {found.sum()} ({100 * found.mean():.1f}%), min match score {score.min():.2f}")
    print(f"time: log_t = video_t + {off:.2f} s")
    print(f"scale (fit to log): {2 * abs(scale):.2f} px/mm at full resolution")
    print(f"x: rms difference from log {fit['rms'] / abs(scale):.3f} mm, max {np.nanmax(np.abs(x_mm - log_x)):.2f} mm")
    print(f"x noise while parked: {x_mm[still].std() * 1e3:.0f} um ; angle noise {angle[still].std():.2f} deg")
    print(f"x travel tracked {x_mm.min():.2f} .. {x_mm.max():.2f} mm ; log {np.nanmin(log_x):.2f} .. {np.nanmax(log_x):.2f} mm")
    print(f"angle: tracked / log-integrated = {ratio:.4f}  (2/pi = {2 / np.pi:.4f})")
    print(f"travel per magnet revolution: tracked {mm_per_rev:.3f} mm, log {log_mm_per_rev:.3f} mm")
    print(f"wrote {out}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(9, 8.5), sharex=True)
    ax[0].plot(t, x_mm, color="#0e7490", lw=1.8, label="tracked from video")
    ax[0].plot(t, log_x, color="#c2410c", lw=1.2, ls="--", label="serial log")
    ax[0].set_ylabel("magnet x (mm)"); ax[0].legend(frameon=False)
    ax[0].set_title(f"Magnet carriage: video tracking vs serial log (log time = video time + {off:.2f} s)")
    ax[1].plot(t, x_mm - log_x, color="#1b2430", lw=1)
    ax[1].axhline(0, color="#9aa5b4", lw=0.8)
    ax[1].set_ylabel("tracked - log (mm)")
    ax[2].plot(t, angle / 360, color="#0e7490", lw=1.8, label="tracked from video")
    ax[2].plot(t, log_ang / 360, color="#c2410c", lw=1.2, ls="--", label="log, spin_rpm integrated")
    ax[2].plot(t, log_ang / 360 * ratio, color="#6b7280", lw=1, ls=":", label=f"log x {ratio:.3f}")
    ax[2].set_ylabel("magnet rotation (rev)"); ax[2].set_xlabel("video time (s)"); ax[2].legend(frameon=False)
    for a in ax:
        a.grid(alpha=0.25)
    fig.tight_layout()
    figpath = ROOT / "docs" / "figures" / f"{args.stem}_magnet_tracking.png"
    fig.savefig(figpath, dpi=150)
    print(f"wrote {figpath}")


if __name__ == "__main__":
    main()
