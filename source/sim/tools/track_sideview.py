"""Track the robot and the magnet in the 8 December 2026 side-view videos.

    track_sideview.py VIDEO STEM --config NAME

These clips are hand-held, have a ruler standing behind the table and no motor
log, so they are tracked differently from the 3 December recording:

  * camera drift: every frame is lined up on the ruler by template matching;
  * robot: a strip along the table surface is taken from every lined-up frame,
    the median over time is the background, and the robot is the dark trace
    that moves through the resulting time-position map;
  * magnet position: template match on the servo body (it rides on the carriage);
    the constant offset to the holder centre comes from the holder's outline;
  * magnet angle: direction of the edges of the square green holder, known only
    modulo 90 deg, unwrapped in time;
  * scale: the ruler (behind the robot, so too few px per mm) and the 19.05 mm
    magnet face (in front of the robot, so too many) bracket the robot's plane;
    the mean of the two is used and half their difference is the uncertainty.

Writes data/tracked/STEM_robot.csv (same column names simulate_video.py reads;
positions in mm from the robot's first position) and docs/figures/STEM_tracking.png.
Outline height and width are not measured: the robot is about 15 px tall here.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model.magnet_tracking import unwrap_periodic  # noqa: E402
from model.sideview_tracking import angle_mod90, follow_trace  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
MAGNET_SIDE_MM = 19.05
# Boxes are (y0, y1, x0, x1) in the first frame, px. frames: usable range (the camera is moved after it).
CONFIGS = {
    "21mm": dict(ruler=(440, 500, 700, 1500), strip=(485, 550, 570, 1690), servo=(585, 705, 735, 815),
                 robot_start=1075, frames=(0, 566)),
    "45mm": dict(ruler=(470, 520, 700, 1500), strip=(505, 575, 580, 1750), servo=(815, 945, 785, 865),
                 robot_start=1085, frames=(0, 360)),
}


def match(gray, tpl, box, margin):
    import cv2
    y0, y1, x0, x1 = box
    ya, xa = max(0, y0 - margin), max(0, x0 - margin)
    win = gray[ya:min(gray.shape[0], y1 + margin), xa:min(gray.shape[1], x1 + margin)]
    r = cv2.matchTemplate(win, tpl, cv2.TM_CCOEFF_NORMED)
    _, score, _, loc = cv2.minMaxLoc(r)
    return loc[0] + xa - x0, loc[1] + ya - y0, score


def holder(frame, prev):
    """Green magnet holder: (bbox centre x, edge angle mod 90, dark-face side px) or NaNs."""
    import cv2
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, (40, 60, 80), (85, 255, 255))
    green = cv2.morphologyEx(green, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    cs, _ = cv2.findContours(green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cand = []
    for c in cs:
        if cv2.contourArea(c) < 15000:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if w > 330:                                   # the pinion is wider than the holder
            continue
        cand.append((x + w / 2, y + h / 2, c, (x, y, w, h)))
    if not cand:
        return np.nan, np.nan, np.nan
    cx, cy, c, (x, y, w, h) = min(cand, key=lambda k: k[1] if prev is None else abs(k[0] - prev))
    mask = np.zeros(green.shape, np.uint8)
    cv2.drawContours(mask, [c], -1, 255, -1)
    blur = cv2.GaussianBlur(mask, (0, 0), 2.0).astype(np.float32)
    gx, gy = cv2.Sobel(blur, cv2.CV_32F, 1, 0), cv2.Sobel(blur, cv2.CV_32F, 0, 1)
    mag = np.hypot(gx, gy)
    mag[-8:, :] = 0                                    # the frame edge cuts the holder in one clip
    sel = mag > 0.5 * mag.max()
    angle = angle_mod90(np.degrees(np.arctan2(-gy[sel], gx[sel])), mag[sel])   # y up
    dark = cv2.bitwise_and(mask, cv2.bitwise_not(green))        # the magnet face: inside the holder, not green
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    side = np.nan
    ds, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if ds:
        face = max(ds, key=cv2.contourArea)
        if y + h < frame.shape[0] - 4:
            (_, _), (rw, rh), _ = cv2.minAreaRect(face)
            if min(rw, rh) > 0 and max(rw, rh) / min(rw, rh) < 1.12:
                side = float(np.sqrt(rw * rh))
        elif min(angle, 90.0 - angle) < 2.0:           # holder cut by the frame edge: use the
            side = float(cv2.boundingRect(face)[2])    # face width while it is square to the camera
    return cx, angle, side


def ruler_px_per_mm(background):
    """Tick spacing of the ruler from the strongest period (5 to 12 px) in the strip's rows."""
    best = (0.0, np.nan)
    n = background.shape[1]
    freq = np.fft.rfftfreq(n)
    band = (freq > 1 / 12.0) & (freq < 1 / 5.0)
    for row in background:
        spec = np.abs(np.fft.rfft((row - row.mean()) * np.hanning(n)))
        k = np.argmax(np.where(band, spec, 0.0))
        if spec[k] > best[0]:
            # refine the peak with a parabola through its neighbours
            a, b, c = spec[k - 1], spec[k], spec[k + 1]
            best = (spec[k], 1.0 / ((k + 0.5 * (a - c) / (a - 2 * b + c)) / n))
    return best[1]


def main():
    import cv2
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ap = argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("stem")
    ap.add_argument("--config", required=True, choices=CONFIGS)
    args = ap.parse_args()
    cfg = CONFIGS[args.config]
    sy0, sy1, sx0, sx1 = cfg["strip"]

    cap = cv2.VideoCapture(args.video)
    fps = cap.get(cv2.CAP_PROP_FPS)
    tpl_r = tpl_s = None
    strips, rows, keep = [], [], {}
    prev = None
    i = -1
    while True:
        ok, frame = cap.read()
        i += 1
        if not ok or i >= cfg["frames"][1]:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if tpl_r is None:
            y0, y1, x0, x1 = cfg["ruler"]
            tpl_r = gray[y0:y1, x0:x1].copy()
            y0, y1, x0, x1 = cfg["servo"]
            tpl_s = gray[y0:y1, x0:x1].copy()
        dx, dy, score_r = match(gray, tpl_r, cfg["ruler"], 80)
        strips.append(gray[sy0 + dy:sy1 + dy, sx0 + dx:sx1 + dx].astype(np.float32))
        mx, _, score_s = match(gray, tpl_s, cfg["servo"], 220)
        hx, angle, side = holder(frame, prev)
        if not np.isnan(hx):
            prev = hx
        rows.append((dx, dy, score_r, mx, score_s, hx, angle, side))
        if i in (0, cfg["frames"][1] // 2, cfg["frames"][1] - 1):
            keep[i] = frame
    strips, rows = np.array(strips), np.array(rows)
    n = len(rows)
    t = np.arange(n) / fps
    dx, dy, mx, hx, edge, side = rows[:, 0], rows[:, 1], rows[:, 3], rows[:, 5], rows[:, 6], rows[:, 7]

    background = np.median(strips, axis=0)
    kymo = (background[None] - strips).max(axis=1)                 # robot is darker than the table
    kymo = cv2.GaussianBlur(kymo, (0, 0), sigmaX=1.5, sigmaY=0.01)
    trace = follow_trace(kymo, cfg["robot_start"] - sx0, half=14, floor=25.0)   # px in the ruler frame

    s_ruler = ruler_px_per_mm(background)
    s_face = float(np.nanmedian(side)) / MAGNET_SIDE_MM
    scale = 0.5 * (s_ruler + s_face)
    # magnet axis in the ruler frame: servo template plus the mean offset to the holder centre
    servo_x = cfg["servo"][2] + mx - dx
    offset = float(np.nanmedian(hx - dx - servo_x))
    magnet_px = servo_x + offset
    robot_px = trace + sx0
    x0 = robot_px[np.nonzero(~np.isnan(robot_px))[0][0]]
    angle = unwrap_periodic(t, edge, 90.0)
    angle -= angle[np.nonzero(~np.isnan(angle))[0][0]]

    out = ROOT / f"data/tracked/{args.stem}_robot.csv"
    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["frame", "t_video_s", "x_mm", "height_mm", "width_mm", "magnet_x_mm", "magnet_angle_deg",
                    "robot_minus_magnet_mm", "ruler_dx_px", "ruler_dy_px", "ruler_score", "servo_score", "found"])
        for k in range(n):
            xr, xm = (robot_px[k] - x0) / scale, (magnet_px[k] - x0) / scale
            w.writerow([k, f"{t[k]:.4f}", f"{xr:.3f}", "nan", "nan", f"{xm:.3f}", f"{angle[k]:.2f}",
                        f"{xr - xm:.3f}", int(dx[k]), int(dy[k]), f"{rows[k, 2]:.3f}", f"{rows[k, 4]:.3f}",
                        int(not np.isnan(robot_px[k]))])
    meta = {"stem": args.stem, "fps": fps, "frames": n, "px_per_mm_ruler": s_ruler, "px_per_mm_magnet_face": s_face,
            "px_per_mm_used": scale, "scale_uncertainty_fraction": abs(s_face - s_ruler) / 2 / scale,
            "robot_found_fraction": float(np.mean(~np.isnan(robot_px))),
            "holder_found_fraction": float(np.mean(~np.isnan(edge))),
            "magnet_turns_total": float(np.nanmax(angle) - np.nanmin(angle)) / 360.0,
            "ruler_score_min": float(rows[:, 2].min()), "servo_score_min": float(rows[:, 4].min())}
    (ROOT / f"data/tracked/{args.stem}_tracking.json").write_text(json.dumps(meta, indent=1))
    print(json.dumps(meta, indent=1))

    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(3, 2, (1, 2))
    ax.imshow(np.clip(kymo, 0, 80), aspect="auto", cmap="gray", extent=[sx0, sx1, t[-1], 0])
    ax.plot(robot_px, t, color="tab:orange", lw=0.8, label="robot (tracked)")
    ax.plot(magnet_px, t, color="tab:cyan", lw=0.8, label="magnet axis (tracked)")
    ax.set_xlabel("x in the ruler frame (px)")
    ax.set_ylabel("time (s)")
    ax.set_title(f"{args.stem}: time-position map along the table surface", fontsize=10)
    ax.legend(loc="lower right", fontsize=8)
    ax = fig.add_subplot(3, 2, 3)
    ax.plot(t, (robot_px - x0) / scale, label="robot")
    ax.plot(t, (magnet_px - x0) / scale, label="magnet axis")
    ax.set_ylabel("x from robot start (mm)")
    ax.set_xlabel("time (s)")
    ax.legend(fontsize=8)
    ax = fig.add_subplot(3, 2, 4)
    ax.plot(t, angle / 360.0)
    ax.set_ylabel("magnet turns (unwrapped)")
    ax.set_xlabel("time (s)")
    for j, (k, frame) in enumerate(sorted(keep.items())[:2]):
        ax = fig.add_subplot(3, 2, 5 + j)
        ax.imshow(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        if not np.isnan(robot_px[k]):
            ax.axvline(robot_px[k] + dx[k], color="tab:orange", lw=0.8)
        ax.axvline(magnet_px[k] + dx[k], color="tab:cyan", lw=0.8)
        ax.set_title(f"frame {k}", fontsize=9)
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(ROOT / f"docs/figures/{args.stem}_tracking.png", dpi=130)


if __name__ == "__main__":
    main()
