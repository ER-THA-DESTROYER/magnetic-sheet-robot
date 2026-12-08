"""Track the sheet robot in the side-view video (run track_magnet.py first).

usage: track_robot.py VIDEO STEM [--raw PREFIX]

The robot is the dark blob on the plate; its mirror image in the plate is cut
off at the ground row. Camera shake is removed with four marks on the plate
(template matched), so positions are relative to the plate. Millimetres use the
px/mm of data/tracked/STEM_magnet.csv, which assumes the robot and the magnet
are at the same distance from the camera.

Writes data/tracked/STEM_robot.csv, docs/figures/STEM_robot_tracking.png and
docs/figures/STEM_robot_check.jpg. --raw caches the per-frame measurements and
image crops (PREFIX_rows.npy, PREFIX_crops.npy).
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model.robot_tracking import consensus_shift, silhouette_metrics  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
REGION = (1250, 2850, 880, 1180)                 # x0, x1, y0, y1 searched, full-resolution px
MARKS = [(2030, 2260, 1000, 1050), (2385, 2445, 1000, 1055), (1475, 1535, 1010, 1070), (2600, 2660, 1000, 1055)]
MARK_FRAME = 0                                   # frame the plate-mark templates are cut from
CROP_W, CROP_H = 240, 260
THRESH = 28                                      # darkness above local background (grey levels)


def _blackhat(gray):
    import cv2
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (71, 71))
    g = cv2.copyMakeBorder(cv2.GaussianBlur(gray, (0, 0), 1.2), 40, 40, 40, 40, cv2.BORDER_REPLICATE)
    return cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, k)[40:-40, 40:-40]


def _robot_mask(bh):
    """Largest dark blob plus anything stacked above or below it (its reflection)."""
    import cv2
    n, lab, st, cen = cv2.connectedComponentsWithStats((bh > THRESH).astype(np.uint8))
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, 4]))
    keep = [j for j in range(1, n) if abs(cen[j][0] - cen[k][0]) < 60 and st[j, 4] > 30]
    return np.isin(lab, keep)


def track_raw(video):
    import cv2
    x0, x1, y0, y1 = REGION
    cap = cv2.VideoCapture(str(video))
    templates, rows, crops, i = None, [], [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t_ms = cap.get(cv2.CAP_PROP_POS_MSEC)
        gray = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
        bh = _blackhat(gray)
        if i == MARK_FRAME:
            templates = [bh[b - y0:d - y0, a - x0:c - x0].copy() for a, c, b, d in MARKS]
        marks = [np.nan] * 12
        if templates is not None:
            marks = []
            for (a, c, b, d), tpl in zip(MARKS, templates):
                sx, sy = max(0, a - x0 - 110), max(0, b - y0 - 100)
                r = cv2.matchTemplate(bh[sy:d - y0 + 100, sx:c - x0 + 110], tpl, cv2.TM_CCOEFF_NORMED)
                _, score, _, (mx, my) = cv2.minMaxLoc(r)
                marks += [mx + sx - (a - x0), my + sy - (b - y0), score]
        mask = _robot_mask(bh)
        cx0 = cy0 = 0
        bx = np.nan
        if mask is not None:
            ys, xs = np.nonzero(mask)
            bx = xs.mean() + x0
            cx0 = int(np.clip(xs.mean() - CROP_W / 2, 0, gray.shape[1] - CROP_W))
            cy0 = int(np.clip(ys.mean() - CROP_H / 2, 0, gray.shape[0] - CROP_H))
        crops.append(gray[cy0:cy0 + CROP_H, cx0:cx0 + CROP_W].copy())
        rows.append([i, t_ms, bx, cx0 + x0, cy0 + y0, *marks])
        i += 1
    return np.array(rows, float), np.array(crops)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video"); ap.add_argument("stem"); ap.add_argument("--raw")
    args = ap.parse_args()
    if args.raw and Path(args.raw + "_rows.npy").exists():
        rows, crops = np.load(args.raw + "_rows.npy"), np.load(args.raw + "_crops.npy")
    else:
        rows, crops = track_raw(args.video)
        if args.raw:
            np.save(args.raw + "_rows.npy", rows); np.save(args.raw + "_crops.npy", crops)
    n = len(rows)
    t = rows[:, 1] / 1e3
    mag = np.genfromtxt(ROOT / "data" / "tracked" / f"{args.stem}_magnet.csv", delimiter=",", names=True)
    assert len(mag) == n, "magnet CSV and video have different frame counts"
    scale = abs(np.polyfit(mag["x_mm"], mag["x_px"], 1)[0])           # px/mm, full resolution

    # camera shift relative to the plate
    mark_x = np.array([(a + c) / 2 for a, c, _, _ in MARKS])
    shift = np.full((n, 2), np.nan)
    for i in range(n):
        m = rows[i, 5:17].reshape(4, 3)
        if not np.isnan(m).any() and not np.isnan(rows[i, 2]):
            s = consensus_shift(m[:, :2], m[:, 2], mark_x, rows[i, 2])
            if s is not None:
                shift[i] = s
    have = ~np.isnan(shift[:, 0])
    idx = np.arange(n)
    dx, dy = (np.interp(idx, idx[have], shift[have, k]) for k in (0, 1))

    # ground (mirror) row in the plate frame: the silhouette plus its reflection is symmetric about it
    masks, sym = [], np.full(n, np.nan)
    for i in range(n):
        mask = _robot_mask(_blackhat(crops[i]))
        masks.append(mask)
        if mask is None:
            continue
        r = np.nonzero(mask.any(axis=1))[0]
        best = (-1.0, np.nan)
        for ym in range(r[0] + 15, r[-1] - 10):
            h = min(min(ym - r[0], r[-1] - ym) + 6, ym, mask.shape[0] - ym)
            up, lo = mask[ym - h:ym][::-1], mask[ym:ym + h]
            iou = (up & lo).sum() / max(1, (up | lo).sum())
            if iou > best[0]:
                best = (iou, ym)
        sym[i] = best[1] + rows[i, 4] - dy[i]
    ground0 = float(np.nanmedian(sym))

    keys = ["x_centroid", "x_contact", "x_left", "x_right", "y_centroid", "height", "width", "area"]
    M = {k: np.full(n, np.nan) for k in keys}
    for i in range(n):
        if masks[i] is None:
            continue
        m = silhouette_metrics(masks[i], int(round(ground0 + dy[i] - rows[i, 4])))
        if m is None:
            continue
        for k in keys:
            M[k][i] = m[k]
        for k in ("x_centroid", "x_contact", "x_left", "x_right"):
            M[k][i] += rows[i, 3] - dx[i]                             # plate frame, full-res px
    found = ~np.isnan(M["x_centroid"])
    park = t < 20
    x0 = np.nanmedian(M["x_centroid"][park])
    to_mm = lambda px: (px - x0) / scale                              # noqa: E731
    magnet = (mag["x_px"] - dx) / scale
    magnet -= np.median(magnet[park])
    robot = to_mm(M["x_centroid"])

    out = ROOT / "data" / "tracked" / f"{args.stem}_robot.csv"
    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["frame", "t_video_s", "t_log_s", "x_mm", "x_contact_mm", "x_left_mm", "x_right_mm", "height_mm",
                    "width_mm", "area_mm2", "magnet_x_mm", "magnet_angle_deg", "robot_minus_magnet_mm",
                    "plate_dx_px", "plate_dy_px", "found"])
        f3 = lambda v: "" if np.isnan(v) else f"{v:.3f}"             # noqa: E731
        for i in range(n):
            w.writerow([i, f"{t[i]:.4f}", f"{mag['t_log_s'][i]:.4f}", f3(robot[i]), f3(to_mm(M["x_contact"][i])),
                        f3(to_mm(M["x_left"][i])), f3(to_mm(M["x_right"][i])), f3(M["height"][i] / scale),
                        f3(M["width"][i] / scale), f3(M["area"][i] / scale ** 2), f"{magnet[i]:.3f}",
                        f"{mag['angle_deg'][i]:.2f}", f3(robot[i] - magnet[i]), f"{dx[i]:.1f}", f"{dy[i]:.1f}", int(found[i])])

    lag = robot - magnet
    print(f"frames {n}, robot found in {found.sum()}, plate marks usable in {have.sum()}")
    print(f"scale {scale:.2f} px/mm (from the magnet fit); ground row {ground0:.0f} px in the plate frame "
          f"(symmetry estimate IQR {np.nanpercentile(sym, 25):.0f}..{np.nanpercentile(sym, 75):.0f})")
    print(f"parked noise: x {np.nanstd(robot[park]) * 1e3:.0f} um, height {np.nanstd(M['height'][park]) / scale * 1e3:.0f} um")
    print(f"robot travel {np.nanmin(robot):.2f} .. {np.nanmax(robot):.2f} mm ; magnet {magnet.min():.2f} .. {magnet.max():.2f} mm")
    print(f"robot minus magnet (0 at start): {np.nanmin(lag):.2f} .. {np.nanmax(lag):.2f} mm, end {np.nanmedian(lag[-200:]):.2f} mm")
    print(f"height {np.nanmin(M['height']) / scale:.2f} .. {np.nanmax(M['height']) / scale:.2f} mm (parked {np.nanmedian(M['height'][park]) / scale:.2f}); "
          f"width {np.nanmin(M['width']) / scale:.2f} .. {np.nanmax(M['width']) / scale:.2f} mm (parked {np.nanmedian(M['width'][park]) / scale:.2f})")
    print(f"camera shift range: dx {dx.min():.0f}..{dx.max():.0f} px, dy {dy.min():.0f}..{dy.max():.0f} px")
    print(f"wrote {out}")

    import cv2
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(9, 8.5), sharex=True)
    ax[0].plot(t, robot, color="#0e7490", lw=1.8, label="robot (silhouette centroid)")
    ax[0].plot(t, magnet, color="#c2410c", lw=1.2, ls="--", label="magnet (tracked)")
    ax[0].set_ylabel("x from start (mm)"); ax[0].legend(frameon=False)
    ax[0].set_title("Robot and magnet position from the side-view video (relative to the plate)")
    ax[1].plot(t, lag, color="#1b2430", lw=1); ax[1].axhline(0, color="#9aa5b4", lw=0.8)
    ax[1].set_ylabel("robot - magnet (mm)")
    ax[2].plot(t, M["height"] / scale, color="#0e7490", lw=1, label="height")
    ax[2].plot(t, M["width"] / scale, color="#7c3aed", lw=1, label="width")
    ax[2].set_ylabel("silhouette size (mm)"); ax[2].set_xlabel("video time (s)"); ax[2].legend(frameon=False, ncol=2)
    for a in ax:
        a.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(ROOT / "docs" / "figures" / f"{args.stem}_robot_tracking.png", dpi=150)

    tiles = []
    for T in np.linspace(1, t[-1] - 1, 18):
        i = int(np.searchsorted(t, T))
        im = cv2.cvtColor(crops[i], cv2.COLOR_GRAY2BGR)
        g = int(round(ground0 + dy[i] - rows[i, 4]))
        if masks[i] is not None:
            top = masks[i].copy(); top[max(0, g):] = False
            cs, _ = cv2.findContours(top.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            cv2.drawContours(im, cs, -1, (0, 140, 255), 1)
        cv2.line(im, (0, g), (im.shape[1], g), (255, 200, 0), 1)
        if found[i]:
            cv2.drawMarker(im, (int(M["x_centroid"][i] - rows[i, 3] + dx[i]), int(M["y_centroid"][i])), (0, 0, 255), cv2.MARKER_CROSS, 10, 1)
        cv2.putText(im, f"{t[i]:.1f}s", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (40, 40, 40), 1, cv2.LINE_AA)
        tiles.append(im)
    sheet = np.vstack([np.hstack(tiles[k:k + 6]) for k in (0, 6, 12)])
    cv2.imwrite(str(ROOT / "docs" / "figures" / f"{args.stem}_robot_check.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 88])
    print("wrote figures")


if __name__ == "__main__":
    main()
