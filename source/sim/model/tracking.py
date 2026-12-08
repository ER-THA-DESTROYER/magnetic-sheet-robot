"""Track the sheet centerline in a side-view camera frame.

Pipeline: blur, Otsu threshold above the ground line, keep the largest dark
blob, skeletonize it, take the longest path through the skeleton, replace the
unreliable last half thickness at each end by a straight walk to the edge of
the blob, smooth, and resample at equal arc length.

Needs a calibration from the video: pixels per mm (from a ruler in frame) and
the pixel of the origin on the ground surface under the sheet.
Libraries: OpenCV (threshold, components), scikit-image (skeletonize).
"""
from collections import deque

import cv2
import numpy as np
from scipy.interpolate import splev, splprep
from skimage.morphology import skeletonize

_NEIGHBORS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def _farthest(start, pixels):
    """Breadth-first search over 8-connected skeleton pixels."""
    parent = {start: None}
    queue = deque([start])
    last = start
    while queue:
        last = queue.popleft()
        for dr, dc in _NEIGHBORS:
            nxt = (last[0] + dr, last[1] + dc)
            if nxt in pixels and nxt not in parent:
                parent[nxt] = last
                queue.append(nxt)
    return last, parent


def _longest_path(skeleton):
    pixels = set(zip(*np.nonzero(skeleton)))
    end_a, _ = _farthest(next(iter(pixels)), pixels)
    end_b, parent = _farthest(end_a, pixels)
    path = []
    node = end_b
    while node is not None:
        path.append(node)
        node = parent[node]
    return np.array(path, dtype=float)      # (row, col)


def track_centerline(gray, px_per_mm, origin_px, thickness_mm, n_points=41,
                     min_contrast=40.0):
    """Centerline of the sheet as (n_points, 2) mm, left end first.

    Returns None if no sheet-like dark object is found above the ground line.
    """
    ground_row = int(origin_px[1])
    roi = cv2.GaussianBlur(gray[:ground_row], (0, 0), 1.0)
    level, mask = cv2.threshold(roi, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    dark, bright = roi[mask > 0], roi[mask == 0]
    if dark.size == 0 or bright.size == 0 or bright.mean() - dark.mean() < min_contrast:
        return None

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count < 2:
        return None
    biggest = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    t_px = thickness_mm * px_per_mm
    if stats[biggest, cv2.CC_STAT_AREA] < 3 * t_px**2:   # shorter than 3 thicknesses
        return None

    blob = labels == biggest
    path = _longest_path(skeletonize(blob))
    if len(path) < 2 * t_px:
        return None

    # A skeleton is unreliable within half a thickness of a square-cut end, so
    # drop that part and instead walk straight on until leaving the blob.
    k = max(2, int(round(t_px / 2)))
    span = max(2, int(round(t_px)))
    path = path[k:-k]

    def walk_out(point, direction):
        direction = direction / np.linalg.norm(direction)
        end = point
        for step in np.arange(0.25, 4 * t_px, 0.25):
            r, c = point + step * direction
            ri, ci = int(round(r)), int(round(c))
            if not (0 <= ri < blob.shape[0] and 0 <= ci < blob.shape[1]) or not blob[ri, ci]:
                break
            end = point + step * direction
        return end

    path = np.vstack([walk_out(path[0], path[0] - path[span]), path,
                      walk_out(path[-1], path[-1] - path[-1 - span])])
    pts = np.column_stack([(path[:, 1] - origin_px[0]) / px_per_mm,
                           (origin_px[1] - path[:, 0]) / px_per_mm])

    # smooth pixel staircase (about half a pixel) and resample
    half_px = 0.5 / px_per_mm
    tck, _ = splprep(pts.T, s=len(pts) * half_px**2)
    dense = np.column_stack(splev(np.linspace(0, 1, 2000), tck))
    seg = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))])
    target = np.linspace(0.0, seg[-1], n_points)
    out = np.column_stack([np.interp(target, seg, dense[:, 0]),
                           np.interp(target, seg, dense[:, 1])])
    return out if out[0, 0] <= out[-1, 0] else out[::-1]
