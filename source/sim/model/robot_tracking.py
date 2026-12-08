"""Helpers for tracking the sheet robot in the side-view video."""
import numpy as np


def consensus_shift(shifts, scores, mark_x, robot_x, min_score=0.6, clearance=150.0, tol=12.0):
    """Camera shift (dx, dy) from several plate marks, or None if fewer than two agree.

    Marks with a poor match score, or within `clearance` px of the robot (which
    can hide them), are dropped; the rest must agree with their median to `tol` px.
    """
    shifts = np.asarray(shifts, float)
    use = (np.asarray(scores) > min_score) & (np.abs(np.asarray(mark_x) - robot_x) > clearance)
    v = shifts[use]
    if len(v) < 2:
        return None
    good = v[np.abs(v - np.median(v, axis=0)).max(axis=1) < tol]
    return good.mean(axis=0) if len(good) >= 2 else None


def silhouette_metrics(mask, ground_row, contact_rows=4):
    """Measure the robot silhouette above the ground (mirror) row, in pixels.

    Rows at and below `ground_row` are the reflection and are ignored. Returns
    None if nothing is above the ground. x_contact is the mean column of the
    pixels in the last `contact_rows` rows above the ground (NaN if none).
    """
    top = np.asarray(mask, bool)[:max(0, int(ground_row))]
    ys, xs = np.nonzero(top)
    if len(xs) == 0:
        return None
    foot = xs[ys >= int(ground_row) - contact_rows]
    return {
        "area": int(len(xs)),
        "height": int(ground_row) - int(ys.min()),
        "width": int(xs.max() - xs.min() + 1),
        "x_centroid": float(xs.mean()),
        "y_centroid": float(ys.mean()),
        "x_left": float(xs.min()),
        "x_right": float(xs.max()),
        "x_contact": float(foot.mean()) if len(foot) else float("nan"),
    }
