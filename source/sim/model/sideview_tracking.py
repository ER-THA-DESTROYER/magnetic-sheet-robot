"""Helpers for tracking the side-view videos of 8 December 2026 (hand-held phone,
ruler behind the table, no motor log): the square magnet holder's angle, the robot's
trace in a time-position map, and travel per magnet turn."""
import numpy as np


def angle_mod90(angles_deg, weights=None):
    """Weighted circular mean of directions that are only defined modulo 90 deg
    (the edges of a square). Returns a value in [0, 90)."""
    a = np.radians(np.asarray(angles_deg, float)) * 4.0
    w = np.ones_like(a) if weights is None else np.asarray(weights, float)
    return float(np.degrees(np.arctan2(np.sum(w * np.sin(a)), np.sum(w * np.cos(a)))) / 4.0 % 90.0)


def follow_trace(kymo, start, half=15, floor=0.0):
    """Follow one moving peak through a time-position map (rows = frames, columns = px).

    In each row the position is the intensity-weighted centroid within `half`
    columns of the previous position, so brighter clutter elsewhere is ignored.
    Rows whose peak in that window is not above `floor` give NaN and the search
    stays where it was.
    """
    kymo = np.asarray(kymo, float)
    cols = np.arange(kymo.shape[1])
    out = np.full(kymo.shape[0], np.nan)
    pos = float(start)
    for i, row in enumerate(kymo):
        lo, hi = max(0, int(round(pos)) - half), min(len(row), int(round(pos)) + half + 1)
        seg = np.clip(row[lo:hi], 0.0, None)
        if seg.size == 0 or seg.max() <= floor:
            continue
        seg = np.where(seg >= 0.5 * seg.max(), seg, 0.0)
        pos = float(np.sum(seg * cols[lo:hi]) / np.sum(seg))
        out[i] = pos
    return out


def travel_per_turn(turns, x):
    """Distance travelled per magnet turn: magnitude of the slope of x against turns."""
    ok = ~(np.isnan(turns) | np.isnan(x))
    return float(abs(np.polyfit(np.asarray(turns)[ok], np.asarray(x)[ok], 1)[0]))
