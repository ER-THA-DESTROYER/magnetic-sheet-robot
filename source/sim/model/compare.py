"""Quantitative comparison between a simulated and a tracked sheet shape.

Shapes are (n, 2) arrays of centerline points. Points are matched by
fraction of arc length, so both shapes are resampled to the same number of
equally spaced points first. Units follow the inputs (mm in the pipeline).
"""
import numpy as np


def resample(points, n):
    """n points equally spaced in arc length along a polyline."""
    p = np.asarray(points, dtype=float)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    target = np.linspace(0.0, s[-1], n)
    return np.column_stack([np.interp(target, s, p[:, 0]), np.interp(target, s, p[:, 1])])


def _end_angle(points, end):
    """Tangent direction [rad] at an end, pointing out of the sheet."""
    k = max(1, len(points) // 10)
    d = points[0] - points[k] if end == 0 else points[-1] - points[-1 - k]
    return np.arctan2(d[1], d[0])


def shape_errors(sim, exp, L):
    """Error metrics of a tracked shape (exp) against a simulated one (sim).

    rms_mm / max_mm: RMS and largest point-to-point distance along the body.
    rms_pct_L: RMS as a percentage of the sheet length L.
    tip_mm, tip_angle_deg: position and direction error at the tip, taken as
    the end of the simulated sheet that stands highest.
    The tracker cannot tell the two ends apart, so both orderings of exp are
    tried and the better match is reported.
    """
    sim = np.asarray(sim, dtype=float)
    best = None
    for candidate in (exp, np.asarray(exp)[::-1]):
        e = np.asarray(candidate, dtype=float)
        if len(e) != len(sim):
            e = resample(e, len(sim))
        dist = np.linalg.norm(sim - e, axis=1)
        rms = float(np.sqrt(np.mean(dist**2)))
        if best is None or rms < best[0]:
            best = (rms, dist, e)
    rms, dist, e = best
    tip = 0 if sim[0, 1] > sim[-1, 1] else -1
    dangle = _end_angle(e, tip) - _end_angle(sim, tip)
    dangle = (dangle + np.pi) % (2 * np.pi) - np.pi
    return {
        "rms_mm": rms,
        "rms_pct_L": 100.0 * rms / L,
        "max_mm": float(dist.max()),
        "tip_mm": float(dist[tip]),
        "tip_angle_deg": float(np.degrees(dangle)),
    }
