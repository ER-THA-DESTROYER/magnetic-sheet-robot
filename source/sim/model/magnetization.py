"""Magnetization direction profiles phi(s).

phi(s) [rad] is the angle of the magnetization in the sheet's own (material)
frame at arc length s [m], measured from the local tangent of the flat sheet.
In a deformed sheet the magnetization points along phi(s) + theta(s).
Each factory returns a function of s that accepts scalars or arrays.
"""
import numpy as np


def harmonic(L, beta_R, turns=1.0):
    """Hu et al. 2018 Eq. (S3.1): phi = 2 pi turns s / L + beta_R."""
    return lambda s: 2 * np.pi * turns * np.asarray(s, dtype=float) / L + beta_R


def uniform(angle):
    return lambda s: np.full_like(np.asarray(s, dtype=float), angle)


def piecewise(breaks, angles):
    """Constant angle on each segment; len(angles) == len(breaks) + 1."""
    breaks = np.asarray(breaks, dtype=float)
    angles = np.asarray(angles, dtype=float)
    if angles.size != breaks.size + 1:
        raise ValueError("need one more angle than breaks")
    return lambda s: angles[np.searchsorted(breaks, np.asarray(s, dtype=float), side="right")]
