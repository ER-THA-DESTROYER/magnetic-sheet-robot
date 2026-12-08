"""Magnetic field of the actuation magnet (baseline: point dipole).

All quantities are SI: positions in m, dipole moment in A m^2, B in T,
gradient in T/m. Points may be a single (3,) vector or an (n, 3) array.

Baseline assumption: the 19.05 mm N52 cube is replaced by a point dipole at
its centre. This is the simplification allowed by the project spec; replacing
it with the exact cube field is a candidate graduate refinement (OUTLINE 5.1).
"""
import numpy as np

MU0 = 4e-7 * np.pi  # T m / A


def cube_moment(Br, side):
    """Dipole moment magnitude [A m^2] of a uniformly magnetized cube.

    m = M V with M = Br / mu0, so m = Br side^3 / mu0.
    """
    return Br * side**3 / MU0


def _relative(points, source):
    r = np.asarray(points, dtype=float)
    if source is not None:
        r = r - np.asarray(source, dtype=float)
    return r


def dipole_B(points, moment, source=None):
    """Flux density B [T] of a point dipole.

    B(r) = mu0 / (4 pi) * [3 (m . rhat) rhat - m] / |r|^3
    """
    r = _relative(points, source)
    m = np.asarray(moment, dtype=float)
    dist = np.linalg.norm(r, axis=-1, keepdims=True)
    rhat = r / dist
    m_dot_rhat = np.sum(rhat * m, axis=-1, keepdims=True)
    return MU0 / (4 * np.pi) * (3 * m_dot_rhat * rhat - m) / dist**3


def dipole_gradB(points, moment, source=None):
    """Gradient tensor G[..., i, j] = dB_i / dx_j [T/m] of a point dipole.

    G_ij = 3 mu0 / (4 pi r^4) *
           [m_i rhat_j + m_j rhat_i + (m . rhat) (delta_ij - 5 rhat_i rhat_j)]
    """
    r = _relative(points, source)
    m = np.asarray(moment, dtype=float)
    dist = np.linalg.norm(r, axis=-1)
    rhat = r / dist[..., None]
    m_dot_rhat = np.sum(rhat * m, axis=-1)
    m_b = np.broadcast_to(m, rhat.shape)
    m_rhat = m_b[..., :, None] * rhat[..., None, :]
    bracket = (
        m_rhat
        + np.swapaxes(m_rhat, -1, -2)
        + m_dot_rhat[..., None, None]
        * (np.eye(3) - 5 * rhat[..., :, None] * rhat[..., None, :])
    )
    return 3 * MU0 / (4 * np.pi) * bracket / dist[..., None, None] ** 4


# ---------------------------------------------------------------------------
# Planar field sources used by the sheet model.
#
# The sheet model lives in a vertical plane with coordinates (x, y), y up.
# A planar source returns B (n, 2) and gradB (n, 2, 2) at points (n, 2).
# ---------------------------------------------------------------------------
class UniformField:
    """Spatially uniform field (the Hu et al. coil setup; no gradient force)."""

    def __init__(self, Bx, By):
        self.vec = np.array([Bx, By], dtype=float)

    def B(self, points):
        return np.broadcast_to(self.vec, np.shape(points)).copy()

    def gradB(self, points):
        return np.zeros(np.shape(points)[:-1] + (2, 2))


class PlanarDipole:
    """Point dipole lying in the sheet's bending plane.

    position: (x, y) of the magnet centre [m]; moment: magnitude [A m^2];
    angle: direction of the moment in the plane [rad] from +x.
    Assumes the magnet centre and its moment are both in the bending plane,
    so the field in that plane has no out-of-plane component.
    """

    def __init__(self, position, moment, angle):
        self.position = np.array([position[0], position[1], 0.0], dtype=float)
        self.moment = moment * np.array([np.cos(angle), np.sin(angle), 0.0])

    def _lift(self, points):
        p = np.asarray(points, dtype=float)
        return np.concatenate([p, np.zeros(p.shape[:-1] + (1,))], axis=-1)

    def B(self, points):
        return dipole_B(self._lift(points), self.moment, self.position)[..., :2]

    def gradB(self, points):
        return dipole_gradB(self._lift(points), self.moment, self.position)[..., :2, :2]
