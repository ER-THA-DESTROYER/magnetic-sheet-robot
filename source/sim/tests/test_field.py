"""Numerical checks for the point-dipole field (OUTLINE section 3, field items)."""
import numpy as np
import pytest

from model.field import MU0, cube_moment, dipole_B, dipole_gradB

M_VEC = np.array([0.0, 0.0, 8.0])  # A m^2, along +z


def test_on_axis_field_matches_closed_form():
    z = 0.05
    B = dipole_B(np.array([0.0, 0.0, z]), M_VEC)
    expected = MU0 * 8.0 / (2 * np.pi * z**3)
    assert B == pytest.approx([0.0, 0.0, expected], rel=1e-12, abs=1e-18)


def test_equatorial_field_is_antiparallel_and_half_the_axial_value():
    r = 0.05
    B = dipole_B(np.array([r, 0.0, 0.0]), M_VEC)
    expected = -MU0 * 8.0 / (4 * np.pi * r**3)
    assert B == pytest.approx([0.0, 0.0, expected], rel=1e-12, abs=1e-18)


def test_field_is_relative_to_the_source_position():
    src = np.array([0.01, -0.02, 0.03])
    p = np.array([0.04, 0.01, 0.07])
    assert dipole_B(p, M_VEC, src) == pytest.approx(dipole_B(p - src, M_VEC), rel=1e-12)


def test_field_accepts_many_points_at_once():
    pts = np.array([[0.0, 0.0, 0.05], [0.05, 0.0, 0.0], [0.02, 0.03, 0.04]])
    B = dipole_B(pts, M_VEC)
    assert B.shape == (3, 3)
    for p, b in zip(pts, B):
        assert b == pytest.approx(dipole_B(p, M_VEC), rel=1e-12, abs=1e-18)


def test_gradient_matches_central_finite_difference():
    p = np.array([0.021, -0.013, 0.047])
    m = np.array([1.5, -2.0, 7.0])
    G = dipole_gradB(p, m)  # G[i, j] = dB_i / dx_j
    h = 1e-6
    G_fd = np.empty((3, 3))
    for j in range(3):
        dp = np.zeros(3)
        dp[j] = h
        G_fd[:, j] = (dipole_B(p + dp, m) - dipole_B(p - dp, m)) / (2 * h)
    assert G == pytest.approx(G_fd, rel=1e-6, abs=1e-9)


def test_gradient_is_traceless_and_symmetric_in_free_space():
    # div B = 0 gives zero trace; curl B = 0 (no currents) gives symmetry.
    G = dipole_gradB(np.array([0.021, -0.013, 0.047]), np.array([1.5, -2.0, 7.0]))
    scale = np.abs(G).max()
    assert abs(np.trace(G)) < 1e-12 * scale
    assert np.abs(G - G.T).max() < 1e-12 * scale


def test_cube_moment_is_remanence_times_volume_over_mu0():
    a = 19.05e-3
    assert cube_moment(1.45, a) == pytest.approx(1.45 * a**3 / MU0, rel=1e-12)
    assert 7.5 < cube_moment(1.45, a) < 8.5  # about 8 A m^2 for the supplied N52 cube
