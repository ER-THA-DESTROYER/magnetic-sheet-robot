"""Numerical checks for the rigid-link sheet model and its statics solver.

Covers OUTLINE section 3: cantilever vs Euler-Bernoulli, mesh convergence,
zero-field rest state, plus an energy-gradient check and the small-deflection
free-free solution of Hu et al. 2018 SI Eq. (S3.2).
"""
import numpy as np
import pytest

from model import magnetization as mag
from model.field import PlanarDipole, UniformField, dipole_B, dipole_gradB
from model.params import value
from model.rod import Sheet, energy_and_grad, node_positions, solve_statics


def make_sheet(phi, N=40):
    return Sheet(
        L=value("L"), w=value("w"), t=value("t"), E=value("E"),
        rho=value("rho"), M=value("M"), phi=phi, N=N,
    )


# ---------------------------------------------------------------- fields
def test_uniform_field_has_zero_gradient():
    f = UniformField(0.01, -0.02)
    pts = np.array([[0.0, 0.0], [1e-3, 2e-3]])
    assert f.B(pts) == pytest.approx(np.array([[0.01, -0.02]] * 2))
    assert np.all(f.gradB(pts) == 0.0)


def test_planar_dipole_is_the_in_plane_part_of_the_3d_dipole():
    f = PlanarDipole(position=(0.01, 0.05), moment=8.0, angle=0.7)
    pts = np.array([[0.0, 0.0], [2e-3, 1e-3]])
    m3 = 8.0 * np.array([np.cos(0.7), np.sin(0.7), 0.0])
    p3 = np.column_stack([pts, np.zeros(2)])
    B3 = dipole_B(p3, m3, (0.01, 0.05, 0.0))
    G3 = dipole_gradB(p3, m3, (0.01, 0.05, 0.0))
    assert f.B(pts) == pytest.approx(B3[:, :2], rel=1e-12)
    assert f.gradB(pts) == pytest.approx(G3[:, :2, :2], rel=1e-12)
    assert np.abs(B3[:, 2]).max() == 0.0  # no out-of-plane field in the plane


# ------------------------------------------------------------ kinematics
def test_straight_tilted_sheet_ends_one_length_away():
    sheet = make_sheet(mag.uniform(0.0), N=10)
    nodes = node_positions(sheet, 1e-3, 2e-3, np.full(10, 0.3))
    assert nodes.shape == (11, 2)
    assert nodes[0] == pytest.approx([1e-3, 2e-3])
    assert nodes[-1] == pytest.approx(
        [1e-3 + sheet.L * np.cos(0.3), 2e-3 + sheet.L * np.sin(0.3)]
    )


# -------------------------------------------------------- energy gradient
def test_energy_gradient_matches_finite_difference():
    sheet = make_sheet(mag.harmonic(value("L"), value("beta_R")), N=12)
    field = PlanarDipole(position=(2e-3, 0.03), moment=8.0, angle=-1.1)
    rng = np.random.default_rng(0)
    # start near the ground so some nodes penetrate and contact is exercised
    q = np.concatenate([[0.2e-3, 0.05e-3], 0.4 * rng.standard_normal(12)])
    kw = dict(g=9.81, ground_K=3000.0, clamp_angle=0.1)
    _, grad = energy_and_grad(sheet, q, field, **kw)
    # central differences in units where each variable is O(1)
    step = np.concatenate([[1e-9, 1e-9], np.full(12, 1e-6)])
    grad_fd = np.empty_like(q)
    for i in range(q.size):
        dq = np.zeros_like(q)
        dq[i] = step[i]
        up, _ = energy_and_grad(sheet, q + dq, field, **kw)
        dn, _ = energy_and_grad(sheet, q - dq, field, **kw)
        grad_fd[i] = (up - dn) / (2 * step[i])
    assert grad[:2] == pytest.approx(grad_fd[:2], rel=1e-5, abs=1e-12)
    assert grad[2:] == pytest.approx(grad_fd[2:], rel=1e-5, abs=1e-15)


# ------------------------------------------------- cantilever (analytic)
def test_small_deflection_cantilever_matches_euler_bernoulli():
    # Uniform axial magnetization, transverse uniform B: uniform body couple
    # q = M A B per unit length. Clamped-free Euler-Bernoulli beam:
    #   tip angle = q L^2 / (2 EI),  tip deflection = q L^3 / (3 EI).
    sheet = make_sheet(mag.uniform(0.0), N=80)
    tip_angle = 0.02
    B = tip_angle * 2 * sheet.EI / (sheet.M * sheet.A * sheet.L**2)
    res = solve_statics(sheet, UniformField(0.0, B), fix_base=True,
                        clamp_angle=0.0, g=0.0)
    assert res.converged
    q_couple = sheet.M * sheet.A * B
    assert res.theta[-1] == pytest.approx(tip_angle, rel=2e-3)
    assert res.nodes[-1, 1] == pytest.approx(
        q_couple * sheet.L**3 / (3 * sheet.EI), rel=2e-3
    )


# --------------------------------- free-free harmonic sheet (Hu SI S3.2)
@pytest.mark.parametrize("sign", [+1.0, -1.0])
def test_small_deflection_harmonic_sheet_matches_free_free_solution(sign):
    # With B = +/-B [cos beta_R, sin beta_R] the magnetic couple per volume
    # is -/+ m B sin(w s), w = 2 pi / L. Integrating EI theta'' = -tau A
    # with theta'(0) = theta'(L) = 0 gives the curvature
    #   theta'(s) = +/- c (1 - cos(w s)),   c = m A B / (EI w).
    L, beta = value("L"), value("beta_R")
    sheet = make_sheet(mag.harmonic(L, beta), N=80)
    w = 2 * np.pi / L
    c = 0.02 / L
    B = c * sheet.EI * w / (sheet.M * sheet.A)
    field = UniformField(sign * B * np.cos(beta), sign * B * np.sin(beta))
    res = solve_statics(sheet, field, fix_base=True, g=0.0)
    assert res.converged
    s_nodes = np.arange(1, sheet.N) * sheet.ds
    curvature = np.diff(res.theta) / sheet.ds
    expected = sign * c * (1 - np.cos(w * s_nodes))
    assert curvature == pytest.approx(expected, abs=0.02 * 2 * c)


# ------------------------------------------------------- mesh convergence
def test_large_deflection_tip_position_converges_with_refinement():
    def tip(N):
        sheet = make_sheet(mag.uniform(0.0), N=N)
        B = 3.0 * sheet.EI / (sheet.M * sheet.A * sheet.L**2)
        res = solve_statics(sheet, UniformField(0.0, B), fix_base=True,
                            clamp_angle=0.0, g=0.0)
        assert res.converged
        return res.nodes[-1]

    ref = tip(160)
    err = [np.linalg.norm(tip(N) - ref) / value("L") for N in (10, 20, 40, 80)]
    assert err[0] > err[1] > err[2] > err[3]
    assert err[3] < 1e-3
    assert err[0] / err[1] > 3.0  # close to second-order convergence


# ------------------------------------------------------------- zero field
def test_zero_field_sheet_rests_flat_on_the_ground():
    sheet = make_sheet(mag.harmonic(value("L"), value("beta_R")), N=20)
    K = value("ground_K")
    res = solve_statics(sheet, UniformField(0.0, 0.0), g=9.81, ground_K=K,
                        q0=np.concatenate([[0.0, sheet.t], np.zeros(20)]))
    assert res.converged
    assert np.abs(res.theta).max() < 1e-6
    # penalty contact: penetration = weight per length / K, same at every node
    rest_height = sheet.t / 2 - sheet.rho * sheet.A * 9.81 / K
    assert res.nodes[:, 1] == pytest.approx(rest_height, rel=1e-4)


# ------------------------------------- large deflection vs Hu et al. 2018
def test_c_shape_at_rolling_field_matches_hu_effective_circumference():
    # Hu et al. SI S5: at the rolling field (18.5 mT, B antiparallel to
    # [cos beta_R, sin beta_R]) the sheet curls into a 'C' whose best-fit
    # circle has a circumference about 10% larger than L.
    L, beta = value("L"), value("beta_R")
    sheet = make_sheet(mag.harmonic(L, beta), N=60)
    q = None
    for B in np.linspace(0.0, 18.5e-3, 11)[1:]:  # ramp the field (continuation)
        res = solve_statics(sheet, UniformField(-B * np.cos(beta), -B * np.sin(beta)),
                            q0=q, fix_base=True, g=0.0)
        q = np.concatenate([[res.x0, res.y0], res.theta])
    assert res.converged
    p = res.nodes
    sol = np.linalg.lstsq(np.column_stack([2 * p, np.ones(len(p))]),
                          (p**2).sum(axis=1), rcond=None)[0]
    radius = np.sqrt(sol[2] + sol[0] ** 2 + sol[1] ** 2)
    assert 2 * np.pi * radius / L == pytest.approx(1.10, abs=0.03)


# ------------------------------------------------------ stability report
@pytest.mark.parametrize("direction, expect_stable", [(+1.0, True), (-1.0, False)])
def test_solver_reports_whether_the_equilibrium_is_stable(direction, expect_stable):
    # Clamped straight sheet magnetized along +x. With B along +x it is a
    # stable equilibrium; with a strong B along -x it is still an equilibrium
    # (zero couple everywhere) but an unstable one (magnetic buckling).
    sheet = make_sheet(mag.uniform(0.0), N=20)
    B = 20.0 * sheet.EI / (sheet.M * sheet.A * sheet.L**2)
    res = solve_statics(sheet, UniformField(direction * B, 0.0), fix_base=True,
                        clamp_angle=0.0, g=0.0)
    assert res.converged
    assert np.abs(res.theta).max() < 1e-9   # stayed straight
    assert res.stable is expect_stable
