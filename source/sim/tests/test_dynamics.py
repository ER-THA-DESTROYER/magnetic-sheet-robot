"""Dynamics of the rigid-link sheet: free flight, energy, a compass-needle
frequency, ground contact with friction, an obstacle wall, and agreement with
the statics solver once the motion has died out."""
import numpy as np
import pytest

from model import magnetization as mag
from model.dynamics import Terrain, simulate
from model.field import UniformField
from model.params import value
from model.rod import Sheet, solve_statics

L, G = value("L"), value("g")
NO_FIELD = UniformField(0.0, 0.0)


def make_sheet(N=12, phi=None, E=value("E")):
    return Sheet(L, value("w"), value("t"), E, value("rho"), value("M"),
                 phi or mag.harmonic(L, value("beta_R")), N)


def flat(sheet, x_mid=0.0, y=1e-3, angle=0.0):
    q = np.concatenate([[0.0, 0.0], np.full(sheet.N, angle)])
    q[0] = x_mid - 0.5 * sheet.L * np.cos(angle)
    q[1] = y - 0.5 * sheet.L * np.sin(angle)
    return q


def test_free_fall_follows_gravity_and_keeps_the_shape():
    sheet = make_sheet()
    q0 = flat(sheet, y=5e-3, angle=0.3)
    out = simulate(sheet, lambda t: NO_FIELD, q0, t_end=0.02, terrain=None)
    assert out.t[-1] == pytest.approx(0.02, rel=1e-6)
    assert out.centroid[-1, 1] - out.centroid[0, 1] == pytest.approx(-0.5 * G * 0.02**2, rel=1e-3)
    assert out.centroid[-1, 0] == pytest.approx(out.centroid[0, 0], abs=1e-9)
    assert np.allclose(out.q[-1, 2:], 0.3, atol=1e-6)


def test_energy_is_conserved_without_damping():
    sheet = make_sheet()
    q0 = flat(sheet, y=5e-3)
    out = simulate(sheet, lambda t: UniformField(0.0, 5e-3), q0, t_end=0.01, terrain=None,
                   joint_damping=0.0)
    swing = np.ptp(out.kinetic)
    assert swing > 0                                   # the field does set it moving
    assert np.ptp(out.kinetic + out.potential) < 0.03 * swing    # first-order scheme: shrinks with dt


def test_stiff_uniformly_magnetized_sheet_swings_like_a_compass_needle():
    # rigid bar, moment along its length, in a uniform field: omega^2 = 12 M B / (rho (L^2 + t^2))
    sheet = make_sheet(N=6, phi=mag.uniform(0.0), E=value("E") * 1e3)
    B = 2e-3
    out = simulate(sheet, lambda t: UniformField(B, 0.0), flat(sheet, angle=0.05), t_end=0.09,
                   terrain=None, g=0.0, joint_damping=0.0, record_dt=1e-5)
    angle = out.q[:, 2:].mean(axis=1)
    up = np.nonzero((angle[:-1] < 0) & (angle[1:] >= 0))[0]
    period = np.mean(np.diff(out.t[up]))
    omega = np.sqrt(12 * sheet.M * B / (sheet.rho * (L**2 + sheet.t**2)))
    assert period == pytest.approx(2 * np.pi / omega, rel=0.01)


def test_sliding_sheet_stops_in_the_coulomb_distance():
    sheet = make_sheet(E=value("E") * 100)
    mu, v0 = 0.4, 0.05
    q0 = flat(sheet, y=sheet.t / 2)
    v_init = np.zeros(sheet.N + 2)
    v_init[0] = v0
    out = simulate(sheet, lambda t: NO_FIELD, q0, v0=v_init, t_end=0.05, terrain=Terrain(mu=mu))
    travelled = out.centroid[-1, 0] - out.centroid[0, 0]
    assert travelled == pytest.approx(v0**2 / (2 * mu * G), rel=0.05)
    assert abs(out.v[-1, 0]) < 1e-3 * v0


def test_dropped_sheet_settles_on_the_ground():
    sheet = make_sheet()
    out = simulate(sheet, lambda t: NO_FIELD, flat(sheet, y=0.5e-3), t_end=0.08, terrain=Terrain())
    nodes_y = out.nodes(-1)[:, 1]
    assert np.allclose(nodes_y, sheet.t / 2, atol=0.03 * sheet.t)
    assert out.kinetic[-1] < 1e-6 * abs(out.potential[0] - out.potential[-1])


def test_wall_blocks_a_sliding_sheet():
    sheet = make_sheet(E=value("E") * 100)
    wall = (3e-3, 4e-3, 2e-3)                           # x_left, x_right, height
    v_init = np.zeros(sheet.N + 2)
    v_init[0] = 0.05
    out = simulate(sheet, lambda t: NO_FIELD, flat(sheet, y=sheet.t / 2), v0=v_init, t_end=0.05,
                   terrain=Terrain(mu=0.0, walls=[wall]))
    assert out.nodes(-1)[:, 0].max() < wall[0]
    assert out.max_penetration < 0.2 * sheet.t


def test_motion_dies_out_at_the_statics_solution():
    sheet = make_sheet()
    field = UniformField(0.0, 6e-3)
    K = value("ground_K")
    q0 = flat(sheet, y=sheet.t / 2)
    out = simulate(sheet, lambda t: field, q0, t_end=0.15, terrain=Terrain(mu=0.5, K=K),
                   joint_damping=2e-4)
    ref = solve_statics(sheet, field, q0=out.q[-1], ground_K=K,
                        hold_centroid_x=float(out.nodes(-1)[:, 0].mean()))
    assert np.abs(out.nodes(-1) - ref.nodes).max() < 0.01 * L


# ---------------------------------------------------------------- self-contact
from model.dynamics import self_crossings  # noqa: E402


def test_self_crossings_counts_crossing_segments():
    straight = np.column_stack([np.linspace(0, 1, 6), np.zeros(6)])
    loop = np.array([[0, 0], [2, 0], [2, 1], [1, 1], [1, -1], [0, -1.0]])   # crosses the first segment once
    assert self_crossings(straight) == 0
    assert self_crossings(loop) == 1


def jump_run(**kw):
    """The reference jump: 40 mT at -15 deg until at rest, then reversed."""
    sheet = make_sheet(N=16)

    def uni(B, deg):
        return UniformField(B * np.cos(np.radians(deg)), B * np.sin(np.radians(deg)))

    rest = simulate(sheet, lambda t: uni(40e-3 * min(1, t / 0.02), -15), flat(sheet, y=sheet.t / 2), t_end=0.06,
                    terrain=Terrain(), joint_damping=3e-4, record_dt=1e-3, **kw)
    return sheet, simulate(sheet, lambda t: uni(40e-3, 165), rest.q[-1], t_end=0.05, terrain=Terrain(),
                           record_dt=2e-4, **kw)


def test_jumping_sheet_does_not_pass_through_itself():
    sheet, out = jump_run()
    assert sum(self_crossings(out.nodes(i)) for i in range(len(out.t))) == 0
    assert out.min_self_distance > 0.7 * sheet.t


def test_without_self_contact_the_same_jump_does_cross_itself():
    sheet, out = jump_run(self_K=None)
    assert sum(self_crossings(out.nodes(i)) for i in range(len(out.t))) > 0
