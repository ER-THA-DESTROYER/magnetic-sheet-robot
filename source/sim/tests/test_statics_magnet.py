"""Statics of the sheet on the ground under the supplied cube magnet (dipole).

These cover the pieces needed for the static comparison cases: holding the
sheet's lateral position (stand-in for static friction), force diagnostics,
field ramping, and lift-off detection.
"""
import numpy as np
import pytest

from model import magnetization as mag
from model.field import PlanarDipole, UniformField, cube_moment
from model.params import value
from model.rod import Sheet, diagnose, ramp_statics, solve_statics

L, BETA, K, G = value("L"), value("beta_R"), value("ground_K"), value("g")
MOMENT = cube_moment(value("magnet_Br"), value("magnet_side"))
STEPS = np.linspace(0.0, 1.0, 11)[1:]


def make_sheet(N=40):
    return Sheet(L, value("w"), value("t"), value("E"), value("rho"),
                 value("M"), mag.harmonic(L, BETA), N)


def flat_start(sheet):
    """Flat on the ground, centred on x = 0."""
    return np.concatenate([[-sheet.L / 2, sheet.t / 2], np.zeros(sheet.N)])


def magnet(distance_below, angle_deg):
    """Magnet centre on the vertical line through x = 0 (negative = above)."""
    return lambda f: PlanarDipole((0.0, -distance_below), MOMENT * f,
                                  np.deg2rad(angle_deg))


def test_held_sheet_keeps_its_centroid_under_a_lateral_pull():
    # A horizontal-moment magnet below drags a frictionless sheet sideways by
    # many body lengths; holding the centroid stands in for static friction.
    sheet = make_sheet()
    field = magnet(0.04, 0.0)(1.0)
    res = solve_statics(sheet, field, q0=flat_start(sheet), g=G, ground_K=K,
                        hold_centroid_x=0.0)
    assert res.converged
    assert res.nodes[:, 0].mean() == pytest.approx(0.0, abs=1e-9)


def test_ramp_returns_one_resting_state_per_step_for_a_magnet_below():
    sheet = make_sheet()
    ramp = ramp_statics(sheet, magnet(0.05, 90.0), STEPS, q0=flat_start(sheet),
                        g=G, ground_K=K, hold_centroid_x=0.0)
    assert not ramp.lifted_off
    assert len(ramp.results) == len(STEPS)
    assert all(r.converged for r in ramp.results)


def test_ground_reaction_balances_weight_and_magnetic_pull():
    sheet = make_sheet()
    field_at = magnet(0.05, 90.0)
    ramp = ramp_statics(sheet, field_at, STEPS, q0=flat_start(sheet),
                        g=G, ground_K=K, hold_centroid_x=0.0)
    d = diagnose(sheet, ramp.results[-1], field_at(1.0), g=G, ground_K=K)
    assert d["weight"] == pytest.approx(sheet.rho * sheet.A * L * G)
    assert d["F_mag"][1] < 0.0  # a magnet below pulls the deformed sheet down
    assert d["reaction_y"] == pytest.approx(d["weight"] - d["F_mag"][1], rel=1e-4)
    assert d["n_contact"] > 0
    # friction needed to justify holding the sheet in place
    assert d["mu_required"] == pytest.approx(abs(d["F_mag"][0]) / d["reaction_y"])


def test_uniform_field_exerts_no_net_force():
    sheet = make_sheet()
    field = UniformField(0.0, 5e-3)
    res = solve_statics(sheet, field, q0=flat_start(sheet), g=G, ground_K=K,
                        hold_centroid_x=0.0)
    d = diagnose(sheet, res, field, g=G, ground_K=K)
    assert np.abs(d["F_mag"]).max() == 0.0
    assert d["mu_required"] == 0.0


def test_magnet_above_lifts_the_sheet_off_before_full_strength():
    # 40 mm above, pole axis vertical: the pull on the curled sheet exceeds its
    # weight, so there is no resting state at full magnet strength.
    sheet = make_sheet()
    ramp = ramp_statics(sheet, magnet(-0.04, 90.0), STEPS, q0=flat_start(sheet),
                        g=G, ground_K=K, hold_centroid_x=0.0)
    assert ramp.lifted_off
    assert len(ramp.results) < len(STEPS)       # only the resting states are kept
    assert ramp.liftoff_fraction < 1.0
