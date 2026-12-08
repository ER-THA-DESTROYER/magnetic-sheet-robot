"""Checks on the parameter table (provenance) and magnetization profiles."""
import numpy as np
import pytest

from model import magnetization as mag
from model.params import PARAMS, SOURCES, value


def test_every_parameter_has_a_unit_and_a_known_provenance_tag():
    for name, p in PARAMS.items():
        assert p.unit, name
        assert p.source in SOURCES, name


def test_literature_parameters_cite_a_reference():
    for name, p in PARAMS.items():
        if p.source == "literature":
            assert p.ref, name


def test_original_robot_values_match_hu_2018_si_table_s2():
    assert value("L") == pytest.approx(3.7e-3)
    assert value("w") == pytest.approx(1.5e-3)
    assert value("t") == pytest.approx(185e-6)
    assert value("E") == pytest.approx(8.45e4)
    assert value("rho") == pytest.approx(1860.0)
    assert value("M") == pytest.approx(62000.0)
    assert value("beta_R") == pytest.approx(np.deg2rad(45.0))


def test_harmonic_profile_rotates_once_along_the_length_from_beta_R():
    L, beta = 3.7e-3, np.deg2rad(45.0)
    phi = mag.harmonic(L, beta)
    assert phi(0.0) == pytest.approx(beta)
    assert phi(L) - phi(0.0) == pytest.approx(2 * np.pi)


def test_harmonic_profile_has_zero_net_moment_when_flat():
    L = 3.7e-3
    phi = mag.harmonic(L, np.deg2rad(45.0))
    s = (np.arange(400) + 0.5) * L / 400
    net = np.array([np.cos(phi(s)).sum(), np.sin(phi(s)).sum()]) / 400
    assert np.abs(net).max() < 1e-12


def test_uniform_profile_is_constant():
    phi = mag.uniform(0.3)
    assert phi(np.array([0.0, 1e-3, 2e-3])) == pytest.approx([0.3, 0.3, 0.3])


def test_piecewise_profile_switches_angle_at_the_breaks():
    phi = mag.piecewise(breaks=[1e-3, 2e-3], angles=[0.0, np.pi / 2, np.pi])
    assert phi(np.array([0.5e-3, 1.5e-3, 2.5e-3])) == pytest.approx([0.0, np.pi / 2, np.pi])


def test_size_factor_is_a_calibrated_parameter_that_leaves_the_design_size_alone():
    # the effective size factor used against the hardware recordings (model refinement, 2026-12-08)
    p = PARAMS["size_factor"]
    assert p.source == "calibrated" and p.value == 1.25 and p.ref
    assert value("L") == 3.7e-3 and value("w") == 1.5e-3 and value("t") == 185e-6
