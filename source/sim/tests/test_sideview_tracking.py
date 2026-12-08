"""Helpers for the 8 December side-view videos (hand-held camera, ruler in frame, no motor log)."""
import numpy as np

from model.sideview_tracking import angle_mod90, follow_trace, travel_per_turn


def test_angle_mod90_averages_across_the_wrap():
    # edges of a square seen at 88, 89, 1 and 2 deg (and their 90 deg repeats) average to 0, not 45
    a = np.array([88.0, 89.0, 1.0, 2.0, 178.0, 91.0])
    assert min(angle_mod90(a), 90 - angle_mod90(a)) < 0.6


def test_angle_mod90_uses_weights():
    a = np.array([10.0, 40.0])
    assert abs(angle_mod90(a, weights=[1.0, 0.0]) - 10.0) < 1e-9


def test_follow_trace_follows_a_moving_peak_and_ignores_a_brighter_static_one():
    n, cols = 50, 200
    kymo = np.zeros((n, cols))
    truth = 60 + 0.8 * np.arange(n)
    for i in range(n):
        kymo[i] += 50 * np.exp(-0.5 * ((np.arange(cols) - truth[i]) / 3.0) ** 2)
    kymo[:, 150] = 80.0                       # static clutter far from the start
    x = follow_trace(kymo, start=60, half=12)
    assert np.max(np.abs(x - truth)) < 0.5


def test_follow_trace_gives_nan_when_the_signal_is_lost():
    kymo = np.zeros((3, 50))
    kymo[0, 20] = 40.0
    x = follow_trace(kymo, start=20, half=5, floor=10.0)
    assert x[0] == 20 and np.isnan(x[1]) and np.isnan(x[2])


def test_travel_per_turn_is_the_slope_against_turns():
    turns = np.linspace(0, 3, 40)
    x = 2.0 + 4.5 * turns
    assert abs(travel_per_turn(turns, x) - 4.5) < 1e-9
    assert abs(travel_per_turn(-turns, x) - 4.5) < 1e-9        # reported as a positive distance
