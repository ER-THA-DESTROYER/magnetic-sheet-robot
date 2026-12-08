"""Checks for the video pipeline: render a known shape, track it, compare."""
import numpy as np
import pytest

from model.compare import resample, shape_errors
from model.render import render_side_view
from model.tracking import track_centerline

PPM = 100.0            # pixels per mm
SIZE = (640, 360)      # width, height in pixels
ORIGIN = (320, 300)    # pixel of x = 0 on the ground surface
T = 0.185              # sheet thickness [mm]


def arc(n=200):
    """A 3.7 mm long curve lying on the ground at the left and rising at the right."""
    s = np.linspace(0.0, 3.7, n)
    theta = 1.2 * (s / 3.7) ** 2            # tangent angle, 0 to 1.2 rad
    ds = np.gradient(s)
    x = -1.6 + np.cumsum(np.cos(theta) * ds)
    y = T / 2 + np.cumsum(np.sin(theta) * ds)
    return np.column_stack([x, y])


def rms_distance(a, b):
    """RMS distance from each point of a to the polyline b (dense)."""
    d = np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2).min(axis=1)
    return float(np.sqrt(np.mean(d**2)))


def test_tracker_recovers_a_rendered_shape_within_two_pixels():
    truth = arc()
    img = render_side_view(truth, T, PPM, SIZE, ORIGIN)
    pts = track_centerline(img, PPM, ORIGIN, T, n_points=41)
    assert pts.shape == (41, 2)
    assert rms_distance(pts, resample(truth, 2000)) < 0.02   # mm, = 2 px


def test_tracker_recovers_the_sheet_length():
    truth = arc()
    img = render_side_view(truth, T, PPM, SIZE, ORIGIN)
    pts = track_centerline(img, PPM, ORIGIN, T, n_points=41)
    length = np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()
    assert length == pytest.approx(3.7, rel=0.03)


def test_tracker_starts_from_the_left_end():
    img = render_side_view(arc(), T, PPM, SIZE, ORIGIN)
    pts = track_centerline(img, PPM, ORIGIN, T)
    assert pts[0, 0] < pts[-1, 0]


def test_tracker_ignores_noise_scale_bar_and_caption():
    truth = arc()
    img = render_side_view(truth, T, PPM, SIZE, ORIGIN, decorations=True,
                           caption="DUMMY", rng=np.random.default_rng(1))
    pts = track_centerline(img, PPM, ORIGIN, T, n_points=41)
    assert rms_distance(pts, resample(truth, 2000)) < 0.03


def test_tracker_returns_none_for_an_empty_frame():
    img = np.full((SIZE[1], SIZE[0]), 200, dtype=np.uint8)
    assert track_centerline(img, PPM, ORIGIN, T) is None


def test_resample_gives_equal_arc_length_spacing():
    pts = resample(arc(), 21)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    assert pts.shape == (21, 2)
    assert seg.std() < 1e-3 * seg.mean()


def test_identical_shapes_have_zero_error():
    a = resample(arc(), 41)
    e = shape_errors(a, a, L=3.7)
    assert e["rms_mm"] == pytest.approx(0.0, abs=1e-12)
    assert e["tip_mm"] == pytest.approx(0.0, abs=1e-12)
    assert e["tip_angle_deg"] == pytest.approx(0.0, abs=1e-9)


def test_a_rigid_shift_shows_up_as_that_much_error():
    a = resample(arc(), 41)
    e = shape_errors(a, a + np.array([0.0, 0.1]), L=3.7)
    assert e["rms_mm"] == pytest.approx(0.1)
    assert e["rms_pct_L"] == pytest.approx(100 * 0.1 / 3.7)
    assert e["tip_mm"] == pytest.approx(0.1)
    assert e["max_mm"] == pytest.approx(0.1)


def test_error_does_not_depend_on_which_end_was_tracked_first():
    a = resample(arc(), 41)
    b = a + np.array([0.02, -0.03])
    assert shape_errors(a, b[::-1], L=3.7)["rms_mm"] == pytest.approx(
        shape_errors(a, b, L=3.7)["rms_mm"])
