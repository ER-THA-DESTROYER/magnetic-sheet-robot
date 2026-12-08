import numpy as np

from model.robot_tracking import consensus_shift, silhouette_metrics


def test_silhouette_metrics_measure_only_the_part_above_the_ground_row():
    mask = np.zeros((100, 80), bool)
    mask[30:60, 20:40] = True          # robot: rows 30..59, cols 20..39
    mask[60:85, 22:38] = True          # reflection below the ground row (60)
    m = silhouette_metrics(mask, ground_row=60)
    assert m["area"] == 30 * 20
    assert m["height"] == 30           # ground row minus top row
    assert m["width"] == 20
    assert np.isclose(m["x_centroid"], 29.5)
    assert np.isclose(m["x_left"], 20) and np.isclose(m["x_right"], 39)
    assert np.isclose(m["x_contact"], 29.5)


def test_silhouette_contact_uses_the_rows_touching_the_ground():
    mask = np.zeros((100, 80), bool)
    mask[30:56, 20:60] = True
    mask[56:60, 50:56] = True          # only a foot at cols 50..55 touches the ground
    assert np.isclose(silhouette_metrics(mask, ground_row=60)["x_contact"], 52.5)


def test_silhouette_metrics_empty_above_ground_gives_none():
    mask = np.zeros((50, 50), bool)
    mask[40:45, 10:20] = True
    assert silhouette_metrics(mask, ground_row=30) is None


def test_consensus_shift_ignores_bad_marks_and_marks_under_the_robot():
    shifts = np.array([[2.0, -50.0], [3.0, -51.0], [90.0, -97.0], [2.5, -50.5]])
    scores = np.array([0.8, 0.8, 0.35, 0.9])
    mark_x = np.array([100.0, 400.0, 700.0, 1000.0])
    out = consensus_shift(shifts, scores, mark_x, robot_x=1000.0)
    assert np.allclose(out, [2.5, -50.5])
    assert consensus_shift(shifts[:1], scores[:1], mark_x[:1], robot_x=1000.0) is None
