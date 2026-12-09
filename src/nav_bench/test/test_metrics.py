import math

from nav_bench import metrics


def test_path_length():
    assert metrics.path_length([0, 3, 3], [0, 0, 4]) == 7
    assert metrics.path_length([1], [1]) == 0


def test_body_clearance_front_and_offset():
    # one return 1 m straight ahead of a lidar mounted 0.1 m behind centre
    c = metrics.body_clearance([1.0], 0.0, 0.1, -0.1, 0.0, 0.2)
    assert math.isclose(c, 0.7)
    # invalid ranges are ignored
    c = metrics.body_clearance([float("inf"), 0.0, float("nan"), 2.0], 0.0, 0.0, 0.0, 0.0, 0.2,
                               range_min=0.05, range_max=10)
    assert math.isclose(c, 1.8)


def test_rms_derivative():
    assert metrics.rms_derivative([0, 1, 2], [0, 1, 2]) == 1.0
    assert metrics.rms_derivative([0, 0, 1], [0, 5, 6]) == 1.0  # duplicate stamp skipped
    assert metrics.rms_derivative([0], [0]) == 0.0


def test_contact_events_hysteresis():
    assert metrics.contact_events([0.5, 0.01, 0.02, 0.5, 0.0, 0.5], 0.03) == 2
    assert metrics.contact_events([0.01, 0.035, 0.01], 0.03) == 1
