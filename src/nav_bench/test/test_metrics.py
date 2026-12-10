import math

from nav_bench import metrics


def test_path_length():
    assert metrics.path_length([0, 3, 3], [0, 0, 4]) == 7
    assert metrics.path_length([1], [1]) == 0


BOX = (-0.2, 0.1, -0.15, 0.15)   # body rectangle in base_link


def test_rect_distance_outside_inside_corner():
    assert math.isclose(metrics.rect_distance(0.6, 0.0, BOX), 0.5)     # in front
    assert math.isclose(metrics.rect_distance(0.0, -0.45, BOX), 0.3)   # to the side
    assert math.isclose(metrics.rect_distance(0.4, 0.55, BOX), 0.5)    # off a corner (3-4-5)
    assert math.isclose(metrics.rect_distance(0.05, 0.0, BOX), -0.05)  # inside, 5 cm from front


def test_body_clearance_uses_body_not_a_circle():
    # one return 1 m straight ahead of a lidar mounted 0.1 m behind base_link:
    # point at x = 0.9, front face at x = 0.1 -> 0.8 m gap
    c = metrics.body_clearance([1.0], 0.0, 0.1, -0.1, 0.0, BOX)
    assert math.isclose(c, 0.8)
    # straight to the left: point at y = 1.0, side at y = 0.15
    c = metrics.body_clearance([1.0], math.pi / 2, 0.1, 0.0, 0.0, BOX)
    assert math.isclose(c, 0.85)
    # invalid ranges are ignored
    c = metrics.body_clearance([float("inf"), 0.0, float("nan"), 2.0], 0.0, 0.0, 0.0, 0.0, BOX,
                               range_min=0.05, range_max=10)
    assert math.isclose(c, 1.9)


def test_waffle_body_is_smaller_than_the_old_022_circle_in_front():
    x0, x1, y0, y1 = metrics.TB3_WAFFLE_BODY
    assert x1 < 0.22 - 0.1      # front bumper is >10 cm inside the old circle
    assert -x0 < 0.22 and y1 < 0.22


def test_walker_gap_respects_robot_heading():
    # walker (r = 0.25) 0.6 m ahead of a robot facing +x: gap to the front face (x = 0.1)
    assert math.isclose(metrics.walker_gap(0, 0, 0.0, 0.6, 0.0, 0.25, BOX), 0.25)
    # same walker, robot turned to face +y: the walker is now beside it (side at 0.15)
    assert math.isclose(metrics.walker_gap(0, 0, math.pi / 2, 0.6, 0.0, 0.25, BOX), 0.2)
    # touching
    assert metrics.walker_gap(0, 0, 0.0, 0.3, 0.0, 0.25, BOX) < 0


def test_rms_derivative():
    assert metrics.rms_derivative([0, 1, 2], [0, 1, 2]) == 1.0
    assert metrics.rms_derivative([0, 0, 1], [0, 5, 6]) == 1.0  # duplicate stamp skipped
    assert metrics.rms_derivative([0], [0]) == 0.0


def test_contact_events_hysteresis():
    assert metrics.contact_events([0.5, 0.01, 0.02, 0.5, 0.0, 0.5], 0.03) == 2
    assert metrics.contact_events([0.01, 0.035, 0.01], 0.03) == 1
