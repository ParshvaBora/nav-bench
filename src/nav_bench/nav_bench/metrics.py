"""Pure-Python metric helpers (no ROS imports) so they can be unit-tested."""
from __future__ import annotations

import math
from typing import Sequence

# TurtleBot3 Waffle body in base_link (x forward, y left), from nav2_minimal_tb3_sim's
# gz_waffle.sdf.xacro: the 0.265 m square base collision box is centred 0.064 m behind
# base_link, and the wheels stick out to |y| = 0.144 + 0.009 = 0.153 m.
# (x_min, x_max, y_min, y_max)
TB3_WAFFLE_BODY = (-0.1965, 0.0675, -0.153, 0.153)


def path_length(xs: Sequence[float], ys: Sequence[float]) -> float:
    return sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(xs)))


def rect_distance(px: float, py: float, rect: Sequence[float]) -> float:
    """Signed distance from a point to an axis-aligned rectangle (negative = inside)."""
    x0, x1, y0, y1 = rect
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    if dx == 0.0 and dy == 0.0:
        return -min(px - x0, x1 - px, py - y0, y1 - py)
    return math.hypot(dx, dy)


def body_clearance(ranges: Sequence[float], angle_min: float, angle_inc: float,
                   lidar_x: float, lidar_y: float, body: Sequence[float],
                   range_min: float = 0.0, range_max: float = float("inf")) -> float:
    """Smallest gap between any lidar return and the robot's body rectangle.

    Lidar points are moved from the lidar frame into base_link using the lidar's
    mounting offset (no rotation assumed), then measured against `body`
    (x_min, x_max, y_min, y_max in base_link).  Negative means a point inside the body.
    """
    best = float("inf")
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max) or math.isnan(r):
            continue
        a = angle_min + i * angle_inc
        best = min(best, rect_distance(lidar_x + r * math.cos(a), lidar_y + r * math.sin(a), body))
    return best


def walker_gap(rx: float, ry: float, ryaw: float, wx: float, wy: float, w_radius: float,
               body: Sequence[float]) -> float:
    """Ground-truth gap between the robot body (rectangle at pose rx, ry, ryaw) and a
    cylindrical walker of radius w_radius at (wx, wy). <= 0 means they touch."""
    c, s = math.cos(ryaw), math.sin(ryaw)
    dx, dy = wx - rx, wy - ry
    return rect_distance(c * dx + s * dy, -s * dx + c * dy, body) - w_radius


def rms_derivative(ts: Sequence[float], vs: Sequence[float]) -> float:
    """RMS of dv/dt for a sampled signal (e.g. commanded speed -> acceleration).

    Repeated or out-of-order timestamps are skipped.
    """
    acc = []
    for i in range(1, len(ts)):
        dt = ts[i] - ts[i - 1]
        if dt <= 1e-6:
            continue
        acc.append((vs[i] - vs[i - 1]) / dt)
    if not acc:
        return 0.0
    return math.sqrt(sum(a * a for a in acc) / len(acc))


def contact_events(clearances: Sequence[float], threshold: float) -> int:
    """Count separate episodes where clearance drops below threshold."""
    events, inside = 0, False
    for c in clearances:
        if c < threshold and not inside:
            events += 1
            inside = True
        elif c >= threshold + 0.02:  # small hysteresis
            inside = False
    return events
