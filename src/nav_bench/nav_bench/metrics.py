"""Pure-Python metric helpers (no ROS imports) so they can be unit-tested."""
from __future__ import annotations

import math
from typing import Sequence


def path_length(xs: Sequence[float], ys: Sequence[float]) -> float:
    return sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(xs)))


def body_clearance(ranges: Sequence[float], angle_min: float, angle_inc: float,
                   lidar_x: float, lidar_y: float, robot_radius: float,
                   range_min: float = 0.0, range_max: float = float("inf")) -> float:
    """Smallest distance from any lidar return to a circular robot footprint.

    Lidar points are moved from the lidar frame into base_link using the
    lidar's mounting offset (no rotation assumed), then measured against a
    circle of robot_radius centred on base_link.  Negative means overlap.
    """
    best = float("inf")
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max) or math.isnan(r):
            continue
        a = angle_min + i * angle_inc
        px = lidar_x + r * math.cos(a)
        py = lidar_y + r * math.sin(a)
        best = min(best, math.hypot(px, py) - robot_radius)
    return best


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
