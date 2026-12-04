"""Shared plausibility gates for VINS data used by position control."""
import math


def valid_vins_state(position, velocity, max_abs_position=50.0,
                     max_speed=10.0):
    """Reject non-finite, out-of-range, or physically implausible VINS states."""
    try:
        position = tuple(float(v) for v in position)
        velocity = tuple(float(v) for v in velocity)
    except (TypeError, ValueError):
        return False
    if len(position) != 3 or len(velocity) != 3:
        return False
    if not all(math.isfinite(v) for v in position + velocity):
        return False
    if max(abs(v) for v in position) > float(max_abs_position):
        return False
    return math.sqrt(sum(v * v for v in velocity)) <= float(max_speed)
