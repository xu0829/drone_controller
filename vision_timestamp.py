#!/usr/bin/env python3
"""Pure timestamp contracts shared by the vision uplink and its tests."""

import math


MIN_HOST_EPOCH_S = 1_000_000_000.0
MAX_HOST_EPOCH_S = 4_000_000_000.0


def host_stamp_usec(stamp_s: float) -> int:
    """Return a VINS host-epoch stamp in MAVLink microseconds."""
    if (not math.isfinite(stamp_s) or
            stamp_s < MIN_HOST_EPOCH_S or stamp_s > MAX_HOST_EPOCH_S):
        raise ValueError('stamp is not a host epoch timestamp')
    return int(round(stamp_s * 1e6))


def timesync_wire_ready(local_fit_ready: bool, px4_requests_seen: int,
                        min_px4_requests: int = 3) -> bool:
    """Return whether PX4 and the host have enough two-way sync evidence."""
    return (bool(local_fit_ready) and min_px4_requests > 0 and
            px4_requests_seen >= min_px4_requests)
