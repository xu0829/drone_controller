"""Helpers for decoding PX4 mode values from MAVLink HEARTBEAT."""

CUSTOM_MODE_ENABLED = 1
PX4_MAIN_MODE_POSCTL = 3
PX4_MAIN_MODE_OFFBOARD = 6


def decode_px4_mode(base_mode: int, custom_mode: int) -> str:
    """Return a stable PX4 main-mode name from a MAVLink heartbeat."""
    if not int(base_mode) & CUSTOM_MODE_ENABLED:
        return "OTHER"

    main_mode = (int(custom_mode) >> 16) & 0xFF
    if main_mode == PX4_MAIN_MODE_OFFBOARD:
        return "OFFBOARD"
    if main_mode == PX4_MAIN_MODE_POSCTL:
        return "POSCTL"
    return "OTHER"
