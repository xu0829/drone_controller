"""Small, ROS-independent safety gate for PX4 command requests."""


def command_confirmed(ack_result: int, armed_state: int,
                     requested_arm: bool) -> bool:
    """Accept only a positive command ACK plus the matching armed state."""
    accepted = int(ack_result) == 0
    return accepted and bool(armed_state) is bool(requested_arm)


def select_position_target(mission_owns: bool, mission_target, mission_age: float,
                           manual_target, manual_age: float,
                           max_age: float = 0.5):
    """Choose a fresh setpoint; never fall back to manual while mission owns it."""
    if mission_owns:
        return mission_target if mission_target is not None and mission_age <= max_age else None
    return manual_target if manual_target is not None and manual_age <= max_age else None


class Px4CommandGate:
    """Prevent autonomous re-arming after mode exit or a pilot disarm."""

    def __init__(self):
        self.mode = "OTHER"
        self.armed = None
        self.mission_active = False
        self.mission_state = "IDLE"
        self.cancelled = False

    def update_mode(self, mode: str) -> None:
        previous = self.mode
        self.mode = str(mode)
        if (self.mission_active and previous == "OFFBOARD" and
                self.mode != "OFFBOARD"):
            self.cancel()

    def update_armed(self, armed: bool) -> None:
        previous = self.armed
        self.armed = bool(armed)
        if self.mission_active and previous is True and not self.armed:
            self.cancel()

    def set_mission_active(self, active: bool) -> None:
        if active and not self.cancelled:
            self.mission_active = True
        elif not active:
            self.mission_active = False

    def set_mission_state(self, state: str) -> None:
        self.mission_state = str(state)

    def cancel(self) -> None:
        self.cancelled = True
        self.mission_active = False

    def reset_on_ground(self, landed: bool, landed_fresh: bool,
                        heartbeat_fresh: bool) -> bool:
        if (self.mission_state not in ('IDLE', 'PRESTREAM_HOLD', 'READY') or
                self.mode != 'OFFBOARD' or self.armed is not False or
                landed is not True or not landed_fresh or
                not heartbeat_fresh):
            return False
        self.cancelled = False
        return True

    def arm_allowed(self) -> bool:
        return (self.mission_active and not self.cancelled and
                self.mode == "OFFBOARD" and
                self.mission_state == "ARM_REQUEST")
