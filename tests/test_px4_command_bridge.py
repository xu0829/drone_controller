import unittest

from px4_command_bridge import (Px4CommandGate, command_confirmed,
                                select_position_target)


class Px4CommandGateTests(unittest.TestCase):
    def test_arm_requires_active_mission_and_offboard_mode(self):
        gate = Px4CommandGate()
        gate.update_mode("OFFBOARD")
        self.assertFalse(gate.arm_allowed())
        gate.set_mission_active(True)
        gate.set_mission_state("ARM_REQUEST")
        self.assertTrue(gate.arm_allowed())

    def test_prestream_state_cannot_arm_before_explicit_start(self):
        gate = Px4CommandGate()
        gate.update_mode("OFFBOARD")
        gate.set_mission_active(True)
        gate.set_mission_state("READY")
        self.assertFalse(gate.arm_allowed())

    def test_rejected_arm_ack_is_not_success(self):
        self.assertFalse(command_confirmed(2, 0, requested_arm=True))

    def test_accepted_ack_without_armed_heartbeat_is_not_success(self):
        self.assertFalse(command_confirmed(0, 0, requested_arm=True))

    def test_accepted_ack_and_armed_heartbeat_confirm_arm(self):
        self.assertTrue(command_confirmed(0, 1, requested_arm=True))

    def test_rc_disarm_latches_cancel_and_blocks_rearm(self):
        gate = Px4CommandGate()
        gate.update_mode("OFFBOARD")
        gate.set_mission_active(True)
        gate.update_armed(True)
        gate.update_armed(False)
        self.assertTrue(gate.cancelled)
        self.assertFalse(gate.arm_allowed())

    def test_exit_from_offboard_cancels_active_mission(self):
        gate = Px4CommandGate()
        gate.update_mode("OFFBOARD")
        gate.set_mission_active(True)
        gate.update_mode("POSCTL")
        self.assertTrue(gate.cancelled)
        self.assertFalse(gate.arm_allowed())

    def test_completed_mission_releases_target_ownership_without_latching_cancel(self):
        gate = Px4CommandGate()
        gate.mode = 'OFFBOARD'
        gate.set_mission_active(True)
        gate.set_mission_state('COMPLETE')
        gate.set_mission_active(False)
        self.assertFalse(gate.cancelled)
        self.assertFalse(gate.mission_active)

    def test_fresh_mission_target_has_priority(self):
        self.assertEqual(select_position_target(True, (1, 2, 3), 0.1,
                                                (4, 5, 6), 0.1), (1, 2, 3))

    def test_expired_mission_target_does_not_fall_back_to_manual(self):
        self.assertIsNone(select_position_target(True, (1, 2, 3), 1.0,
                                                 (4, 5, 6), 0.1))

    def test_manual_target_resumes_when_mission_does_not_own_output(self):
        self.assertEqual(select_position_target(False, (1, 2, 3), 1.0,
                                                (4, 5, 6), 0.1), (4, 5, 6))


if __name__ == "__main__":
    unittest.main()
