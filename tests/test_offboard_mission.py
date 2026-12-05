import unittest
from offboard_mission_core import OffboardMission


class MissionTests(unittest.TestCase):
    def ready(self):
        m = OffboardMission(velocity_timeout=10.0)
        m.update_position((0, 0, 0), 0)
        m.update_velocity(0, 0)
        m.mode, m.armed, m.landed = 'OFFBOARD', False, True
        m.update_landed(True, 0)
        m.tick(0)
        m.update_position((0, 0, 0), 1.1)
        m.update_landed(True, 1.1)
        m.tick(1.1)
        self.assertEqual(m.state, 'READY')
        return m

    def test_start_requires_offboard_and_explicit_request(self):
        m = self.ready()
        m.mode = 'POSCTL'
        self.assertFalse(m.start(1.2)[0])
        self.assertEqual(m.state, 'READY')

    def test_start_climbs_one_meter_relative_to_takeoff_ned(self):
        m = self.ready()
        self.assertTrue(m.start(1.2)[0])
        self.assertEqual(m.takeoff, (0.0, 0.0, -1.0))
        m.command_result(True, 1.3)
        m.update_position((0, 0, -1), 1.4)
        target, _ = m.tick(1.4)
        self.assertEqual(target, (0.0, 0.0, -1.0))
        m.update_position((0, 0, -1), 1.9)
        m.tick(1.9)
        self.assertEqual(m.state, 'HOLD')

    def test_target_arrival_then_landed_causes_disarm(self):
        m = self.ready()
        m.start(1.2)
        m.command_result(True, 1.3)
        m.update_position((0, 0, -1), 1.4)
        m.tick(1.4)
        m.update_position((0, 0, -1), 1.9)
        m.tick(1.9)
        self.assertEqual(m.state, 'HOLD')
        m.update_goal((2, 3), 1.5)
        m.tick(1.9)
        self.assertEqual(m.state, 'GOTO_GOAL')
        m.update_position((2, 3, -1), 2.0)
        m.tick(2.0)
        m.update_position((2, 3, -1), 2.5)
        m.tick(2.5)
        self.assertEqual(m.state, 'DESCEND')
        m.update_position((2, 3, 0), 2.6)
        m.update_landed(True, 2.6)
        target, actions = m.tick(2.6)
        m.update_position((2, 3, 0), 3.1)
        m.update_landed(True, 3.1)
        target, actions = m.tick(3.1)
        self.assertEqual(m.state, 'DISARM')
        self.assertEqual(target, (2.0, 3.0, 0.0))
        _, actions = m.tick(3.15)
        self.assertIn('disarm', actions)
        m.command_result(True, 3.2)
        self.assertEqual(m.state, 'COMPLETE')

    def test_offboard_exit_cancels_without_position_override(self):
        m = self.ready()
        m.start(1.2)
        m.command_result(True, 1.3)
        m.mode = 'POSCTL'
        m.update_position((0, 0, 0), 1.4)
        target, actions = m.tick(1.4)
        self.assertIsNone(target)
        self.assertEqual(actions, [])
        self.assertEqual(m.state, 'CANCELLED')

    def test_localization_loss_stops_targets_and_requests_position_once(self):
        m = self.ready()
        m.start(1.2)
        m.command_result(True, 1.3)
        m.update_position((0, 0, 0), 2.0, localization_fresh=False)
        target, actions = m.tick(2.0)
        self.assertIsNone(target)
        self.assertEqual(actions, ['request_posctl'])
        self.assertEqual(m.state, 'FAULT')

    def test_prestream_never_arms(self):
        m = OffboardMission()
        m.update_position((1, 2, 3), 0)
        target, actions = m.tick(0)
        self.assertEqual(target, (1.0, 2.0, 3.0))
        self.assertEqual(actions, [])
        self.assertEqual(m.state, 'PRESTREAM_HOLD')

    def test_final_descent_keeps_positive_ned_velocity(self):
        m = self.ready()
        self.assertTrue(m.start(1.2)[0])
        m.command_result(True, 1.3)
        m.state = 'DESCEND'
        m.landing = (0.0, 0.0, 0.0)
        m.armed = True
        m.update_landed(False, 1.3)
        m.update_position((0, 0, -0.2), 1.4)
        m.tick(1.4)
        self.assertEqual(m.vertical_speed_target, 0.03)
        m.update_position((0, 0, 0.02), 1.5)
        m.tick(1.5)
        self.assertEqual(m.vertical_speed_target, 0.03)
        m.update_landed(True, 1.6)
        m.tick(1.6)
        self.assertEqual(m.vertical_speed_target, 0.0)

    def test_stale_localization_never_publishes_or_becomes_ready(self):
        m = OffboardMission()
        m.update_position((1, 2, 3), 100, localization_fresh=False)
        self.assertIsNone(m.tick(100)[0])  # localization has not been declared fresh
        m.update_position((1, 2, 3), 100.1, localization_fresh=True)
        self.assertEqual(m.tick(100.1)[0], (1.0, 2.0, 3.0))
        target, _ = m.tick(101.2)
        self.assertIsNone(target)
        self.assertEqual(m.state, 'PRESTREAM_HOLD')

    def test_stale_landed_state_cannot_start_or_disarm(self):
        m = self.ready()
        self.assertFalse(m.start(2.0)[0])

    def test_old_goal_is_cleared_at_start_and_goal_is_latched(self):
        m = self.ready()
        self.assertFalse(m.update_goal((1, 1), 1.15))
        m.start(1.2)
        m.command_result(True, 1.3)
        m.update_position((0, 0, -1), 1.4)
        m.tick(1.4)
        m.update_position((0, 0, -1), 1.9)
        m.tick(1.9)
        self.assertEqual(m.state, 'HOLD')
        self.assertTrue(m.update_goal((1, 1), 1.95))
        m.tick(1.95)
        self.assertEqual(m.state, 'GOTO_GOAL')
        m.update_position((0, 0, -1), 3.0)
        target, _ = m.tick(3.0)
        self.assertEqual(target, (1.0, 1.0, -1.0))

    def test_far_target_is_rejected_and_mission_keeps_holding(self):
        m = self.ready()
        m.start(1.2)
        m.command_result(True, 1.3)
        self.assertFalse(m.update_goal((6.0, 0.0), 1.4))
        self.assertIsNone(m.goal)
        self.assertEqual(m.state, 'TAKEOFF')


if __name__ == '__main__':
    unittest.main()
