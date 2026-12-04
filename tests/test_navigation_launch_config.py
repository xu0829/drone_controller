import pathlib
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


class NavigationLaunchConfigTests(unittest.TestCase):
    def test_navigation_starts_mission_as_standby_and_enables_setpoint_stream(self):
        script = (ROOT / 'start_xy_navigation.sh').read_text()
        self.assertIn('enable_xy_setpoint_stream true', script)
        self.assertIn('offboard_mission.py', script)
        self.assertIn('no ARM request is issued', script)

    def test_full_stack_stops_mission_on_cleanup_and_before_restart(self):
        script = (ROOT / 'start_vins_pi.sh').read_text()
        self.assertIn('offboard_mission;', script)
        self.assertIn('[o]ffboard_mission.py', script)

    def test_chinese_instructions_require_explicit_start_and_rc_mode_control(self):
        doc = (ROOT / 'docs' / 'OFFBOARD_AUTO_MISSION_CN.md').read_text()
        self.assertIn('/offboard_mission/start', doc)
        self.assertIn('遥控器切出 OFFBOARD', doc)
        self.assertIn('紧急 DISARM', doc)
        self.assertIn('COM_OBL_RC_ACT', doc)
        self.assertIn('±50 米', doc)


if __name__ == '__main__':
    unittest.main()
