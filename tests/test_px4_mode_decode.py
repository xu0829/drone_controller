import unittest

from px4_mode import decode_px4_mode


CUSTOM_MODE_ENABLED = 1


class DecodePx4ModeTests(unittest.TestCase):
    def test_decodes_offboard_mode(self):
        self.assertEqual(decode_px4_mode(CUSTOM_MODE_ENABLED, 6 << 16), "OFFBOARD")

    def test_decodes_position_mode(self):
        self.assertEqual(decode_px4_mode(CUSTOM_MODE_ENABLED, 3 << 16), "POSCTL")

    def test_returns_other_for_different_main_mode(self):
        self.assertEqual(decode_px4_mode(CUSTOM_MODE_ENABLED, 2 << 16), "OTHER")

    def test_returns_other_without_custom_mode_flag(self):
        self.assertEqual(decode_px4_mode(0, 6 << 16), "OTHER")

    def test_returns_other_for_unknown_custom_mode(self):
        self.assertEqual(decode_px4_mode(CUSTOM_MODE_ENABLED, 255 << 16), "OTHER")


if __name__ == "__main__":
    unittest.main()
