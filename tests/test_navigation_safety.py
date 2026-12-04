import unittest
from navigation_safety import valid_vins_state


class VinsPlausibilityTests(unittest.TestCase):
    def test_accepts_finite_nearby_state(self):
        self.assertTrue(valid_vins_state((1, 2, 3), (0.1, 0.2, 0.3)))

    def test_rejects_nonfinite_state(self):
        self.assertFalse(valid_vins_state((0, float('nan'), 0), (0, 0, 0)))

    def test_rejects_unbounded_position(self):
        self.assertFalse(valid_vins_state((51, 0, 0), (0, 0, 0)))

    def test_rejects_implausible_speed(self):
        self.assertFalse(valid_vins_state((1, 2, 3), (11, 0, 0)))


if __name__ == '__main__':
    unittest.main()
