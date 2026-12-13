"""Run:  cd sabby_nav && python3 -m pytest test/test_goal_core.py   (no ROS needed)"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from sabby_nav.goal_core import SPIN_RADIUS, ClearanceMap, adjust_goal, centre_distance, clearance  # noqa: E402


def corridor(width, length=8.0, res=0.05):
    """Walls along x at y = 0 and y = width (1 cell thick), free between; origin (0, -0.5)."""
    h = int(round((width + 1.0) / res)); w = int(round(length / res))
    g = np.full((h, w), -1, dtype=int)
    ys = -0.5 + (np.arange(h) + 0.5) * res
    g[(ys > 0.0) & (ys < width)] = 0
    g[(ys > -0.05) & (ys <= 0.0)] = 100
    g[(ys >= width) & (ys < width + 0.05)] = 100
    return ClearanceMap(g.ravel(), w, h, res, 0.0, -0.5)


class TestClearance(unittest.TestCase):
    def test_middle_of_3m_corridor(self):
        cm = corridor(3.0)
        self.assertAlmostEqual(clearance(cm, 4.0, 1.5, 0.0), 1.2, delta=0.05)   # 1.5 - 0.30 half width
        self.assertAlmostEqual(centre_distance(cm, 4.0, 1.5), 1.5, delta=0.05)

    def test_touching_wall_is_zero(self):
        self.assertEqual(clearance(corridor(3.0), 4.0, 0.2, 0.0), 0.0)

    def test_outside_map_is_blocked(self):
        self.assertEqual(clearance(corridor(3.0), -5.0, 1.5, 0.0), 0.0)


class TestAdjustGoal(unittest.TestCase):
    def test_clear_goal_unchanged(self):
        r = adjust_goal(corridor(3.0), 4.0, 1.5, 0.3)
        self.assertEqual((r['x'], r['y'], r['moved'], r['tier']), (4.0, 1.5, 0.0, 1))

    def test_goal_at_wall_moved_to_spin_safe_spot(self):
        cm = corridor(3.0)
        r = adjust_goal(cm, 4.0, 2.65, math.pi)            # side 8 cm from the left wall, facing back
        self.assertEqual(r['tier'], 1)
        self.assertGreaterEqual(r['centre_after'], SPIN_RADIUS + 0.10)
        self.assertAlmostEqual(r['x'], 4.0)                 # moved straight away from the wall
        self.assertLess(r['y'], 2.65)
        self.assertLessEqual(r['moved'], 0.40)

    def test_narrow_corridor_falls_back_to_outline(self):
        r = adjust_goal(corridor(1.2), 4.0, 0.35, 0.0)     # 1.2 m: nowhere to turn on the spot
        self.assertEqual(r['tier'], 2)
        self.assertGreaterEqual(r['clear_after'], 0.25 - 1e-9)

    def test_no_clear_place_never_worse(self):
        r = adjust_goal(corridor(0.7), 4.0, 0.30, 0.0)     # robot 0.6 m wide in 0.7 m
        self.assertEqual(r['tier'], 3)
        self.assertGreaterEqual(r['clear_after'], r['clear_before'])

    def test_never_further_than_search(self):
        r = adjust_goal(corridor(3.0), 4.0, 0.1, 0.0, search=0.5)
        self.assertLessEqual(r['moved'], 0.5 + 1e-9)


if __name__ == '__main__':
    unittest.main()
