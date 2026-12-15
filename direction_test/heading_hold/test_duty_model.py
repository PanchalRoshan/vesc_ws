"""Run:  cd sabby_nav && python3 -m unittest discover -s test -v   (no ROS needed)"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from sabby_nav.duty_model import DutyModel, HeadingHold, speed_to_duty, twist_to_duty_twist  # noqa: E402


def diamond_steer(x, y):
    """Verbatim copy of the mixing in ros2_vesc_drv/cmdv_mapper.py."""
    r = math.hypot(x, y)
    t = math.atan2(y, x) + math.pi / 4
    left = max(-1.0, min(r * math.cos(t) * math.sqrt(2), 1.0))
    right = max(-1.0, min(r * math.sin(t) * math.sqrt(2), 1.0))
    return left, right


class DutyModelTest(unittest.TestCase):
    def test_default_is_identity_for_straight_driving(self):
        lin, ang = twist_to_duty_twist(0.2, 0.0, DutyModel())
        self.assertAlmostEqual(lin, 0.2)
        self.assertAlmostEqual(ang, 0.0)

    def test_turn_in_place(self):
        lin, ang = twist_to_duty_twist(0.0, 0.5, DutyModel())
        self.assertAlmostEqual(lin, 0.0)
        self.assertAlmostEqual(ang, 0.5 * 0.534 / 2)          # 0.1335

    def test_cmdv_mapper_reproduces_the_wheel_duties(self):
        m = DutyModel(speed_per_duty=0.8, deadband=0.05, max_wheel_duty=0.6)
        for v, w in [(0.2, 0.0), (-0.2, 0.0), (0.0, 0.4), (0.0, -0.4), (0.25, 0.3), (0.3, -0.5)]:
            lin, ang = twist_to_duty_twist(v, w, m)
            left, right = diamond_steer(lin, ang)
            exp_l = speed_to_duty(v - w * m.track / 2, m)
            exp_r = speed_to_duty(v + w * m.track / 2, m)
            peak = max(abs(exp_l), abs(exp_r))
            if peak > m.max_wheel_duty:
                exp_l, exp_r = exp_l * m.max_wheel_duty / peak, exp_r * m.max_wheel_duty / peak
            self.assertAlmostEqual(left, exp_l, places=9, msg=(v, w))
            self.assertAlmostEqual(right, exp_r, places=9, msg=(v, w))

    def test_positive_angular_turns_left(self):
        lin, ang = twist_to_duty_twist(0.0, 0.3, DutyModel())
        left, right = diamond_steer(lin, ang)
        self.assertLess(left, 0.0)       # left wheel backwards
        self.assertGreater(right, 0.0)   # right wheel forwards  -> counter-clockwise

    def test_speed_per_duty_scales(self):
        lin, _ = twist_to_duty_twist(0.2, 0.0, DutyModel(speed_per_duty=0.5))
        self.assertAlmostEqual(lin, 0.4)

    def test_deadband_offsets_but_zero_stays_zero(self):
        m = DutyModel(deadband=0.1, speed_per_duty=1.0)
        self.assertAlmostEqual(speed_to_duty(0.2, m), 0.1 + 0.9 * 0.2)
        self.assertEqual(speed_to_duty(0.0, m), 0.0)
        self.assertEqual(speed_to_duty(0.005, m), 0.0)
        self.assertAlmostEqual(speed_to_duty(-0.2, m), -(0.1 + 0.9 * 0.2))

    def test_wheel_duty_ceiling_keeps_turning_ratio(self):
        m = DutyModel(max_wheel_duty=0.3, max_linear=2.0, max_angular=5.0)
        lin, ang = twist_to_duty_twist(1.0, 1.0, m)
        left, right = diamond_steer(lin, ang)
        self.assertAlmostEqual(max(abs(left), abs(right)), 0.3)
        self.assertAlmostEqual(left / right, (1.0 - 0.267) / (1.0 + 0.267))

    def test_input_ceilings(self):
        lin, _ = twist_to_duty_twist(5.0, 0.0, DutyModel(max_linear=0.4, max_wheel_duty=1.0))
        self.assertAlmostEqual(lin, 0.4)

    def test_non_finite_input_stops(self):
        for bad in (float('nan'), float('inf')):
            self.assertEqual(twist_to_duty_twist(bad, 0.0, DutyModel()), (0.0, 0.0))
            self.assertEqual(twist_to_duty_twist(0.0, bad, DutyModel()), (0.0, 0.0))

    def test_gains_trim_each_side(self):
        m = DutyModel(left_gain=1.1, right_gain=0.9)
        lin, ang = twist_to_duty_twist(0.2, 0.0, m)
        left, right = diamond_steer(lin, ang)
        self.assertAlmostEqual(left, 0.22)
        self.assertAlmostEqual(right, 0.18)




class TestMinMovingSpeed(unittest.TestCase):
    """2026-11-28: a wheel is either stopped or asked for at least min_moving_speed."""
    M = DutyModel(speed_per_duty=6.5, deadband=0.0138, min_speed=0.01, min_moving_speed=0.05)

    def test_slow_request_is_raised(self):
        self.assertAlmostEqual(speed_to_duty(0.025, self.M), speed_to_duty(0.05, self.M))
        self.assertAlmostEqual(speed_to_duty(-0.025, self.M), -speed_to_duty(0.05, self.M))

    def test_tiny_request_still_stops(self):
        self.assertEqual(speed_to_duty(0.005, self.M), 0.0)

    def test_normal_speeds_unchanged(self):
        off = DutyModel(speed_per_duty=6.5, deadband=0.0138, min_speed=0.01)
        for v in (0.05, 0.1, 0.2, -0.1):
            self.assertAlmostEqual(speed_to_duty(v, self.M), speed_to_duty(v, off))

    def test_floor_pedal_value(self):
        self.assertAlmostEqual(speed_to_duty(0.03, self.M), 0.0138 + (1 - 0.0138) * 0.05 / 6.5, places=6)

    def test_off_by_default(self):
        self.assertEqual(DutyModel().min_moving_speed, 0.0)


class TestHeadingHold(unittest.TestCase):
    """2026-12-13: steer back to the start heading during a dead-straight request."""

    def test_off_by_default(self):
        h = HeadingHold()
        self.assertEqual(h.update(-0.09, 0.0, 0.0), 0.0)
        self.assertEqual(h.update(-0.09, 0.0, -0.2), 0.0)

    def test_steers_back_both_directions(self):
        for v in (-0.09, 0.10):
            h = HeadingHold(gain=2.0)
            self.assertEqual(h.update(v, 0.0, 1.0), 0.0)          # start heading remembered
            self.assertAlmostEqual(h.update(v, 0.0, 0.95), 0.10)  # turned clockwise -> steer counter-clockwise
            self.assertAlmostEqual(h.update(v, 0.0, 1.02), -0.04)

    def test_correction_is_limited(self):
        h = HeadingHold(gain=2.0, max_correction=0.15)
        h.update(0.1, 0.0, 0.0)
        self.assertAlmostEqual(h.update(0.1, 0.0, -1.0), 0.15)

    def test_turn_request_passes_and_resets(self):
        h = HeadingHold(gain=2.0)
        h.update(0.1, 0.0, 0.0)
        self.assertEqual(h.update(0.1, 0.3, -0.5), 0.3)          # real turn: unchanged
        self.assertEqual(h.update(0.1, 0.0, -0.5), 0.0)          # new straight move starts from here
        self.assertAlmostEqual(h.update(0.1, 0.0, -0.55), 0.10)

    def test_standing_and_spinning_unchanged(self):
        h = HeadingHold(gain=2.0)
        self.assertEqual(h.update(0.0, 0.0, 0.3), 0.0)
        self.assertEqual(h.update(0.0, 0.4, 0.3), 0.4)

    def test_no_odometry_no_hold(self):
        h = HeadingHold(gain=2.0)
        h.update(0.1, 0.0, 0.0)
        self.assertEqual(h.update(0.1, 0.0, None), 0.0)

    def test_angle_wrap(self):
        h = HeadingHold(gain=2.0)
        h.update(0.1, 0.0, math.pi - 0.01)
        self.assertAlmostEqual(h.update(0.1, 0.0, -math.pi + 0.01), -0.04)   # 0.02 rad past +-pi, not 6.26


if __name__ == '__main__':
    unittest.main()
