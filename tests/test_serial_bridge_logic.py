import math
from pathlib import Path
import sys
import unittest

REPO_ROOT = Path(__file__).resolve().parent.parent
ARDUINO_BRIDGE_PKG = REPO_ROOT / 'ros2_ws' / 'src' / 'arduino_bridge'
if str(ARDUINO_BRIDGE_PKG) not in sys.path:
    sys.path.insert(0, str(ARDUINO_BRIDGE_PKG))

from arduino_bridge.serial_bridge import (  # noqa: E402
    DEFAULT_ENCODER_TICKS_PER_REV,
    DEFAULT_WHEEL_BASE,
    DEFAULT_WHEEL_RADIUS,
    compute_odometry_step,
    parse_telemetry_line,
    twist_to_command,
)


class TestSerialTelemetryParser(unittest.TestCase):

    def test_parses_full_arduino_telemetry_frame(self):
        line = 'O2:20.95,GX:0.12,GY:-0.05,GZ:0.01,E1:100,E2:105'
        parsed = parse_telemetry_line(line)
        self.assertIsNotNone(parsed)
        self.assertAlmostEqual(parsed['O2'], 20.95)
        self.assertAlmostEqual(parsed['GX'], 0.12)
        self.assertAlmostEqual(parsed['GY'], -0.05)
        self.assertAlmostEqual(parsed['GZ'], 0.01)
        self.assertEqual(int(parsed['E1']), 100)
        self.assertEqual(int(parsed['E2']), 105)

    def test_parses_initial_zero_frame(self):
        parsed = parse_telemetry_line('O2:0,GX:0,GY:0,GZ:0,E1:0,E2:0')
        self.assertEqual(
            parsed,
            {'O2': 0.0, 'GX': 0.0, 'GY': 0.0, 'GZ': 0.0, 'E1': 0.0, 'E2': 0.0},
        )

    def test_parses_negative_values_and_whitespace(self):
        line = 'O2: 19.8, GX: -0.45, GY: 0.25, GZ: -0.15, E1: -350, E2: -340'
        parsed = parse_telemetry_line(line)
        self.assertIsNotNone(parsed)
        self.assertAlmostEqual(parsed['O2'], 19.8)
        self.assertAlmostEqual(parsed['GX'], -0.45)
        self.assertAlmostEqual(parsed['GZ'], -0.15)
        self.assertEqual(int(parsed['E1']), -350)
        self.assertEqual(int(parsed['E2']), -340)

    def test_rejects_empty_error_or_non_telemetry_lines(self):
        self.assertIsNone(parse_telemetry_line(''))
        self.assertIsNone(parse_telemetry_line('Hata:SensorlerBaslatilamadi'))
        self.assertIsNone(parse_telemetry_line('GX:0.1,GY:0.2,GZ:0.3'))
        self.assertIsNone(parse_telemetry_line('noise without separators'))

    def test_rejects_malformed_numeric_values(self):
        self.assertIsNone(parse_telemetry_line('O2:NaN_bad,GX:0,E1:10'))
        self.assertIsNone(parse_telemetry_line('O2:20.9,GX:1:2,E1:10'))


class TestTwistToCommandMapping(unittest.TestCase):

    def test_forward_and_reverse_commands(self):
        self.assertEqual(twist_to_command(0.2, 0.0), 'W')
        self.assertEqual(twist_to_command(-0.2, 0.0), 'X')

    def test_linear_velocity_takes_precedence_over_angular(self):
        self.assertEqual(twist_to_command(0.1, 0.8), 'W')
        self.assertEqual(twist_to_command(-0.1, -0.8), 'X')

    def test_turn_left_and_turn_right_commands(self):
        self.assertEqual(twist_to_command(0.0, 0.5), 'A')
        self.assertEqual(twist_to_command(0.0, -0.5), 'D')

    def test_zero_twist_maps_to_stop(self):
        self.assertEqual(twist_to_command(0.0, 0.0), 'S')


class TestDifferentialDriveOdometry(unittest.TestCase):

    def test_zero_tick_delta_keeps_pose_unchanged(self):
        x, y, theta, qz, qw = compute_odometry_step(1.5, -0.5, 0.0, 0, 0)
        self.assertAlmostEqual(x, 1.5)
        self.assertAlmostEqual(y, -0.5)
        self.assertAlmostEqual(theta, 0.0)
        self.assertAlmostEqual(qz, 0.0)
        self.assertAlmostEqual(qw, 1.0)

    def test_one_full_wheel_revolution_straight_forward(self):
        expected_distance = 2.0 * math.pi * DEFAULT_WHEEL_RADIUS
        x, y, theta, qz, qw = compute_odometry_step(
            0.0,
            0.0,
            0.0,
            DEFAULT_ENCODER_TICKS_PER_REV,
            DEFAULT_ENCODER_TICKS_PER_REV,
        )
        self.assertAlmostEqual(x, expected_distance, places=6)
        self.assertAlmostEqual(y, 0.0, places=6)
        self.assertAlmostEqual(theta, 0.0, places=6)
        self.assertAlmostEqual(qz, 0.0, places=6)
        self.assertAlmostEqual(qw, 1.0, places=6)

    def test_half_revolution_straight_reverse(self):
        expected_distance = -math.pi * DEFAULT_WHEEL_RADIUS
        half_rev = DEFAULT_ENCODER_TICKS_PER_REV // 2
        x, y, theta, _, _ = compute_odometry_step(
            0.0, 0.0, 0.0, -half_rev, -half_rev
        )
        self.assertAlmostEqual(x, expected_distance, places=6)
        self.assertAlmostEqual(y, 0.0, places=6)
        self.assertAlmostEqual(theta, 0.0, places=6)

    def test_in_place_rotation_preserves_position_and_unit_quaternion(self):
        ticks = 1000
        meters_per_tick = (
            2.0 * math.pi * DEFAULT_WHEEL_RADIUS
        ) / DEFAULT_ENCODER_TICKS_PER_REV
        expected_dtheta = (2.0 * ticks * meters_per_tick) / DEFAULT_WHEEL_BASE

        x, y, theta, qz, qw = compute_odometry_step(0.0, 0.0, 0.0, ticks, -ticks)
        self.assertAlmostEqual(x, 0.0, places=9)
        self.assertAlmostEqual(y, 0.0, places=9)
        self.assertAlmostEqual(theta, expected_dtheta, places=6)
        self.assertAlmostEqual(qz * qz + qw * qw, 1.0, places=9)
        self.assertAlmostEqual(qz, math.sin(expected_dtheta / 2.0), places=6)
        self.assertAlmostEqual(qw, math.cos(expected_dtheta / 2.0), places=6)

    def test_curved_arc_midpoint_integration(self):
        d_left_ticks = 1400
        d_right_ticks = 700
        meters_per_tick = (
            2.0 * math.pi * DEFAULT_WHEEL_RADIUS
        ) / DEFAULT_ENCODER_TICKS_PER_REV
        d_left = d_left_ticks * meters_per_tick
        d_right = d_right_ticks * meters_per_tick
        d_center = (d_left + d_right) / 2.0
        d_theta = (d_left - d_right) / DEFAULT_WHEEL_BASE
        start_theta = 0.25

        x, y, theta, qz, qw = compute_odometry_step(
            0.5, -0.2, start_theta, d_left_ticks, d_right_ticks
        )
        self.assertAlmostEqual(
            x, 0.5 + d_center * math.cos(start_theta + d_theta / 2.0), places=6
        )
        self.assertAlmostEqual(
            y, -0.2 + d_center * math.sin(start_theta + d_theta / 2.0), places=6
        )
        self.assertAlmostEqual(theta, start_theta + d_theta, places=6)
        self.assertAlmostEqual(qz * qz + qw * qw, 1.0, places=9)


if __name__ == '__main__':
    unittest.main()
