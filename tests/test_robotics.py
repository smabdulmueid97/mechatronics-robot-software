import math
import random
import statistics
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics import (
    PID,
    ComplementaryFilter,
    DifferentialDrive,
    Kalman1D,
    Kalman2D,
    MotorModel,
    TwoLinkArm,
    astar,
)


class KinematicsTests(unittest.TestCase):
    def test_forward_straight(self):
        x, y = TwoLinkArm(0.3, 0.2).forward(0, 0)
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 0.0)

    def test_forward_up(self):
        x, y = TwoLinkArm(0.3, 0.2).forward(math.pi / 2, 0)
        self.assertAlmostEqual(x, 0.0, places=9)
        self.assertAlmostEqual(y, 0.5)

    def test_inverse_round_trip_elbow_up(self):
        arm = TwoLinkArm(0.3, 0.25)
        joints = arm.inverse(0.35, 0.20, elbow_up=True)
        x, y = arm.forward(*joints)
        self.assertAlmostEqual(x, 0.35, places=9)
        self.assertAlmostEqual(y, 0.20, places=9)

    def test_inverse_round_trip_elbow_down(self):
        arm = TwoLinkArm(0.3, 0.25)
        joints = arm.inverse(0.20, -0.30, elbow_up=False)
        x, y = arm.forward(*joints)
        self.assertAlmostEqual(x, 0.20, places=9)
        self.assertAlmostEqual(y, -0.30, places=9)

    def test_inverse_unreachable(self):
        with self.assertRaises(ValueError):
            TwoLinkArm(0.3, 0.2).inverse(1.0, 0.0)

    def test_bad_link_length(self):
        with self.assertRaises(ValueError):
            TwoLinkArm(0, 0.2)


class PidTests(unittest.TestCase):
    def test_pid_step_response_settles(self):
        pid = PID(2.0, 1.5, 0.05, setpoint=1.0, output_limits=(-5, 5))
        value, dt = 0.0, 0.01
        for _ in range(500):
            value += (pid.update(value, dt) - value) * dt * 2.0
        self.assertLess(abs(value - 1.0), 0.02)

    def test_pid_output_clamped(self):
        pid = PID(100, 0, 0, setpoint=10, output_limits=(-5, 5))
        self.assertEqual(pid.update(0, 0.01), 5)

    def test_pid_bad_dt(self):
        with self.assertRaises(ValueError):
            PID(1, 0, 0).update(0, 0)

    def test_pid_reset(self):
        pid = PID(1, 1, 0, setpoint=1)
        pid.update(0, 0.1)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)


class KalmanTests(unittest.TestCase):
    def test_kalman1d_reduces_variance(self):
        rng = random.Random(42)
        raw = [5.0 + rng.gauss(0, 1.0) for _ in range(200)]
        filt = Kalman1D(process_var=0.001, measure_var=1.0, estimate=5.0)
        filtered = [filt.update(v) for v in raw]
        self.assertLess(statistics.pvariance(filtered[50:]), statistics.pvariance(raw[50:]))

    def test_kalman1d_moves_toward_measurement(self):
        filt = Kalman1D(estimate=0.0)
        self.assertGreater(filt.update(10.0), 0.0)

    def test_kalman2d_tracks_moving_point(self):
        rng = random.Random(7)
        filt = Kalman2D(process_var=0.05, measure_var=0.25)
        state = None
        for i in range(60):
            state = filt.step(i * 0.1 + rng.gauss(0, 0.3), 2.0 + rng.gauss(0, 0.3), 0.1)
        self.assertLess(abs(state[0] - 5.9), 0.6)
        self.assertLess(abs(state[1] - 2.0), 0.6)
        self.assertGreater(state[2], 0.5)


class PlanningTests(unittest.TestCase):
    def test_astar_finds_path(self):
        grid = [[0, 0, 0], [0, 1, 0], [0, 0, 0]]
        path = astar(grid, (0, 0), (2, 2))
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (2, 2))
        self.assertEqual(len(path), 5)

    def test_astar_no_path(self):
        grid = [[0, 1, 0], [0, 1, 0], [0, 1, 0]]
        self.assertIsNone(astar(grid, (0, 0), (0, 2)))

    def test_astar_blocked_goal(self):
        self.assertIsNone(astar([[0, 1]], (0, 0), (0, 1)))

    def test_astar_same_cell(self):
        self.assertEqual(astar([[0]], (0, 0), (0, 0)), [(0, 0)])


class OdometryTests(unittest.TestCase):
    def test_straight(self):
        robot = DifferentialDrive(0.033, 0.16)
        x, y, theta = robot.update_distances(1.0, 1.0)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(theta, 0.0)

    def test_turn_in_place(self):
        robot = DifferentialDrive(0.033, 0.16)
        x, y, theta = robot.update_distances(-0.08, 0.08)
        self.assertAlmostEqual(x, 0.0, places=9)
        self.assertAlmostEqual(theta, 1.0)

    def test_rotations(self):
        robot = DifferentialDrive(0.05, 0.2)
        x, y, theta = robot.update_rotations(1, 1)
        self.assertAlmostEqual(x, 2 * math.pi * 0.05)

    def test_bad_wheel(self):
        with self.assertRaises(ValueError):
            DifferentialDrive(0, 0.2)


class FusionTests(unittest.TestCase):
    def test_filter_stays_bounded(self):
        filt = ComplementaryFilter(alpha=0.98)
        angle = 0.0
        for _ in range(200):
            angle = filt.update(0.1, 0.05, 0.01)
        self.assertLess(abs(angle), 0.5)

    def test_filter_trusts_accel_when_alpha_zero(self):
        filt = ComplementaryFilter(alpha=0.0)
        self.assertAlmostEqual(filt.update(10.0, 0.3, 0.01), 0.3)

    def test_filter_bad_alpha(self):
        with self.assertRaises(ValueError):
            ComplementaryFilter(alpha=1.5)


class MotorTests(unittest.TestCase):
    def test_pwm_clamping(self):
        motor = MotorModel(200)
        self.assertAlmostEqual(motor.pwm_to_rpm(500), 200)
        self.assertAlmostEqual(motor.pwm_to_rpm(-500), -200)

    def test_deadband(self):
        self.assertEqual(MotorModel(200, deadband_percent=10).pwm_to_rpm(5), 0.0)

    def test_rpm_round_trip(self):
        motor = MotorModel(240, deadband_percent=8)
        duty = motor.rpm_to_pwm(120)
        self.assertAlmostEqual(motor.pwm_to_rpm(duty), 120, places=6)

    def test_zero_rpm_zero_duty(self):
        self.assertEqual(MotorModel(200).rpm_to_pwm(0), 0.0)

    def test_bad_motor(self):
        with self.assertRaises(ValueError):
            MotorModel(0)


if __name__ == "__main__":
    unittest.main()
