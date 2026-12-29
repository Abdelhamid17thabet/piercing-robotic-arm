"""Run with: python -m unittest discover tests"""
import csv
import sys
import unittest
from math import cos, degrees, pi, sin
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/python"))
import piercing_arm as arm  # noqa: E402


def recorded(number):
    with open(ROOT / f"data/recorded_trajectory_{number}.csv", newline="") as f:
        return [[float(v) for v in row[1:]] for row in list(csv.reader(f))[1:]]


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def dh_matrices(q):
    """T1 * T2 * T3 * T4, copied from updatedFWD.m."""
    q1, q2, q3, q4 = q
    t1 = [[cos(q1), 0, sin(q1), 0], [sin(q1), 0, -cos(q1), 0], [0, 1, 0, 97], [0, 0, 0, 1]]
    t2 = [[cos(q2), sin(q2), 0, 120 * cos(q2)], [sin(q2), -cos(q2), 0, 120 * sin(q2)], [0, 0, -1, 0], [0, 0, 0, 1]]
    t3 = [[cos(q3), -sin(q3), 0, 107 * cos(q3)], [sin(q3), cos(q3), 0, 107 * sin(q3)], [0, 0, 1, 31], [0, 0, 0, 1]]
    t4 = [[cos(q4), -sin(q4), 0, 5 * cos(q4)], [sin(q4), cos(q4), 0, 5 * sin(q4)], [0, 0, 1, 0], [0, 0, 0, 1]]
    return multiply(multiply(multiply(t1, t2), t3), t4)


class Arm(unittest.TestCase):
    poses = [[0.3, 0.5, 0.7, 0.2], [1.1, -0.4, 2.0, 0.9], [pi / 2] * 4, [0] * 4]

    def close(self, a, b, places):
        self.assertEqual(len(a), len(b))
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, places)

    def test_position_matches_the_dh_matrices(self):
        for q in self.poses:
            t = dh_matrices(q)
            self.close(arm.forward(q, tool=5), [t[0][3], t[1][3], t[2][3]], 9)

    def test_known_positions(self):
        self.close(arm.forward([pi / 2] * 4), [-31, 107, 217], 9)          # presentation, slide 4
        self.close(arm.forward([pi / 2] * 4, tool=5), [-31, 107, 212], 9)  # target of trajectory 4
        self.close(arm.forward([0] * 4, tool=5), [232, 31, 97], 9)         # start of trajectory 1

    def test_velocity_matches_small_movements(self):
        h, q_dot = 1e-6, [1.0, 0.5, -0.7, 0.3]
        for q in self.poses:
            linear, angular = arm.velocity(q, q_dot, tool=5)
            ahead = [a + v * h for a, v in zip(q, q_dot)]
            behind = [a - v * h for a, v in zip(q, q_dot)]
            self.close(linear, [(x - y) / (2 * h) for x, y in zip(arm.forward(ahead, 5), arm.forward(behind, 5))], 4)
            # the rotation speed from the change of the rotation matrix: dR/dt * R transposed
            r, ra, rb = dh_matrices(q), dh_matrices(ahead), dh_matrices(behind)
            d = [[(ra[i][j] - rb[i][j]) / (2 * h) for j in range(3)] for i in range(3)]
            w = [[sum(d[i][k] * r[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
            self.close(angular, [w[2][1], w[0][2], w[1][0]], 5)

    def test_inverse_returns_to_the_target(self):
        for target in (arm.ABOVE, arm.PIERCED, arm.REST):
            q = arm.inverse(target, arm.HOME)
            self.close(arm.forward(q), target, 2)

    def test_unreachable_target_is_reported(self):
        with self.assertRaises(ValueError):
            arm.inverse([400, 0, 97], arm.FIRST_GUESS)

    def test_same_angles_as_the_recorded_trajectories(self):
        for number in (2, 3):
            _, start, end = arm.movements()[number - 1]
            for (_, q), angles in zip(arm.cubic(start, end), recorded(number)):
                self.close(arm.to_servo_deg(q), angles, 2)
        self.close(arm.to_servo_deg(arm.movements()[0][2]), recorded(1)[-1], 2)

    def test_recorded_trajectory_4_leaves_the_servo_range(self):
        angles = [a for row in recorded(4) for a in row]
        self.assertAlmostEqual(min(angles), -3150, 0)
        self.assertAlmostEqual(max(angles), 2250, 0)
        # its end is the same pose as the new one, after whole turns are removed
        _, start, end = arm.movements()[3]
        self.close(arm.to_servo_deg(end), [a % 360 for a in recorded(4)[-1]], 1)

    def test_new_trajectories_stay_near_the_servo_range(self):
        for _, start, end in arm.movements():
            for _, q in arm.cubic(start, end):
                for angle in arm.to_servo_deg(q):
                    self.assertGreaterEqual(angle, -0.001)
                    self.assertLessEqual(angle, 183)


if __name__ == "__main__":
    unittest.main()
