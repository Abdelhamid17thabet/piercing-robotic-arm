"""Kinematics and trajectories of the 4-DOF piercing arm. Needs only Python.

    python src/python/piercing_arm.py            shows the four trajectories
    python src/python/piercing_arm.py --csv out  also writes the servo angles as CSV files

Lengths are in millimetres and angles in radians, unless a name ends in _deg.
"""
import argparse
import csv
from math import cos, degrees, pi, radians, sin, sqrt
from pathlib import Path

BASE = 97        # height of joint 2 above the table
LINK_1 = 120
LINK_2 = 107
OFFSET = 31      # sideways offset of the arm from the base axis
TOOL = 5         # L3 in updatedFWD.m. The trajectories were calculated without it, see docs/report.md

HOME = [pi / 2, pi / 2, pi / 2, pi / 4]
FIRST_GUESS = [0, 0.698132, 0.523599, 0.785398]

# The four movements in jointSpace.m: name, start (mm), end (mm)
STRAIGHT = [227, 31, 97]
ABOVE = [164.6482, 31, 223.7871]
PIERCED = [164.6482, 31, 100]
REST = [-31, 107, 212]


def forward(q, tool=0):
    """Position of the tip for the joint angles q."""
    q1, q2, q3, q4 = q
    reach = LINK_1 * cos(q2) + LINK_2 * cos(q2 - q3) + tool * cos(q2 - q3 - q4)
    height = LINK_1 * sin(q2) + LINK_2 * sin(q2 - q3) + tool * sin(q2 - q3 - q4)
    return [reach * cos(q1) - OFFSET * sin(q1), reach * sin(q1) + OFFSET * cos(q1), BASE + height]


def jacobian(q, tool=0):
    """Rows x, y, z. Columns: joints 1 to 4."""
    q1, q2, q3, q4 = q
    a, b, c = q2, q2 - q3, q2 - q3 - q4
    reach = LINK_1 * cos(a) + LINK_2 * cos(b) + tool * cos(c)
    # how the reach and the height change with joints 2, 3 and 4
    d_reach = [-LINK_1 * sin(a) - LINK_2 * sin(b) - tool * sin(c), LINK_2 * sin(b) + tool * sin(c), tool * sin(c)]
    d_height = [LINK_1 * cos(a) + LINK_2 * cos(b) + tool * cos(c), -LINK_2 * cos(b) - tool * cos(c), -tool * cos(c)]
    return [
        [-reach * sin(q1) - OFFSET * cos(q1)] + [d * cos(q1) for d in d_reach],
        [reach * cos(q1) - OFFSET * sin(q1)] + [d * sin(q1) for d in d_reach],
        [0] + d_height,
    ]


def velocity(q, q_dot, tool=0):
    """Linear (mm/s) and angular (rad/s) velocity of the tip."""
    linear = [sum(j * v for j, v in zip(row, q_dot)) for row in jacobian(q, tool)]
    # Joint 1 turns about the vertical axis. Joints 2 to 4 turn about one horizontal axis,
    # and in this arm's DH table joints 3 and 4 count the other way.
    tilt = q_dot[1] - q_dot[2] - q_dot[3]
    return linear, [tilt * sin(q[0]), -tilt * cos(q[0]), q_dot[0]]


def solve(matrix, values):
    rows = [row[:] + [v] for row, v in zip(matrix, values)]
    n = len(rows)
    for i in range(n):
        pivot = max(range(i, n), key=lambda r: abs(rows[r][i]))
        rows[i], rows[pivot] = rows[pivot], rows[i]
        for r in range(n):
            if r != i:
                factor = rows[r][i] / rows[i][i]
                rows[r] = [x - factor * y for x, y in zip(rows[r], rows[i])]
    return [rows[i][n] / rows[i][i] for i in range(n)]


def wrap(angle):
    """The same direction between -90 and 270 degrees, which covers the range of the servos."""
    return (angle + pi / 2) % (2 * pi) - pi / 2


def inverse(target, guess, tool=0, tolerance=1e-3, max_steps=300):
    """Joint angles that reach the target (Newton-Raphson). Raises ValueError if there is no solution."""
    q = list(guess)
    for _ in range(max_steps):
        error = [t - p for t, p in zip(target, forward(q, tool))]
        if sqrt(sum(e * e for e in error)) < tolerance:
            return [wrap(x) for x in q]
        j = jacobian(q, tool)
        # Least-squares step. The small number keeps it stable when the arm is stretched out.
        jjt = [[sum(a * b for a, b in zip(r1, r2)) + (1e-6 if r1 is r2 else 0) for r2 in j] for r1 in j]
        y = solve(jjt, error)
        q = [x + sum(j[r][k] * y[r] for r in range(3)) for k, x in enumerate(q)]
    raise ValueError(f"no solution found for {target}")


def to_servo_deg(q):
    """Servo angles. The servo of joint 3 is mounted a quarter turn from the model."""
    return [degrees(q[0]), degrees(q[1]), degrees(q[2]) + 90, degrees(q[3])]


def cubic(start, end, duration=2.0, step=0.1):
    """Cubic trajectory that starts and stops at zero speed: a list of (time, angles)."""
    count = round(duration / step)
    points = []
    for i in range(count + 1):
        s = i / count
        points.append((i * step, [a + (b - a) * (3 * s * s - 2 * s ** 3) for a, b in zip(start, end)]))
    return points


def movements():
    straight = [0, 0, 0, 0]
    above = inverse(ABOVE, FIRST_GUESS)
    pierced = inverse(PIERCED, FIRST_GUESS)
    # Starting near the rest position avoids the solution that turns the joints several times.
    rest = inverse(REST, HOME)
    return [
        ("1 move above the part", straight, above),
        ("2 pierce", above, pierced),
        ("3 pull back", pierced, above),
        ("4 return to rest", above, rest),
    ]


def main():
    options = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    options.add_argument("--csv", metavar="FOLDER", help="write one CSV file for each trajectory")
    args = options.parse_args()
    for name, start, end in movements():
        points = [(t, to_servo_deg(q)) for t, q in cubic(start, end)]
        print(name)
        print("   from", [round(a, 1) for a in points[0][1]], "to", [round(a, 1) for a in points[-1][1]], "degrees")
        if args.csv:
            folder = Path(args.csv)
            folder.mkdir(parents=True, exist_ok=True)
            with open(folder / f"trajectory_{name[0]}.csv", "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["time_s", "joint_1_deg", "joint_2_deg", "joint_3_deg", "joint_4_deg"])
                writer.writerows([f"{t:.1f}", *(f"{a:.4f}" for a in angles)] for t, angles in points)


if __name__ == "__main__":
    main()
