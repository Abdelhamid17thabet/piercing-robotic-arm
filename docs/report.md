# 4-DOF piercing robotic arm: report

Revised version of the final course report. The project is the same. Mistakes found in the calculations are corrected here and listed in [CHANGES.md](../CHANGES.md).

**Team:** five students of the German University in Cairo, including Abdelhamid Thabet, December 2024

**Keywords:** robotic arm, inverse kinematics, Newton-Raphson, trajectory planning, Simscape, CoppeliaSim, Arduino

## 1. Goal

Build a small robotic arm that pierces a part, and make it work together with a second robot that brings the part and takes it away.

## 2. Mechanical design

The team started from an existing 4-DOF arm model and changed it for piercing: the gripper was replaced by a piercing tool, with a new housing between the tool and the servo. The parts were printed in PLA+, and the arm was fixed to a wooden base for stability.

![CAD model](images/cad_model.png)

## 3. Kinematics

### 3.1 Position

The arm was modeled with the Denavit-Hartenberg convention. Multiplying the matrices gives the position of the tip. With `r = 120 cos(q2) + 107 cos(q2 - q3)`:

```
x = r cos(q1) - 31 sin(q1)
y = r sin(q1) + 31 cos(q1)
z = 97 + 120 sin(q2) + 107 sin(q2 - q3)
```

This is a shorter form of the formula in the original code and gives the same values. Joint 4 only turns the tool, so it does not change this position.

**The 5 mm tool offset.** `updatedFWD.m` also includes a 5 mm length `L3` at joint 4, which the formula above leaves out. Two of the target points include it: `[232, 31, 97]` and `[-31, 107, 212]` are exactly the positions with all joints at 0 and at 90 degrees *with* `L3`. Without it, the first point is 5 mm out of reach, and the original code needed a special case for it. The movements in this repository keep the simple formula, because that is what the team used on the arm.

### 3.2 Inverse kinematics

The Newton-Raphson method starts from a guess and corrects the angles until the tip is within 0.001 mm of the target in the model.

The first guess matters. For the return movement, the original guess led to a solution with several whole turns: the saved file asks for angles from -3150 to 2250 degrees. Starting near the rest position gives 90, 89.9, 182.6 and 45 degrees. The servo of joint 3 stops at 180 degrees.

### 3.3 Velocity

The Jacobian connects the joint speeds to the speed of the tip. With all joints at 90 degrees and turning at 1 rad/s:

| | x | y | z |
|---|---|---|---|
| Linear velocity (mm/s) | -107 | -151 | 0 |
| Angular velocity (rad/s) | -1 | 0 | 1 |

The original report gives 14.37, -147.47 and -53.77 mm/s. Those values belong to 90 *radians*.

## 4. Trajectories

Each movement follows a cubic polynomial, with zero speed at both ends:

```
q(t) = q0 + 3 (qf - q0) t² / T² - 2 (qf - q0) t³ / T³
```

| Movement | From (mm) | To (mm) | Servo angles at the end (degrees) |
|---|---|---|---|
| 1. Move above the part | arm straight | 164.6, 31, 223.8 | 0, 59.9, 137.5, 45 |
| 2. Pierce | 164.6, 31, 223.8 | 164.6, 31, 100 | 0, 41.5, 177.2, 45 |
| 3. Pull back | 164.6, 31, 100 | 164.6, 31, 223.8 | 0, 59.9, 137.5, 45 |
| 4. Return to rest | 164.6, 31, 223.8 | -31, 107, 212 | 90, 89.9, 182.6, 45 |

Each takes 2 s, with a new point every 0.1 s.

## 5. Simulation

The arm was simulated in Simscape and CoppeliaSim. With all joints at 90 degrees:

| | x | y | z |
|---|---|---|---|
| Calculated (mm) | -31 | 107 | 217 |
| Simscape (mm) | -27 | 107.29 | 216.9 |

![CoppeliaSim](images/coppeliasim.jpg)

## 6. Hardware

MATLAB sends four angles, one byte each, to the Arduino, which moves the servos. The servos have their own power supply.

Two wires connect the Arduinos of the two robots so that they can take turns. The first robot places the part, the arm pierces it and pulls back, and the first robot takes the finished part.

The team ran this in two ways: started by the signal on the wire, and started by a timer. The saved code is the timer version, with a fixed wait of 25 s.

## 7. Results

The two robots completed the task together, as the [video clip](images/two_robots.gif) shows. The first tests were too fast, so the speed was reduced, and the piercing angle was adjusted by trial and error.

The accuracy, repeatability and piercing force were not measured.

## 8. Next steps

- Run the corrected code on the arm.
- Include the 5 mm tool offset and check it against the real tip position.
- Add the wire version to the code, so that the arm starts on the signal from the first robot.
- Measure the accuracy and repeatability.

## Reference

B. Siciliano, O. Khatib (eds.). *Springer Handbook of Robotics*, 2nd edition. Springer, 2016. [doi:10.1007/978-3-319-32552-1](https://doi.org/10.1007/978-3-319-32552-1)
