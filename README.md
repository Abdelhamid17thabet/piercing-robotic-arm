# 4-DOF Piercing Robotic Arm

A 3D-printed robotic arm that pierces a part while a second robot holds it.

![The second robot places a cup, and the black arm pierces it](docs/images/two_robots.gif)

University robotics project, German University in Cairo, December 2024. The clip runs at three times the real speed.

## How it works

```mermaid
flowchart LR
    A[Target points<br>x, y, z] --> B[Inverse kinematics<br>Newton-Raphson]
    B --> C[Cubic trajectories<br>2 s, every 0.1 s]
    C -->|4 angles<br>serial, 9600 baud| D[Arduino]
    D --> E[4 servo motors]
    D <-->|2 wires| F[Arduino of the<br>second robot]
```

1. MATLAB calculates the joint angles for each target point.
2. A cubic trajectory moves every joint smoothly, starting and stopping at zero speed.
3. The Arduino receives four angles every 0.1 s and moves the servos.
4. The two robots take turns, so they do not move into each other.

The work is done in four movements: move above the part, pierce, pull back, and return to rest.

## Results

| Check | Result | Source |
|---|---|---|
| Position with all joints at 90 degrees | Calculated -31, 107, 217 mm. Simscape gave -27, 107.29, 216.9 mm | The team's milestone 4 report |
| Position formula against the DH matrices | Same to 9 decimals | [tests](tests/test_arm.py) |
| New Python angles against the recorded movements 2 and 3 | Same within 0.01 degrees | [recorded data](data), [tests](tests/test_arm.py) |
| Complete task with two robots | Shown on video | [clip above](docs/images/two_robots.gif) |

The accuracy of the real arm was not measured.

| CAD | Printed arm |
|---|---|
| ![CAD model](docs/images/cad_model.png) | ![Printed arm](docs/images/printed_arm.jpg) |

| Simscape | CoppeliaSim |
|---|---|
| ![Simscape](docs/images/simscape.png) | ![CoppeliaSim](docs/images/coppeliasim.jpg) |

## The arm

| Part | Detail |
|---|---|
| Base height | 97 mm |
| Link 1 and link 2 | 120 mm and 107 mm |
| Sideways offset | 31 mm |
| Joints | 4, each with a servo motor |
| Material | PLA+, 3D printed |
| Tool | Piercing needle, in place of the original gripper |

| Arduino pin | Connected to |
|---|---|
| 3, 5, 6, 9 | Servos of joints 1 to 4 |
| 2 | Signal to the second robot: LOW while this arm works |

## Run it

**Without hardware.** This needs only Python and shows the four movements:

```
python src/python/piercing_arm.py
python src/python/piercing_arm.py --csv out
```

**With the arm:**

1. Upload [piercing_arm.ino](src/arduino/piercing_arm/piercing_arm.ino) to the Arduino.
2. In MATLAB, open `src/matlab` and run `plan_trajectories`. Look at the plotted angles first.
3. Set your port in `send_to_arduino.m` and run it.

Run the tests with `python -m unittest discover tests`.

## What is in this repository

| Folder | Content |
|---|---|
| [src](src) | Cleaned code for Python, MATLAB and the Arduino |
| [docs](docs) | The revised [report](docs/report.md) and the pictures |
| [data](data) | The four movements saved by the team in December 2024 |
| [tests](tests) | Tests for the kinematics and the movements |

The changes and the mistakes found are listed in [CHANGES.md](CHANGES.md).

## Limits

- The cleaned code in `src` has not been run on the arm. The Python version is tested, the Arduino sketch compiles and was simulated on a PC, and the MATLAB version has not been run yet.
- The servos have no position feedback to the program, so it does not know if the arm was blocked.
- The team ran the two robots in two ways: started by the wire, and started by a timer. The code saved here is the timer version: the arm waits 25 s for the first robot, set in `send_to_arduino.m`.

## Credits

Built by a team of five students at the German University in Cairo. This copy is published by Abdelhamid Thabet, one of the five. The other names will be added when each member agrees.

The arm is based on an existing 3D model, *Robotic Arm magnibot*, found on GrabCAD. In SolidWorks, the team replaced the gripper with a piercing tool and designed the housing that connects it to the servo.

## License

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

This project is under the [MIT License](LICENSE), with the agreement of the whole team. It does not cover the original GrabCAD model or the parts of the arm that come from it.
