# Changes

This is a clean copy of a university project. The original submissions and their history stay in the team's private repository. The file names below are from there.

## Mistakes found in the original code

| File | Mistake | What it caused | In `src` |
|---|---|---|---|
| `jointSpace.m` | Same first guess for every target | Movement 4 asks for angles from -3150 to 2250 degrees | Starts near the rest position |
| `sendtoardtest.ino` | The signal to the other robot goes back to "free" as soon as no byte is waiting | In a simulation it said "busy" for only 0.1% of the work | Stays "busy" until 3 s after the last angle |
| `sendtoardtest.ino` | No check where a message starts | After one lost byte, every joint gets the angle of another joint | An incomplete message is thrown away |
| `inverse_kinematics_newton_raphson.m` | The special case for the straight arm skips the 90 degree offset of joint 3 | Movement 1 starts with servo 3 at 0 in place of 90 degrees | Offset added in one place for all movements |
| `inverse_kinematics_newton_raphson.m`, `inversePos.m` | No result is returned when no solution is found. `inversePos.m` never returns one | MATLAB stops with an unclear error when the result is used | Stops with a clear message |
| `scripts_ms5` | `forward_kinematics_func.m` is missing | The scripts cannot run | Included |
| `send_to_arduino.m` | Does not load the saved angles | Only runs if they are still in the workspace | Loads them |
| `forwardVelocity.m`, `InverseVelocity.m` | `q = 90` is used as radians | Wrong velocities in the report | Uses degrees converted to radians |
| Velocity code, MATLAB and Python | Every joint is assumed to turn about the vertical axis | Wrong angular velocity: 0, 0, 4 in place of -1, 0, 1 | Correct axis for each joint |
| `JointTraj1.py`, `JointTraj2.py` | Angles in degrees are used as radians for the tip position | The zigzag end-effector plots in the milestone 4 report | Fixed |
| `JointTraj1.py` | The start point has 4 numbers in place of 3 | The program stops with an error | Fixed |

**Checked:** 8 Python tests pass. The sketch compiles for the Arduino Uno and gives the same servo angles as the original in a PC simulation.
**Not checked:** the MATLAB files have not been run, and nothing in `src` has been run on the arm.

## Report

- Corrected the velocities, and added the results that can be checked.
- The report says the angles are saved as CSV files. The code saves `.mat` files.
- The report describes three movements. The code has four.
- Kept one reference. The other six could not be found in Crossref under their titles, and nobody remembers where they came from, so they stay out.
- Removed the link to a Google Drive folder, and fixed spelling mistakes.
