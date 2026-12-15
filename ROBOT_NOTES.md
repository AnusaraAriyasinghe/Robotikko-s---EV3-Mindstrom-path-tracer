# EV3 robot: plan and notes

## For the assistant helping with this folder
- **Who I am:** a robotics beginner. Explain step by step, in plain language, with my own measured numbers as examples. Build in small steps I can run and watch, and check that I understand before moving on.
- **Background:** our team (Robotikko) already finished the same mission in the Webots simulator. That code is in `..\REIDBOTS_PRELIMINARY_ROUND\REIDBOTS_PRELIMINARY_ROUND\`. `controllers\ello_main\` has the state machine and `maze_map.py` has the BFS route planning, and `PROJECT_NOTES.md` explains all of it. The simulated robot was different: 7 IR line sensors, 2 colour cameras, wheels. Reuse its *logic*, not its sensor code.
- **Q-learning** is being learned in `..\q_learning_lessons\` (see `LESSON_NOTES.md` there). RL is used only for the line follower (step 4). The maze logic stays classical.
- **Coding rules for the EV3:** Pybricks EV3 MicroPython runs an old MicroPython, so use `.format()` and not f-strings, and use only modules Pybricks provides. Ports and sizes live in `config.py` only. `main.py` only imports the program to run. On a PC, `python -m py_compile file.py` checks the syntax; anything else has to be tested on the robot.
- **Real-sensor gotcha:** switching the colour sensor between modes (reflection / rgb / color) is slow, and the first reading after a switch can be out of date.
- **Rule:** keep a change only if measurements show it's better. Write every result and decision in this file.
- **Status:** see the table below. Update it at the end of every session.

## The robot
- LEGO EV3 tracked robot (TRACK3R base), Pybricks MicroPython.
- Ports (set in `config.py`): left motor B, right motor A (both large motors), colour sensor S1 (pointing down, front centre), IR sensor S4 (front-facing).
- Task: same as the Webots round. Follow the line maze, visit GREEN → RED → BLUE → YELLOW, avoid rocks, stop inside YELLOW.

## How to run a program
1. In VS Code: **File → Open Folder → `ev3_robot`**. Open this folder only, not the whole ReidBots folder, or every file in ReidBots gets copied to the brick.
2. Connect the brick (USB) in the "EV3DEV DEVICE BROWSER" panel.
3. Press **F5**. This copies the folder to the brick and starts `main.py`.
4. `main.py` just imports the program you want. Change that import line to switch programs.

## The plan
| Step | What | Output | Status |
|---|---|---|---|
| 1 | Sensor calibration (`calibrate_sensors.py`) | Real numbers for black, white, edge, pads, IR vs distance, read speed | first run done; maybe redo with sensor lower |
| 2 | Drive calibration: drive 1 m, spin 360°, measure | Real `WHEEL_DIAMETER` and `AXLE_TRACK` for tracks | done: 31.5 mm / 171 mm |
| 3 | PID edge follower (baseline) | Lap time + line losses on a test loop | |
| 4 | Q-learning edge follower (after lesson 2 in `q_learning_lessons`) | Same measurements, compared with step 3. Keep the better one | |
| 5 | Junction + pad detection with one sensor | Reliable "junction here" / "pad colour" events | |
| 6 | Rocks with the IR sensor | Stop/turn distance that works | |
| 7 | Port the state machine + BFS map from the Webots `ello_main` | Full mission | |
| 8 | Full runs on practice layouts | Times, failures, fixes | |

Rule from the Webots round: **keep a change only if measurements show it's better.**

## Step 1 results (first run, 2026-12-15; raw data in calibration_results.txt)
**Arena: BLACK floor with WHITE lines** (opposite of a normal LEGO mat).

Colour sensor reflection (avg of 50):
| Surface | Reflection | RGB avg | `color()` |
|---|---|---|---|
| Black floor | 4.5 | (4, 4, 1) | BLACK |
| White line | 26.1 | (24, 29, 26) | WHITE |
| Line edge | 18.0 | (16, 19, 15) | BLACK |
| Start area | 22.6 | (20, 24, 21) | WHITE |
| Green pad | 32.5 | (30, 53, 30) | WHITE (wrong!) |
| Red pad | 46.2 | (43, 3, 0) | RED |
| Blue pad | 5.0 | (4, 9, 22) | BLUE |
| Yellow pad | 56.1 | (53, 44, 6) | YELLOW |

What this means:
- Edge target is about 15 (halfway between 4.5 and 26). The measured edge was 18.
- Black-to-white gap is only about 21 points, and white (26) is dimmer than yellow (56). The sensor may be too high: try 5-10 mm above the mat and re-measure.
- Green can't be detected with `color()`. Use RGB (green much higher than red and blue).
- Blue pad (5.0) has almost the same reflection as the black floor (4.5). Reflection alone can't tell them apart; RGB can (blue 22 vs 1).
- Read speed "0.3 ms" is only how fast Python reads the stored value, not how often the sensor takes a new reading. Plan a control loop of about 10 ms.

IR sensor `distance()` vs rock: 5 cm = 16, 10 cm = 25, 15 cm = 47, 20 cm = 57, 30 cm+ / no rock = 100. Reliable only up to about 20 cm.

Hardware: drive motors are **B (left) and A (right)**, both LARGE motors. Port C first had the MEDIUM motor in it, and Pybricks `DriveBase` refuses a large + medium pair (`ValueError: Invalid argument`). The forward-direction check was done with that wrong motor on the right, so the right track direction is confirmed only by the step 2 straight test. Colour sensor was about **1 cm** above the mat for this run.

## Step 2 results (drive calibration, 2026-12-15)
- Straight test, run 1 (WHEEL_DIAMETER = 43.2): asked for 1000 mm, robot really drove **730 mm**, straight (right motor direction OK).
  New WHEEL_DIAMETER = 43.2 x 730 / 1000 = **31.5 mm**. Tracks act like a much smaller wheel than the standard 43.2 mm wheel.
- Straight runs 2-3 (WHEEL_DIAMETER = 31.5): motors 3639 / 3639 deg, robot drove **about 1000 mm**. Wheel value confirmed.
- Spin runs 1-2 (AXLE_TRACK = 140): motors 1600 / -1600 deg, robot really turned only **294 deg** of the 360 asked.
  It under-turned, so it needs MORE motor degrees per robot degree, so a BIGGER axle track:
  New AXLE_TRACK = 140 x 360 / 294 = **171 mm** (bigger than the real gap between the tracks because they slide sideways when turning).
- Fixed: `drive_calibration.py` crashed on the 2nd test of a run (EPERM on `motor.reset_angle` while the DriveBase controls the motors). Now it notes the start angles instead of resetting.
- Spin run 3 (AXLE_TRACK = 171): motors 1955 / -1954 deg, robot turned **about 360 deg**. Axle track confirmed (1 spin; repeat a couple of times if there is time).
- EPERM fix confirmed: 4 tests in one run without a crash.
- **Final: WHEEL_DIAMETER = 31.5 mm, AXLE_TRACK = 171 mm.**
