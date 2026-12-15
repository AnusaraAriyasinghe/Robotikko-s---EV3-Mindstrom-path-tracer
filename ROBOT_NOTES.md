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
- Ports (from `test.py`, set in `config.py`): left motor A, right motor B, colour sensor S1 (pointing down, front centre), IR sensor S4 (front-facing).
- Task: same as the Webots round. Follow the line maze, visit GREEN → RED → BLUE → YELLOW, avoid rocks, stop inside YELLOW.

## How to run a program
1. In VS Code: **File → Open Folder → `ev3_robot`**. Open this folder only, not the whole ReidBots folder, or every file in ReidBots gets copied to the brick.
2. Connect the brick (USB) in the "EV3DEV DEVICE BROWSER" panel.
3. Press **F5**. This copies the folder to the brick and starts `main.py`.
4. `main.py` just imports the program you want. Change that import line to switch programs.

## The plan
| Step | What | Output | Status |
|---|---|---|---|
| 1 | Sensor calibration (`calibrate_sensors.py`) | Real numbers for black, white, edge, pads, IR vs distance, read speed | ready to run |
| 2 | Drive calibration: drive 1 m, spin 360°, measure | Real `WHEEL_DIAMETER` and `AXLE_TRACK` for tracks | |
| 3 | PID edge follower (baseline) | Lap time + line losses on a test loop | |
| 4 | Q-learning edge follower (after lesson 2 in `q_learning_lessons`) | Same measurements, compared with step 3. Keep the better one | |
| 5 | Junction + pad detection with one sensor | Reliable "junction here" / "pad colour" events | |
| 6 | Rocks with the IR sensor | Stop/turn distance that works | |
| 7 | Port the state machine + BFS map from the Webots `ello_main` | Full mission | |
| 8 | Full runs on practice layouts | Times, failures, fixes | |

Rule from the Webots round: **keep a change only if measurements show it's better.**

## Step 1 results (fill in from calibration_results.txt)
_not measured yet_
