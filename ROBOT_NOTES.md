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
| 3 | PID edge follower (baseline) | Lap time + line losses on a test loop | first version ready (`line_follower.py`, P only) |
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

## Step 3: PID edge follower
- Follows the RIGHT edge of the white line. TARGET = (4.5 + 26) / 2 = 15.2. Reading above target = too far onto the white = steer right.
- Black and white values now live in `config.py` (BLACK_REFLECTION, WHITE_REFLECTION).
- Start settings: SPEED 80 mm/s, KP 4, KD 0, loop 10 ms. Results go to `follow_log.txt` on the brick; every loop of the last run goes to `follow_trace.csv`.
- Runs:
| # | SPEED | KP | KD | Drove | Avg abs(error) | Losses | Loop | Notes |
|---|---|---|---|---|---|---|---|---|
| 1 | 80 | 4 | 0 | 871 mm in 10.9 s | 1.8 | 1 | 12.8 ms | followed to the end of the line; the 1 loss is the line end |
| 2 | 80 | 4 | 0 | 869 mm in 10.9 s | 2.2 | 1 | 12.6 ms | same |
| 3 | 80 | 4 | 0 | 879 mm in 11.0 s | 2.3 | 1 | 12.7 ms | same |
| 4 | 80 | 4 | 0 | 858 mm in 10.8 s | 3.1 | 2 (1.8 s) | 12.7 ms | junction (recovered), then 90 deg corner (stopped) |
| 5 | 80 | 4 | 0 | 1074 mm in 13.3 s | 2.8 | 3 (1.7 s) | 15.6 ms | 2 short losses recovered, stopped at the corner |
| 6 | 80 | 4 | 0 + SLOW_IN_TURNS | 1272 mm in 30 s (time up) | 5.1 | 20 (5.4 s) | 13.4 ms | never stopped; turned into the junction branch; see trace notes below |
| 7 | 80 | 4 | 0 + SLOW_IN_TURNS + reading capped at white | 1566 mm in 30 s (time up) | 3.7 | 18 (4.5 s) | 13.7 ms | best so far: 2 junctions leaned into then recovered straight, 90 deg left corner handled, ended at the blue pad |
| 8 | 80 | 4 | 0 (same as run 7: the KP 6 edit wasn't saved) | 1301 mm in 30 s (time up) | 4.9 | 24 (5.4 s) | 13.8 ms | same route, same settings, but TOOK the right branch at the first junction |
  Result: P-only at 80 mm/s works and repeats well. Error stays around 2 points (target 15, range 4.5-26), so the robot stays close to the edge.
- Problems seen on the mat:
  - **90 deg corner: lost the line.** Max turn with KP 4 is 4 x 10.8 = 43 deg/s while still driving 80 mm/s, which is a curve of about 11 cm radius: too wide for a 90 deg corner.
    Change: `SLOW_IN_TURNS` (forward speed drops to 0 as abs(error) reaches 10.8, so it turns on the spot in corners) and lost-line stop 1 s -> 3 s. To be measured.
  - **Junctions: tried to turn into the side branch**, lost it, found the straight line again. Expected: a right-edge follower follows any branch on the right. Handled in step 5 (junction detection).
- Run 6 trace (`follow_trace.csv`, heading worked out from the turn commands):
  - 0-4.3 s: straight, steady, reading 13-18, about 30 cm.
  - 4.5 s: reading jumps to 23-29 (more white than the line's 26) = the junction. Large error -> SLOW_IN_TURNS slows it -> it pivots about 90 deg RIGHT into the branch. SLOW_IN_TURNS makes junction turns MORE likely (it turns decisively instead of rolling over the junction).
  - 8-27 s: many short losses and recoveries. On black, speed drops to 0 and it turns on the spot (e.g. 22.4 s): SLOW_IN_TURNS recovery works (no "lost the line" stop).
  - Long left curves read about 10 for seconds (error about -5) at about -20 deg/s: P-only keeps a steady error in turns. A higher KP would shrink it.
  - Total heading about -190 deg at the end: the robot ended up facing roughly back the way it started.
  - 10.15-10.34 s: the sensor clipped the edge of the **YELLOW pad** (reading up to 42; full yellow is 56). Error +27 -> 107 deg/s spin to the right at speed 0, off the pad, then back left. One 0.5 s hiccup; the wandering had already started at 8 s (junction/corners).
    Change: the reading is capped at WHITE_REFLECTION (26) before working out the error, so pads cause at most a normal "too much white" correction. Pad detection itself is step 5 (RGB).
- Run 7 trace:
  - 5.5-8 s and 11.6-13.5 s: two junctions. Pulled 25-30 deg right towards the branch, saw black, turned back, carried on straight (run 6 took the branch fully, so the route was different).
  - 17-21 s: 90 deg LEFT corner handled: brief black, turn on the spot, then a curve. SLOW_IN_TURNS fix confirmed.
  - 25.8-30 s: another left turn (about 125 deg) ending at the BLUE pad. Blue (5.0) and black floor (4.5) look the same in reflection mode, so on blue the follower thinks it lost the line and turns on the spot. Only RGB can tell them apart (blue 22 vs 1): step 5.
  - In the corner curves the reading stays about 10 for seconds (error about -5): P-only steers a little too weakly. Next test: KP 6.
- **Run 7 vs run 8 (identical settings):** different path at the first junction, error 3.7 vs 4.9. On a route with junctions the result depends on luck at the junction more than on KP.
  Decision: tune KP/KD on a route with corners but NO junctions (or junction branches covered), 2-3 runs per setting. Save files before F5 (or turn on File > Auto Save): F5 uploads the saved file only.
- **Sensor offset:** the colour sensor is about **80 mm ahead** of the robot's turning centre (`SENSOR_OFFSET` in config.py).
  Why corners were clumsy: when the sensor reaches a corner, the turning centre is still 8 cm before it, so turning on the spot swings the sensor in an 8 cm circle that only just touches the new line.
  Change: `CORNER_MOVE`. After 3 black readings in a row, drive on until the turning centre is where the line disappeared (80 mm minus what it already drove), then turn LEFT on the spot at 90 deg/s until the reading is back to about 15. Gives up after 270 deg. Each corner move is logged (mm driven, degrees turned). To be measured against runs 7-8.
- Run 9 (CORNER_MOVE, KP 4): 1281 mm in 30 s, error 4.6, 6 corner moves (8, 83, 10, 89, 122, 41 deg). **Overturns.**
  Trace: the spin stopped when the reading reached 15, but straight after, readings were 25-33 (once 55-57 on the yellow pad): the robot kept rotating (`robot.stop()` coasts, and at 8 cm out a few degrees = 1-2 cm sideways), so the sensor crossed the line and the follower had to turn back right.
  Change: hand over to the follower as soon as the reading rises to about 10.5 (FOUND_LEVEL), without stopping the motors. To be measured.
- Runs 10-13 (FOUND_LEVEL hand-over, KP 4), SENSOR_OFFSET varied in config.py:
| # | SENSOR_OFFSET | Drove | Avg abs(error) | Losses | Corner moves | Notes |
|---|---|---|---|---|---|---|
| 10 | 80 | 82 mm in 4.5 s | 7.0 | 1 | 0 | "line not found after 270 deg" (probably started off the line) |
| 11 | 80 | 1359 mm in 31 s | **4.2** | 6 | 6 (94, 29, 50, 77, 119, 37 deg) | best corner-move run; overturn fixed |
| 12 | about 50 | 1214 mm in 30 s | 4.6 | 11 | 8 | |
| 13 | 0 | 910 mm in 30 s | 5.8 | 27 | 22 (mostly 1-8 deg) | with no drive-on, nearly every dip onto black becomes a tiny on-the-spot turn: jerky and slow |
  Result: the measured 80 mm is best (lowest error, fewest losses, furthest). Keep SENSOR_OFFSET = 80.
  **Decision: SENSOR_OFFSET = 0 for now (safety).** With 80, near the yellow pad (C3/C4 are close to the north edge of the mat) the drive-on carries the robot to the edge of the table. Cost: jerkier corners (run 13). Revisit when the robot knows where it is on the map (then drive on only at corners that have room), or when the arena has more space around it.

## The arena (labelled photo: `arena_map_labeled.png`; top of photo = "north")
White masking-tape lines on a black floor. All junctions are T-junctions (3 ways).
(The first copy of the photo was mirrored left-right; fixed 2026-12-15.)
```
                    C3 ───[YELLOW]─── C4
                    │                 │
       C1 ──────── J4 ─── J3 ──────── J2 ─── J1 ──── start?
       │                  │                  │      (right edge,
       J5 ───[RED]─────── J8                 │       runs off the mat)
       │                  │                  │
       C2 ─[BLUE]──────── J6 ───[GREEN]───── J7
                                             │
                                             E1 (dead end)
```
- J = junction, C = corner, E = dead end. Pads sit ON the lines (the robot drives across them).
- The floor has shiny black tape seams (and black tape round the pads): check they don't read differently from the matte floor.
- Distances still to be measured (needed for step 7).

## Step 5: junctions with one sensor
**Key fact:** an edge follower only notices junction branches on the side it follows, and turns into them. Branches on the other side are invisible.
Example: heading WEST from the start on the right edge, J2 and J4 branch right (north, up to yellow) and pull the robot in; J1 and J3 branch left (south) and are never noticed. (Where the step 3 runs started wasn't recorded, so they can't be matched to junctions.)

**Plan: choose the edge per route section** (the map is known):
- turn right at the next junction -> follow the RIGHT edge (it turns in by itself)
- turn left -> follow the LEFT edge
- go straight past a branch -> follow the edge on the OTHER side from the branch
The robot needs to know when to switch edges: distance driven (step 2 calibration) + events it can feel (corners, junctions on the followed side, pads).

- `line_follower.py`: `FOLLOW_SIDE = "right"` / `"left"`. Left flips every steering direction, and the corner move turns right.
- **Run A (right edge, start heading west):** passed J1 ✅, but also passed J2 and J4 (expected: turn in) ❌. C1, C2, U-turn at blue, right at C2, right at J5 to red matched ✅.
  Trace: at J2 (224 mm) and J4 (580 mm) the sensor read FULL white (27-28) for about 0.1 s, the robot started turning right (14-20 deg), then saw black and the corner move turned it back left. Cause: same 8 cm offset. Turning on the spot swings the sensor back OUT of the branch.
  Junction signal: full white (>= 26) on the followed side. On the top line it appeared exactly at J2 and J4, nowhere else (J1/J3 are on the other side). Pads read higher (green 32, red 46, yellow 56).
  Also seen: about 33-45 s, readings 40-51 over and over with almost no progress (126 mm in 12 s): probably stuck rocking on the red pad (SLOW_IN_TURNS gives speed 0 at both extremes).
- Change: **junction move** (`JUNCTION_ACTION` "take" / "pass" / "off"). 4 readings of 26-30 in a row = junction (above 30 = pad, ignored for 100 mm). Undo the turn already started, then "take": drive on SENSOR_OFFSET (80) and turn exactly 90 deg; "pass": drive 60 mm straight across.
- config.py: `SENSOR_OFFSET = 80` is the physical fact again; the safety choice for corners is now `CORNER_DRIVE_ON = 0`.
- Take run (right edge, but robot facing EAST): took J1 (south) and J7 (west), then went round the green pad. Matches the rules for facing east; not logged (run stopped from VS Code). Still to do: one "take" run facing WEST (expect J2).
- Logging: header and every junction/corner move now written to follow_log.txt as they happen, so killed runs still leave a record. Stop runs with CENTER to also get the summary and trace.

## Plan for the mission (decided 2026-12-15)
The mission as a list of moves (START faces west):
| # | Leg | Edge | Action |
|---|---|---|---|
| 1 | START -> west | left | J1: take (south) |
| 2 | south | right | J7: take (west) |
| 3 | west | right | GREEN, then J6: take (north) |
| 4 | north | left (switch) | J8: take (west) |
| 5 | west | left | RED, then J5 (head-on): turns left (south) |
| 6 | south, C2, east | left | BLUE (must not look like a line end), then J6: take (north) |
| 7 | north | right (switch) | J8 not noticed, J3 (head-on): turns right (east) |
| 8 | east | left (switch) | J2: take (north) |
| 9 | north, C4, west | left | YELLOW: stop |
Only inside corners: no drive-on needed near the table edge (C4).
Missing pieces, done next: pad colours (RGB) and the edge switch. Then a route runner that drives this list.

## Step 5b: pad colours (RGB)
- `colors.py`: `classify(r, g, b)` names BLACK / WHITE / BLUE / RED / YELLOW / GREEN with simple rules from the step 1 RGB values (all 8 calibrated surfaces come out right).
- Pads have a black tape border in front of them, which the follower sees as "line lost".
- `pad_test.py`: drives 350 mm straight across a pad, logs the stretches it saw to pad_log.txt, every reading to pad_trace.csv.
- **Results (2026-12-15):** every pad named correctly across its whole length:
  | Pad | Named | Length seen | Avg RGB |
  |---|---|---|---|
  | Yellow | YELLOW | 141 mm (pad lies sideways: about 14.8 cm along the line) | (53, 45, 6) |
  | Red | RED | 94 mm (about 10.5 cm) | (46, 5, 0) |
  | Green | GREEN | 104 mm | (30, 53, 30) |
  | Blue | BLUE | 95 mm | (5, 10, 24) |
  - The line runs right up to each pad: no black gap on the robot's path (the black tape around pads is beside it).
  - At pad edges the sensor sees a mix for 1-4 mm (blips like GREEN at the edge of yellow). Believe a pad only after about 8 readings in a row of the same colour.
  - **Floor seams:** the black sheets are joined with clear tape (cellotape), which reads brighter than the matte black: RGB about (6-13, 10-18, 2-9) vs floor (4, 4, 1). Seams run right beside the middle line (J3-J8-J6) and along the red line (J5-J8). Measured on a seam (50 readings): **reflection 6.0** (floor 4.5, line edge 15, white 26); RGB (5, 10, 2) = BLACK. To the follower a seam is just black floor (below LOST_LEVEL 7.5): no risk of following the tape.

## Step 5c: edge switch
- `line_follower.py`: `switch_edge()` turns on the spot towards the line until the reading has gone up to white (22+) and back down to the edge (15), then follows the other edge. Gives up after 60 deg and turns back. Test knob `EDGE_SWITCH_EVERY_MM`.
- **Why:** the robot only notices junctions on the edge it follows, so the mission route must change edges (legs 4, 7, 8).
- **Test (top line from START facing west, every 200 mm, junctions off, 30 s):** 5 of 5 hops on the line worked (21-28 deg each, alternating sides). Sweep readings 15 -> 22-24 -> 15.
  - After every hop the robot points about 22 deg off the line, so the sensor runs onto black about 0.1 s later and a short corner move (8-11 deg) straightens it. Works, costs about 0.4 s. Possible improvement later: drive slowly for a few cm after a hop so the follower straightens up before reaching black.
  - 6th hop "failed" correctly: the robot had been pulled into J5 (left edge, junctions off) onto the RED pad; the sweep read 42-50 and found no far edge, so it turned back. **Rule for the route: never switch edges on a pad or at a junction.**
