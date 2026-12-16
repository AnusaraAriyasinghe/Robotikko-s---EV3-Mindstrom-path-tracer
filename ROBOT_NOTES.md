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
| 4 | Q-learning edge follower (after lesson 2 in `q_learning_lessons`) | Same measurements, compared with step 3. Keep the better one | done: Q (correction design, trained on the mat) beats P on E1 -> J1 |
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

## Step 5b part 2: pads in the follower
- `line_follower.py`: a reading above 30, or 3 "black" readings that a quick RGB check (`looks_blue`) says are BLUE, start a **pad crossing**: turn back to the heading it had while riding the edge (error < 3), switch to RGB, drive straight, name every reading. Leave after 5 non-pad readings in a row. Pad = colour seen at least 8 times. Logged as `PAD <colour> at ...`, with a beep; `pads seen:` at the end.
- `STOP_ON_PAD = "YELLOW"` stops as soon as yellow is confirmed (sensor about 8 mm onto the pad; the robot's body is still mostly before it, since the sensor is 80 mm ahead). To check: what does "stop inside yellow" mean in the rules?
- PC test with a pretend robot: red crossed and named, blue crossed (no U-turn), stop on yellow works.
- **Test 1 on the mat (bottom line from J7 heading west, right edge):** GREEN crossed (117 mm, 93 green readings) ✅, BLUE crossed (102 mm) with **no U-turn** ✅.
  - At J6 the reflection reached **31** (green reads 32-34): counted as a "bright" pad check, found no colour, drove 45 mm blind = an accidental "pass". J6 must be TAKEN in the mission (legs 3 and 6).
    Fix: after a bright reading, creep PAD_DECIDE_MM (12 mm) in RGB; no pad colour by then = white tape = junction: back up 12 mm and let the junction move decide. PC test: red = pad, blue = pad, bright J6 = junction (take: back 12, drive 80, turn 90). Not yet run on the robot.
  - After blue the robot followed with readings 20-22 (more on the white than on the edge) for 2.5 s, then lost the line near C2 and stopped after a 270 deg search. Cause not clear yet.
- **Test 1 again (after the J6 fix):** GREEN ✅ BLUE ✅, J6 no longer mistaken for a pad ✅.
  - After each pad the robot landed on BLACK beside the line (after green: 3 corner moves, "side-tracked"). A 3-4 deg heading error over a 10-15 cm pad moves the sensor 7-10 mm sideways.
    Change: `PAD_AIM_DEG = 4`: cross pads aimed 4 deg towards the line, so drift lands on the white (smooth) instead of black (line lost). To be measured.
  - **Both runs ended at about 920-950 mm, near C2:** after blue, readings 20-24 while steering right for about 2 s (turning into C2?), then black, and a 270 deg search never saw more than 9-10. Cause unknown; needs an eyewitness.
- **Test 1, 3rd run (PAD_AIM_DEG = 4):** GREEN crossed, and straight after it the robot was following again (readings 22-24, slightly on the white) with **no corner moves** ✅ (before: 3). Keep PAD_AIM_DEG = 4.
  - It then turned about 120 deg right in 44 cm: pulled north into J6 (junction moves were off, so that's luck again), so blue and C2 weren't reached.
  - Next test runs use `JUNCTION_ACTION = "pass"`, so J6 is crossed every time and the route is the same each run.
- **Test 2 (red line, west from J8, right edge, junctions off):** RED crossed and named correctly twice (west 116 mm, and back east 135 mm) ✅.
  - At J5 (red line meets the LEFT vertical line C1-J5-C2): corner moves, then it followed something reading only **10-11** for 3.4 s, then turned round and came back over red.
  - **Open:** the C2 stops (twice) were also on the left vertical line, where a 270 deg search never saw more than 9-10. Guess: the left vertical line's tape reads much darker than the others (about 10 instead of 26). To measure: sensor over the middle of that line (between J5 and C2), read over SSH.
- **Test 3 (stop on yellow), 1st try:** did NOT stop: the log header says `JUNCTION off`, so an older upload ran (without STOP_ON_PAD). YELLOW was named correctly on all 6 crossings (first one 164 mm = the long side). Without the stop it drove on to C4, lost the line, turned 139 deg and came back over yellow.
  - Start screen and log header now show STOP_ON_PAD, so the running settings can be checked before pressing CENTER.
  - Also seen again: after a pad, the robot rides on the white (reading 20-22) and loses the line at the next corner (C4 here, C2 before). Look at this after test 3.
- `STOP_INTO_PAD_MM = 30`: with STOP_ON_PAD, stop when the sensor is 30 mm past its first reading of that pad (was: as soon as confirmed, about 8 mm). PC test: stopped 31 mm into yellow.
- **Test 3 (stop on yellow, +30 mm), 2nd try:** ✅ `stopped on YELLOW`: about 10 mm of mixed edge readings, then 21 yellow readings, stopped with the sensor about 30 mm onto the pad. Following before it clean (error 1.9, no losses).

### Status after the pad tests
| Building block | Status |
|---|---|
| Follow either edge | ✅ |
| Pass a junction | ✅ |
| Take a junction | ✅ facing east; one run facing WEST still owed |
| Corners (outside) | ✅ jerky (CORNER_DRIVE_ON = 0 for table-edge safety) |
| Pads: name and cross (green, red, blue, yellow) | ✅ |
| Stop on yellow | ✅ |
| Edge switch | ✅ (small wobble after each hop) |
Open problems:
1. After a pad, the robot rides on the white (20-24) and loses the line at the next corner (C2 after blue twice, C4 after yellow once).
2. The left vertical line (C1-J5-C2) may read much darker than the others (followed something reading 10-11; search near C2 never saw more than 9-10). To measure.
Next: route runner (the mission list), after looking at the two open problems.

## Decision (2026-12-15): the competition map is NOT known in advance
The final run may be on a different, unseen map. So the robot must find its way itself (explore), not follow a hand-made route. What carries over to any map: line following (either edge), junction take/pass, corners, edge switch, pad colours/crossing, stop on yellow (re-run the sensor calibration and `pad_test` on a new mat). The route list above was for THIS map only.
Next: Q-learning line follower (step 4), then exploration (replaces the "route runner").

## Step 4: Q-learning line follower
- `qlearn.py` (shared): state = where the sensor is (error in 7 bands) x which way it's moving (to black / steady / to white) = 21 states. Actions = 7 turn rates (-60, -30, -12, 0, 12, 30, 60 deg/s; flipped for the left edge). Reward = 1 on the edge down to 0 far off, -10 when the line is lost. Standard Q-learning update, alpha 0.2, gamma 0.9.
- `q_sim_train.py` (PC): simple simulator (curvy 25 mm tape, sensor 80 mm ahead, blurred noisy readings, steering lag), 800 episodes in about 10 s, saves `q_start.dat`.
  - Learning: 0.7 s on the line at first -> about 50 s of 60 at the end.
  - Same 50 simulated lines, no exploring: **Q avg error 2.72, P (KP 4) 3.11; both lost 9/50** (curves too tight for +-60 deg/s at 60 mm/s; a limit of the test lines). 2000 episodes: same result.
  - Learned rule is sensible: black side -> steer left, white side -> steer right, on the edge -> straight / slight.
- `q_follower.py` (robot): loads `q_table.txt` (robot-learned) or else `q_start.dat`; episodes start with CENTER; learns while driving (EPSILON 0.1) and saves `q_table.txt` after each episode; logs to `q_log.txt`. `TRAIN = False` = measure only. `CONTROLLER = "P"` = plain P rule with the same speed/timing/measurements, for a fair comparison. Not run on the robot yet.
- Brick files: `q_start.dat` is uploaded by F5; `q_table.txt` / `q_log.txt` stay on the brick (.txt isn't uploaded). Delete `q_table.txt` on the brick to start over from the PC table.
- **Test stretch for step 4:** right vertical line from just above E1 north to J1 (right edge; J7's branch is on the left, so ignored). About 50 cm until the sensor reaches J1, where the episode ends ("lost the line" at about 480-500 mm = complete).
- **Stage 1a, P follower (KP 4, 60 mm/s, 30 ms steps):** 500 mm err 1.63 | 163 mm err 1.97 (lost early) | 479 mm err 1.50 | 497 mm err 1.21. **3 of 4 complete, avg error 1.45 on the complete runs.**
- **Stage 1b, PC table on the robot (MEASURE):** 4 of 4 lost the line after about 20 mm / 0.4 s (P: 3 of 4 complete). The table was far too jumpy (e.g. "bit white / steady" -> hard right 60 deg/s; P would steer about 10).
- **Why (found in the simulator):** the real robot reacts to readings about 2 steps (60 ms) old. With that delay the simulator reproduces the failure (table lost in 0.3-0.8 s) while P survives. The first simulator had no delay and too little noise.
  Calibrated simulator: readings 2 steps old, motors react at once, noise +-1.5 (P err about 2.3-2.6 on a straight, real 1.45; first table survives 0.8 s, real 0.4 s).
- **Experiments in the calibrated simulator (50 test lines each):**
  | Design | Result vs P |
  |---|---|
  | Q from zero, 7 raw turn rates (any curves, gentler actions, more episodes) | never learns: lost 50/50 |
  | Q started from the P rule, raw turn rates | learning made it WORSE: lost 50/50 (P 9/50 straight) |
  | + previous action in the state, 30 ms decisions | lost 50/50 |
  | + previous action, 90 ms decisions | better than P at 90 ms (35 vs 50 lost) but P at 90 ms is much worse than P at 30 ms |
  | **Q learns a correction on top of P** (turn = 4 x error + correction, 7 corrections -12..+12) | **safe (never falls apart), about equal to P**: curvy 18/50 lost err 4.66 vs P 21/50 err 5.29; straight 14/50 err 3.56 vs P 9/50 err 3.38 |
  Why raw Q fails: the result of an action shows up 2 decisions later, so it blames the wrong actions; and when the P action in a state sometimes ends in a loss, its value drops below untried actions (0) and the robot switches to a wild action.
- **Decision: correction design** (turn = 4 x error + a correction chosen by the Q-table). Implemented in qlearn.py / q_sim_train.py / q_follower.py. Q values start at 5 with "no correction" at 5.5, so the robot starts as plain P.
  - Calibrated simulator now: readings 2 steps old, motors instant, noise +-1.5, gentle curves; 2000 episodes, alpha 0.1, epsilon 0.2 -> 0.05.
  - The "which way is it moving" threshold was 1 point, but noise is +-1.5, so that half of the state was mostly random. `TREND_STEP = 2.5` (smoothing readings instead made it worse: more delay).
  - Simulator result, 4 training starts: about EQUAL to P (curvy lost 17/21/21/25 vs P 21; straight 9/9/11/8 vs P 9). The saved q_start.dat is from the start that did 17 vs 21 on curves. P seems close to the best possible in the simulator; the real robot is easier (P err 1.45 vs about 3.3 simulated), so real training may still find something.
  - Next: stage 1b again (Q, MEASURE) on E1 -> J1, then stage 2 (train on the mat), stage 3 (measure). Keep Q only if it beats P (3 of 4 complete, err 1.45).
- **Stage 1b again (correction design, PC table, MEASURE) on E1 -> J1:** 504 / 496 / 491 / 506 mm, err 2.91 / 3.08 / 3.02 / 3.06. **4 of 4 complete** (P: 3 of 4) but **error about 3.0** (P: 1.45), reward 185-192 per run (P: 217-233). More reliable, but wobblier: the simulator's corrections don't suit the real robot. Next: stage 2, train on the mat.
- **Stage 2, training on the mat (E1 -> J1, epsilon 0.1, 17 episodes):** all 17 complete. Error fell steadily: episodes 1-5 err 1.80-2.03, 6-10 1.58-1.89, 11-15 1.22-1.48, 16-17 1.33-1.37; reward 210 -> 214-231. Learned table saved on the brick as q_table.txt. Next: stage 3 (MEASURE, 4 runs) vs P (3 of 4, err 1.45).
- **Stage 3, trained Q (MEASURE, table from q_table.txt):** 469 / 463 / 466 / 466 mm, err 1.29 / 1.26 / 1.25 / 1.22, reward per step about 0.84.
  | | Complete | Avg error | Spread |
  |---|---|---|---|
  | P | 3 of 4 | 1.45 (complete runs) | 1.21-1.97 |
  | Q, PC table only | 4 of 4 | 3.02 | 2.91-3.08 |
  | **Q, trained on the mat (17 episodes)** | **4 of 4** | **1.26** | **1.22-1.29** |
  **Decision: keep Q-learning** (about 13% less error than P, no early losses, much more consistent). Caveats: 4 runs each, one straight stretch, 60 mm/s; check on curves and at 80 mm/s when it goes into the full follower.
  - Trained table backed up in the project as `q_table_trained.dat` (the brick's copy is q_table.txt).

## Step 4b: Q steering in the full follower
- `line_follower.py`: `STEERING = "Q"` uses the learned table (P + correction) instead of plain P. Detection (junctions, pads, line ends) still runs every loop (about 13 ms); Q decides every 30 ms and holds the turn in between, as in training. Q's state is reset after every move. Table: q_table.txt on the brick, else q_table_trained.dat. Only used here, not trained.
- PC test with a pretend robot (Q steering): red and blue crossed, bright junction taken. Not yet run on the robot.
- Plan: (1) E1 -> J1 at 60 mm/s, should match q_follower (err 1.26); (2) the same at 80 mm/s, Q vs P; (3) a route with corners and pads.
