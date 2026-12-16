"""
Step 3: PID edge follower (baseline). The robot DRIVES in this program.
Step 4: with STEERING = "Q" the steering comes from the Q-learning table
(P rule + learned correction, see qlearn.py) instead of plain P.

How it works:
  The colour sensor sits over the RIGHT EDGE of the white line, half on white,
  half on black. There the reflection is about TARGET (halfway between black
  and white).
    - reading HIGHER than TARGET -> sensor is too far onto the white line
      -> the robot has drifted left -> steer RIGHT
    - reading LOWER than TARGET  -> sensor is too far onto the black floor
      -> the robot has drifted right -> steer LEFT
  error = reading - TARGET, and the turn rate is:
      turn = KP * error  +  KD * (how fast the error is changing)
  KP ("P" = proportional): steer harder the further off the edge we are.
  KD ("D" = derivative):   steer against fast changes, to stop wobbling.
  (The "I" part is left out for now. Edge followers rarely need it.)

Which edge (FOLLOW_SIDE):
  "right" = as described above. "left" = the sensor rides the LEFT edge and
  every direction flips (more white -> steer LEFT). The robot only notices
  junction branches on the side it follows, and turns into them:
    want to turn right at the next junction -> follow the right edge
    want to turn left                       -> follow the left edge
    want to go straight past a branch       -> follow the OTHER edge

Corner move (CORNER_MOVE):
  The sensor is SENSOR_OFFSET (8 cm) ahead of the point the robot turns
  around. When the line disappears (sensor sees only black), the corner is
  under the SENSOR, not under the robot. So the robot drives on (up to
  CORNER_DRIVE_ON in config.py; ideally = SENSOR_OFFSET, so the turning centre
  is over that spot), then turns on the spot towards the line
  until the sensor finds the edge again. (Following the RIGHT edge, the line
  always disappears to the LEFT: left corners, line ends, drifting off to the
  right. Following the LEFT edge, everything is mirrored: it turns RIGHT.)

Junction move (JUNCTION_ACTION):
  A branch on the followed side shows up as FULL white (26-30) for a moment.
  Turning on the spot there fails (the turning centre is 8 cm behind the
  sensor, so the sensor swings back out of the branch). So after
  JUNCTION_READINGS full-white readings in a row, the robot undoes the bit it
  has turned, then:
    "take": drives on SENSOR_OFFSET (turning centre now at the branch), turns
            exactly 90 deg towards the followed side, and carries on following.
    "pass": drives PASS_MM straight across the branch, and carries on.
    "off":  does nothing special (old behaviour).
  Readings above PAD_LEVEL mean a pad (green 32, red 46, yellow 56), not a
  junction: junction checks pause for PAD_IGNORE_MM after seeing one.

Pads (checkpoints):
  A reading above PAD_LEVEL (green 32, red 46, yellow 56), or "black" that a
  quick RGB check says is BLUE (blue looks black in reflection mode), starts a
  pad crossing: turn back to the heading the robot had while it was riding the
  edge, switch the sensor to RGB, drive STRAIGHT across while naming every
  reading (colors.py), until PAD_EXIT_READINGS non-pad readings in a row. The
  pad is the colour seen at least PAD_MIN_READINGS times (edge blips ignored).
  STOP_ON_PAD = "YELLOW" stops ON that pad (the mission ends inside yellow).
  A junction can also read just over 30 (J6 read 31; green reads 32-34), so
  after a bright reading the robot first creeps PAD_DECIDE_MM in RGB: if no pad
  colour shows up it's the white tape, i.e. a junction. It backs up and the
  junction move decides (take / pass / off).

Edge switch (EDGE_SWITCH_EVERY_MM, for testing):
  Turn on the spot towards the line: the sensor sweeps across the white
  (reading goes up to about 26) and stops at the far edge (back down to about
  15). From then on the OTHER edge is followed; the follower straightens the
  robot up. If the far edge isn't found within SWITCH_MAX_DEG, it turns back.
  For testing, EDGE_SWITCH_EVERY_MM > 0 switches every that many mm.

Steering (STEERING):
  "P": turn = KP x error (+ KD part), recalculated every loop (about 13 ms).
  "Q": turn = P rule + the correction the learned table picks for the state.
       The table was trained with one decision every 30 ms, so Q decides
       every Q_STEP_MS and holds the turn in between (detection of junctions,
       pads and line ends still runs every loop). The table is only USED here;
       training happens in q_follower.py. Loaded from q_table.txt (learned on
       the brick) or else q_table_trained.dat (the copy in the project).

How to use:
  Put the robot on a straight part of the line with the sensor on the edge
  given by FOLLOW_SIDE. Press CENTER to start, CENTER again to stop.
  It also stops by itself after MAX_SECONDS, or if it can't find the line.
  Results are printed and saved on the brick in follow_log.txt.
"""
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Button
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch
import config
import colors
import qlearn

# ---- Tuning knobs: change these between runs ----
FOLLOW_SIDE = "right"   # "right" or "left": which edge of the white line to follow
STEERING = "Q"          # "Q" = learned Q-table (P + correction), "P" = plain P (KP, KD below)
SPEED = 60          # mm/s forward. Start slow; speed up once it follows well.
KP = 4.0            # deg/s of turning per point of error
KD = 0.0            # switched off for the first runs
SLOW_IN_TURNS = True  # slow down when the error is big (sharp corners)
CORNER_MOVE = True  # line lost: drive on CORNER_DRIVE_ON, then turn on the spot to find it
JUNCTION_ACTION = "pass"   # "take", "pass" or "off": what to do at a branch on the followed side
STOP_ON_PAD = "YELLOW"     # "" = never stop on a pad, or e.g. "YELLOW": stop on that pad
STOP_INTO_PAD_MM = 30      # stop when the sensor is this far onto that pad (from its first reading of it)
EDGE_SWITCH_EVERY_MM = 0   # TEST: > 0 hops to the other edge every this many mm (0 = never)
LOOP_MS = 10        # time between readings
MAX_SECONDS = 30     # safety: stop after this long

TARGET = (config.BLACK_REFLECTION + config.WHITE_REFLECTION) / 2   # about 15
MAX_ERROR = TARGET - config.BLACK_REFLECTION  # error when fully on black, about 11
LOST_LEVEL = config.BLACK_REFLECTION + 3    # below this = only black floor
LOST_STOP_MS = 3000                         # without CORNER_MOVE: stop if lost this long
CONFIRM_READINGS = 3    # this many black readings in a row = line really gone
SEARCH_TURN_RATE = 90   # deg/s when turning on the spot to find the line
SEARCH_MAX_DEG = 270    # give up if the line isn't found within this turn
FOUND_LEVEL = LOST_LEVEL + 3   # about 10.5: sensor starts to see the line again.
                               # The follower takes over from here, without stopping,
                               # so the turn blends into following instead of overshooting.
# +1 for the right edge, -1 for the left edge. Multiplying by SIDE flips every
# steering direction (positive turn = right, negative = left).
SIDE = 1 if FOLLOW_SIDE == "right" else -1
Q_STEP_MS = 30          # Q decides every 30 ms, as in training
q_table = None
q_source = "-"
if STEERING == "Q":
    q_table = qlearn.QTable()
    for path in ("q_table.txt", "q_table_trained.dat"):
        if q_table.load(path):
            q_source = path
            break
    else:
        STEERING = "P"          # no table found: fall back to plain P
        q_source = "none found, using P"
JUNCTION_LEVEL = config.WHITE_REFLECTION   # 26: full white = branch on the followed side
JUNCTION_READINGS = 4   # this many full-white readings in a row = junction (about 50 ms)
PAD_LEVEL = 30          # above this it's a pad, not the white tape
PAD_IGNORE_MM = 100     # after seeing a pad, no junction checks for this far
PASS_MM = 60            # "pass": drive this far straight across the branch (tape is about 25-30 mm wide)
SWITCH_WHITE = 22       # edge switch: the sensor has reached the white when the reading gets this high
SWITCH_MAX_DEG = 60     # edge switch: give up (and turn back) if the far edge isn't found by then
SWITCH_TURN_RATE = 45   # deg/s, slower than the search so the far edge isn't overshot
PAD_MIN_READINGS = 8    # a pad colour must be seen this often to count (edge blips are 1-4)
PAD_EXIT_READINGS = 5   # this many non-pad readings in a row = off the far side of the pad
PAD_MAX_MM = 220        # never drive blind further than this (yellow is about 150 mm long)
EDGE_OK_ERROR = 3       # while abs(error) is below this, remember the heading (riding the edge)
PAD_DECIDE_MM = 12      # bright reading: creep this far in RGB; no pad colour by then = junction
BRIGHT_IGNORE_MS = 500  # junctions off: ignore bright readings this long after deciding "junction"
PAD_AIM_DEG = 4         # cross pads aimed this much TOWARDS the line, so any drift lands on the
                        # white (smooth correction) instead of the black (line lost)

ev3 = EV3Brick()
color = ColorSensor(config.COLOR_SENSOR_PORT)
robot = DriveBase(Motor(config.LEFT_MOTOR_PORT), Motor(config.RIGHT_MOTOR_PORT),
                  config.WHEEL_DIAMETER, config.AXLE_TRACK)
# Speeds for robot.straight() in the corner move:
# straight speed, straight acceleration, turn rate, turn acceleration
robot.settings(SPEED, 200, SEARCH_TURN_RATE, 300)


def show(lines):
    ev3.screen.clear()
    for line in lines:
        ev3.screen.print(line)


def wait_center():
    while Button.CENTER not in ev3.buttons.pressed():
        wait(10)
    while Button.CENTER in ev3.buttons.pressed():
        wait(10)


def corner_move(black_start_mm):
    """Drive on until the turning centre is where the line disappeared, then
    turn on the spot (towards the line) until the sensor starts to see it again.
    The motors are NOT stopped at the end: the follower takes over at once.
    Returns (mm driven, degrees turned), or None if the line wasn't found."""
    travelled = robot.distance() - black_start_mm   # already driven since the line went
    forward = max(0, config.CORNER_DRIVE_ON - travelled)
    robot.stop()
    robot.straight(forward)
    start_angle = robot.angle()
    search_turn = -SIDE * SEARCH_TURN_RATE  # right edge: turn left; left edge: turn right
    robot.drive(0, search_turn)
    while True:
        reading = color.reflection()
        trace.append((watch.time(), reading, search_turn, 0, "C"))
        if reading >= FOUND_LEVEL:
            return forward, abs(robot.angle() - start_angle)
        if abs(robot.angle() - start_angle) > SEARCH_MAX_DEG:
            robot.stop()
            return None
        wait(5)


def junction_move(white_start_mm, white_start_angle):
    """A branch on the followed side. Undo the turn started since the white
    began, then take the branch (drive on SENSOR_OFFSET, turn 90 deg) or pass it
    (drive PASS_MM straight). Returns (mm driven, degrees undone)."""
    trace.append((watch.time(), color.reflection(), 0, 0, "J"))
    robot.stop()
    undo = white_start_angle - robot.angle()
    robot.turn(undo)                       # back to the heading we had on the line
    travelled = robot.distance() - white_start_mm
    if JUNCTION_ACTION == "take":
        forward = max(0, config.SENSOR_OFFSET - travelled)
        robot.straight(forward)            # turning centre is now at the branch
        robot.turn(SIDE * 90)              # right edge: turn right; left edge: turn left
    else:
        forward = PASS_MM
        robot.straight(forward)            # across the branch, without looking
    return forward, undo


def switch_edge():
    """Hop the sensor across the line to the other edge. Returns the degrees
    turned, or None if the far edge wasn't found (then the old edge is kept)."""
    global SIDE
    robot.stop()
    start_angle = robot.angle()
    rate = -SIDE * SWITCH_TURN_RATE        # towards the line: right edge -> turn left
    robot.drive(0, rate)
    seen_white = False
    while True:
        reading = color.reflection()
        trace.append((watch.time(), reading, int(rate), 0, "S"))
        if reading >= SWITCH_WHITE:
            seen_white = True
        if seen_white and reading <= TARGET:
            SIDE = -SIDE                   # now on the other edge
            return abs(robot.angle() - start_angle)
        if abs(robot.angle() - start_angle) > SWITCH_MAX_DEG:
            robot.stop()
            robot.turn(start_angle - robot.angle())   # back to where we started
            return None
        wait(5)


def looks_blue():
    """Quick RGB check when the reflection says black: is it the blue pad?"""
    color.rgb()                            # first reading after a mode switch can be old
    blue = 0
    for i in range(3):
        if colors.classify(*color.rgb()) == "BLUE":
            blue += 1
        wait(5)
    color.reflection()                     # back to reflection mode
    return blue >= 2


def cross_pad(sure=False):
    """Drive straight across a pad in RGB mode, naming every reading.
    sure=False (after a bright reading): if no pad colour shows up within
    PAD_DECIDE_MM, it's the white tape (a junction): back up, return "junction".
    Returns (pad colour or None or "junction", mm driven, True if it stopped ON STOP_ON_PAD)."""
    robot.stop()
    if edge_angle is not None and abs(edge_angle - robot.angle()) <= 30:
        # straighten up as on the line, then aim a little towards the line
        # (towards the line = left for the right edge, right for the left edge)
        robot.turn(edge_angle - robot.angle() - SIDE * PAD_AIM_DEG)
    color.rgb()                            # first reading after a mode switch can be old
    start_mm = robot.distance()
    counts = {}
    not_pad = 0
    stopped = False
    stop_pad_start = None                  # robot.distance() at the first STOP_ON_PAD reading
    robot.drive(SPEED, 0)
    while True:
        r, g, b = color.rgb()
        name = colors.classify(r, g, b)
        trace.append((watch.time(), r + g + b, 0, SPEED, "P" + name[0]))
        travelled = robot.distance() - start_mm
        most = 0
        for k in counts:
            most = max(most, counts[k])
        if name in colors.PADS:
            counts[name] = counts.get(name, 0) + 1
            not_pad = 0
            if name == STOP_ON_PAD and stop_pad_start is None:
                stop_pad_start = robot.distance()
            # Confirmed (enough readings) AND far enough onto it: stop.
            if (STOP_ON_PAD and counts.get(STOP_ON_PAD, 0) >= PAD_MIN_READINGS
                    and robot.distance() - stop_pad_start >= STOP_INTO_PAD_MM):
                robot.stop()
                stopped = True
                break
        else:
            not_pad += 1
            # Leave once we're past a real pad, or after 40 mm if no pad showed up.
            if not_pad >= PAD_EXIT_READINGS and (most >= PAD_MIN_READINGS or travelled > 40):
                break
        if not sure and travelled >= PAD_DECIDE_MM and most < 3:
            robot.stop()
            robot.straight(-travelled)     # back to where the bright reading was
            color.reflection()             # back to reflection mode
            return "junction", 0, False
        if travelled > PAD_MAX_MM:
            break
        wait(5)
    color.reflection()                     # back to reflection mode for following
    best = None
    for k in counts:
        if counts[k] >= PAD_MIN_READINGS and (best is None or counts[k] > counts[best]):
            best = k
    return best, robot.distance() - start_mm, stopped


def reset_q():
    """After a move (junction, corner, pad, switch): start Q's state afresh."""
    global q_prev_error, q_next_ms
    q_prev_error = 0.0
    q_next_ms = 0


def side_name():
    return "right" if SIDE == 1 else "left"


def log(text):
    print(text)
    with open("follow_log.txt", "a") as f:
        f.write(text + "\n")


while True:
    show(["Line follower", "edge: " + FOLLOW_SIDE + "  steer: " + STEERING, "junction: " + JUNCTION_ACTION,
          "stop on: " + (STOP_ON_PAD + " +{}mm".format(STOP_INTO_PAD_MM) if STOP_ON_PAD else "-"),
          "KP {}  KD {}".format(KP, KD), "CENTER = go",
          "refl now {}".format(color.reflection())])
    # Wait for CENTER, updating the live reading so you can place the robot.
    if Button.CENTER in ev3.buttons.pressed():
        while Button.CENTER in ev3.buttons.pressed():
            wait(10)
        break
    wait(150)

show(["Running...", "", "CENTER = stop"])
# Written now (not only at the end), so a run that is killed still leaves a record.
log("--- EDGE {} STEERING {} (table {}) JUNCTION {} STOP_ON_PAD {} SPEED {} KP {} KD {} TARGET {:.1f} SLOW_IN_TURNS {} CORNER_MOVE {} CORNER_DRIVE_ON {}".format(
    FOLLOW_SIDE, STEERING, q_source, JUNCTION_ACTION, STOP_ON_PAD or "-", SPEED, KP, KD, TARGET, SLOW_IN_TURNS, CORNER_MOVE, config.CORNER_DRIVE_ON))
if EDGE_SWITCH_EVERY_MM > 0:
    log("  edge switch test: every {} mm".format(EDGE_SWITCH_EVERY_MM))
watch = StopWatch()
last_error = 0
q_prev_error = 0.0      # Q: the error at the previous decision (for "which way is it moving")
q_next_ms = 0           # Q: time of the next decision
q_turn = 0              # Q: the turn decided last, held until the next decision
loops = 0
error_sum = 0           # to work out the average size of the error
lost_ms = 0             # total time with the sensor only on black
lost_since = None       # when the current "lost" spell started
lost_count = 0          # how many times it lost the line
stop_reason = "time up"
trace = []              # one row per loop: time, reading, turn, speed, mode
black_count = 0         # black readings in a row
black_start_mm = 0      # robot.distance() when the current black spell started
corners = []            # one entry per corner move: (time s, mm driven, degrees turned)
white_count = 0         # full-white readings in a row
white_start_mm = 0      # robot.distance() when the current full-white spell started
white_start_angle = 0   # robot.angle() then
pad_until_mm = -1       # no junction checks until robot.distance() passes this
junctions = []          # one entry per junction move: (time s, distance mm, mm driven, degrees undone)
last_switch_mm = 0      # robot.distance() at the last edge switch
edge_angle = None       # robot.angle() the last time the sensor was riding the edge nicely
pads_seen = []          # one entry per pad: (time s, distance mm, colour)
check_pad = False       # set when a pad crossing should start (bright reading, or blue)
pad_is_sure = False     # True when RGB already said BLUE (no need to decide pad / junction)
bright_ignore_until = -1  # watch.time() until which bright readings are ignored

while watch.time() < MAX_SECONDS * 1000:
    if Button.CENTER in ev3.buttons.pressed():
        stop_reason = "CENTER pressed"
        break

    reading = color.reflection()
    # Coloured pads (yellow 56, red 46, green 32) are brighter than the white
    # line. Treat anything brighter than white as plain white, so a pad causes
    # a normal correction instead of a wild spin.
    error = min(reading, config.WHITE_REFLECTION) - TARGET
    if STEERING == "Q":
        if watch.time() >= q_next_ms:
            q_turn = qlearn.turn_of(error, q_table.best(qlearn.state_of(error, q_prev_error)))
            q_prev_error = error
            q_next_ms = watch.time() + Q_STEP_MS
        turn = SIDE * q_turn
    else:
        turn = SIDE * (KP * error + KD * (error - last_error))
    speed = SPEED
    if SLOW_IN_TURNS:
        # error 0 -> full speed, error MAX_ERROR or more -> stop and turn on the spot
        speed = SPEED * max(0, 1 - abs(error) / MAX_ERROR)
    robot.drive(speed, turn)
    last_error = error
    trace.append((watch.time(), reading, int(turn), int(speed), "F"))
    if abs(error) < EDGE_OK_ERROR:
        edge_angle = robot.angle()         # heading while riding the edge nicely

    # ---- pad: bright (green / red / yellow) ----
    if reading > PAD_LEVEL and watch.time() > bright_ignore_until:
        check_pad = True
    if check_pad:
        check_pad = False
        at_mm = robot.distance()
        name, mm, stopped = cross_pad(pad_is_sure)
        pad_is_sure = False
        if name == "junction":
            # White tape, not a pad: a junction on the followed side.
            if JUNCTION_ACTION != "off":
                result = junction_move(robot.distance(), robot.angle())
                junctions.append((watch.time() / 1000, at_mm, result[0], result[1]))
                log("  JUNCTION at {:.1f} s, {} mm from start: {} (bright, undid {} deg, drove {} mm)".format(
                    watch.time() / 1000, at_mm, JUNCTION_ACTION, result[1], result[0]))
            else:
                bright_ignore_until = watch.time() + BRIGHT_IGNORE_MS
                log("  bright at {:.1f} s, {} mm: white tape (junction), not a pad".format(
                    watch.time() / 1000, at_mm))
            white_count = 0
            black_count = 0
            last_error = 0
            reset_q()
            continue
        if name is None:
            log("  pad check at {:.1f} s, {} mm: no pad colour (crossed {} mm)".format(
                watch.time() / 1000, at_mm, mm))
        else:
            pads_seen.append((watch.time() / 1000, at_mm, name))
            log("  PAD {} at {:.1f} s, {} mm (crossed {} mm)".format(
                name, watch.time() / 1000, at_mm, mm))
            ev3.speaker.beep()
        if stopped:
            stop_reason = "stopped on " + STOP_ON_PAD
            break
        pad_until_mm = robot.distance() + PAD_IGNORE_MM   # pad edge blips aren't junctions
        white_count = 0
        black_count = 0
        last_error = 0
        reset_q()
        continue

    # ---- edge switch test ----
    if EDGE_SWITCH_EVERY_MM > 0 and robot.distance() - last_switch_mm >= EDGE_SWITCH_EVERY_MM:
        degrees = switch_edge()
        last_switch_mm = robot.distance()
        if degrees is None:
            log("  EDGE SWITCH at {:.1f} s FAILED (far edge not found), still {}".format(
                watch.time() / 1000, side_name()))
        else:
            log("  EDGE SWITCH at {:.1f} s, {} mm: now {} edge (turned {} deg)".format(
                watch.time() / 1000, robot.distance(), side_name(), degrees))
        white_count = 0
        black_count = 0
        last_error = 0
        reset_q()
        continue

    # ---- junction move: a branch on the followed side? ----
    if reading > PAD_LEVEL:
        pad_until_mm = robot.distance() + PAD_IGNORE_MM   # a pad, not a junction
        white_count = 0
    elif JUNCTION_LEVEL <= reading and robot.distance() > pad_until_mm:
        white_count += 1
        if white_count == 1:
            white_start_mm = robot.distance()
            white_start_angle = robot.angle()
    else:
        white_count = 0
    if JUNCTION_ACTION != "off" and white_count >= JUNCTION_READINGS:
        at_mm = robot.distance()
        result = junction_move(white_start_mm, white_start_angle)
        junctions.append((watch.time() / 1000, at_mm, result[0], result[1]))
        log("  JUNCTION at {:.1f} s, {} mm from start: {} (undid {} deg, drove {} mm)".format(
            watch.time() / 1000, at_mm, JUNCTION_ACTION, result[1], result[0]))
        white_count = 0
        black_count = 0
        last_error = 0
        reset_q()
        continue

    # ---- corner move: line really gone? ----
    if reading < LOST_LEVEL:
        black_count += 1
        if black_count == 1:
            black_start_mm = robot.distance()
    else:
        black_count = 0
    if black_count == CONFIRM_READINGS:   # once per black spell
        robot.stop()
        if looks_blue():                   # blue pad, not the end of the line
            check_pad = True
            pad_is_sure = True
            black_count = 0
            continue
    if CORNER_MOVE and black_count >= CONFIRM_READINGS:
        result = corner_move(black_start_mm)
        if result is None:
            stop_reason = "line not found after {} deg".format(SEARCH_MAX_DEG)
            break
        corners.append((watch.time() / 1000, result[0], result[1]))
        log("  corner move at {:.1f} s: drove on {} mm, turned {} deg".format(
            watch.time() / 1000, result[0], result[1]))
        # The line is found again: end this "lost" spell (started in the bookkeeping below).
        if lost_since is not None:
            lost_ms += watch.time() - lost_since
            lost_since = None
        black_count = 0
        last_error = 0
        reset_q()
        continue

    # ---- bookkeeping for the results ----
    loops += 1
    error_sum += abs(error)
    now = watch.time()
    if reading < LOST_LEVEL:
        if lost_since is None:
            lost_since = now
            lost_count += 1
        elif now - lost_since > LOST_STOP_MS:
            stop_reason = "lost the line"
            break
    elif lost_since is not None:
        lost_ms += now - lost_since
        lost_since = None

    wait(LOOP_MS)

robot.stop()
seconds = watch.time() / 1000
if lost_since is not None:
    lost_ms += watch.time() - lost_since

log("ran {:.1f} s, drove {} mm, stopped because: {}".format(
    seconds, robot.distance(), stop_reason))
log("average |error| {:.1f}, lost the line {} times ({:.1f} s in total), {:.1f} ms per loop".format(
    error_sum / max(loops, 1), lost_count, lost_ms / 1000, watch.time() / max(loops, 1)))
# Save the trace of the LAST run (overwritten each time) for a closer look on the PC.
# mode: F = following the line, C = corner move (turning on the spot to find it),
#       J = start of a junction move, S = edge switch,
#       P? = crossing a pad: reading column is R+G+B, second letter = colour name
#            (PB = BLACK or BLUE, PW = WHITE, PG = GREEN, PR = RED, PY = YELLOW)
show(["Saving trace..."])
with open("follow_trace.csv", "w") as f:
    f.write("ms,reading,turn,speed,mode\n")
    for row in trace:
        f.write("{},{},{},{},{}\n".format(*row))

log("pads seen: " + (", ".join([p[2] for p in pads_seen]) or "none"))
show(["Stopped:", stop_reason, "", "{:.1f} s".format(seconds),
      "pads: " + " ".join([p[2][0] for p in pads_seen])])
ev3.speaker.beep()
wait(3000)
