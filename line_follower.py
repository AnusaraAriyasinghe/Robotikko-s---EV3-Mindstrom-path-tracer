"""
Step 3: PID edge follower (baseline). The robot DRIVES in this program.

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

Edge switch (EDGE_SWITCH_EVERY_MM, for testing):
  Turn on the spot towards the line: the sensor sweeps across the white
  (reading goes up to about 26) and stops at the far edge (back down to about
  15). From then on the OTHER edge is followed; the follower straightens the
  robot up. If the far edge isn't found within SWITCH_MAX_DEG, it turns back.
  For testing, EDGE_SWITCH_EVERY_MM > 0 switches every that many mm.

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

# ---- Tuning knobs: change these between runs ----
FOLLOW_SIDE = "right"   # "right" or "left": which edge of the white line to follow
SPEED = 80          # mm/s forward. Start slow; speed up once it follows well.
KP = 4.0            # deg/s of turning per point of error
KD = 0.0            # switched off for the first runs
SLOW_IN_TURNS = True  # slow down when the error is big (sharp corners)
CORNER_MOVE = True  # line lost: drive on CORNER_DRIVE_ON, then turn on the spot to find it
JUNCTION_ACTION = "off"    # "take", "pass" or "off": what to do at a branch on the followed side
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
JUNCTION_LEVEL = config.WHITE_REFLECTION   # 26: full white = branch on the followed side
JUNCTION_READINGS = 4   # this many full-white readings in a row = junction (about 50 ms)
PAD_LEVEL = 30          # above this it's a pad, not the white tape
PAD_IGNORE_MM = 100     # after seeing a pad, no junction checks for this far
PASS_MM = 60            # "pass": drive this far straight across the branch (tape is about 25-30 mm wide)
SWITCH_WHITE = 22       # edge switch: the sensor has reached the white when the reading gets this high
SWITCH_MAX_DEG = 60     # edge switch: give up (and turn back) if the far edge isn't found by then
SWITCH_TURN_RATE = 45   # deg/s, slower than the search so the far edge isn't overshot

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


def side_name():
    return "right" if SIDE == 1 else "left"


def log(text):
    print(text)
    with open("follow_log.txt", "a") as f:
        f.write(text + "\n")


while True:
    show(["Line follower", "edge: " + FOLLOW_SIDE, "junction: " + JUNCTION_ACTION,
          "KP {}  KD {}".format(KP, KD), "", "CENTER = go",
          "refl now {}".format(color.reflection())])
    # Wait for CENTER, updating the live reading so you can place the robot.
    if Button.CENTER in ev3.buttons.pressed():
        while Button.CENTER in ev3.buttons.pressed():
            wait(10)
        break
    wait(150)

show(["Running...", "", "CENTER = stop"])
# Written now (not only at the end), so a run that is killed still leaves a record.
log("--- EDGE {} JUNCTION {} SPEED {} KP {} KD {} TARGET {:.1f} SLOW_IN_TURNS {} CORNER_MOVE {} CORNER_DRIVE_ON {}".format(
    FOLLOW_SIDE, JUNCTION_ACTION, SPEED, KP, KD, TARGET, SLOW_IN_TURNS, CORNER_MOVE, config.CORNER_DRIVE_ON))
if EDGE_SWITCH_EVERY_MM > 0:
    log("  edge switch test: every {} mm".format(EDGE_SWITCH_EVERY_MM))
watch = StopWatch()
last_error = 0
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

while watch.time() < MAX_SECONDS * 1000:
    if Button.CENTER in ev3.buttons.pressed():
        stop_reason = "CENTER pressed"
        break

    reading = color.reflection()
    # Coloured pads (yellow 56, red 46, green 32) are brighter than the white
    # line. Treat anything brighter than white as plain white, so a pad causes
    # a normal correction instead of a wild spin.
    error = min(reading, config.WHITE_REFLECTION) - TARGET
    turn = SIDE * (KP * error + KD * (error - last_error))
    speed = SPEED
    if SLOW_IN_TURNS:
        # error 0 -> full speed, error MAX_ERROR or more -> stop and turn on the spot
        speed = SPEED * max(0, 1 - abs(error) / MAX_ERROR)
    robot.drive(speed, turn)
    last_error = error
    trace.append((watch.time(), reading, int(turn), int(speed), "F"))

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
        continue

    # ---- corner move: line really gone? ----
    if reading < LOST_LEVEL:
        black_count += 1
        if black_count == 1:
            black_start_mm = robot.distance()
    else:
        black_count = 0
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
#       J = start of a junction move, S = edge switch
show(["Saving trace..."])
with open("follow_trace.csv", "w") as f:
    f.write("ms,reading,turn,speed,mode\n")
    for row in trace:
        f.write("{},{},{},{},{}\n".format(*row))

show(["Stopped:", stop_reason, "", "{:.1f} s".format(seconds),
      "lost {} times".format(lost_count)])
ev3.speaker.beep()
wait(3000)
