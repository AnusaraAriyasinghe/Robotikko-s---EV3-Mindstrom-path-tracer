"""
Step 4, stage 2: the Q-learning line follower ON THE ROBOT. The robot DRIVES.
Correction design (see qlearn.py): turn = P rule + a correction the table picks.

It starts from the table learned on the PC (q_start.dat, made by
q_sim_train.py) and keeps learning on the real mat. After every episode the
table is saved on the brick as q_table.txt and loaded again next time, so
learning carries on across runs. (To start over from the PC table, delete
q_table.txt on the brick.)

One EPISODE = place the robot on the line (sensor on the FOLLOW_SIDE edge),
press CENTER, it follows until it loses the line, EPISODE_SECONDS pass, or you
press CENTER. Then put it back on the line and press CENTER for the next one.
DOWN = quit.

TRAIN = True:  explores a little (EPSILON: a random correction now and then)
               and learns after every step. P underneath keeps it on the line.
TRAIN = False: no exploring, no learning: use this to MEASURE it.
CONTROLLER = "P": steer with the plain P rule only (no correction), with
               exactly the same speed, timing and measurements: the fair
               comparison. (Nothing is learned or saved in this mode.)

Each episode is logged to q_log.txt: time on the line, distance, average
error, total reward, and how it ended.
"""
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Button
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch
import config
import qlearn

# ---- Settings ----
CONTROLLER = "Q"          # "Q" = the learned table, "P" = plain P rule (for comparing)
TRAIN = False             # only for "Q": learn while driving
FOLLOW_SIDE = "right"     # "right" or "left"
SPEED = 60                # mm/s (same as in q_sim_train.py)
STEP_MS = 30              # one decision every 30 ms (same as in q_sim_train.py)
EPSILON = 0.1             # chance of a random correction while training
ALPHA = 0.1               # learning rate (same as in q_sim_train.py)
GAMMA = 0.9               # how much future reward counts
EPISODE_SECONDS = 60

TARGET = (config.BLACK_REFLECTION + config.WHITE_REFLECTION) / 2
MAX_ERROR = TARGET - config.BLACK_REFLECTION
LOST_LEVEL = config.BLACK_REFLECTION + 3
SIDE = 1 if FOLLOW_SIDE == "right" else -1
if CONTROLLER == "P":
    TRAIN = False

ev3 = EV3Brick()
color = ColorSensor(config.COLOR_SENSOR_PORT)
robot = DriveBase(Motor(config.LEFT_MOTOR_PORT), Motor(config.RIGHT_MOTOR_PORT),
                  config.WHEEL_DIAMETER, config.AXLE_TRACK)


def show(lines):
    ev3.screen.clear()
    for line in lines:
        ev3.screen.print(line)


def log(text):
    print(text)
    with open("q_log.txt", "a") as f:
        f.write(text + "\n")


def wait_button():
    """Wait for CENTER or DOWN (and its release); the live reading is shown meanwhile."""
    while True:
        pressed = ev3.buttons.pressed()
        for b in (Button.CENTER, Button.DOWN):
            if b in pressed:
                while ev3.buttons.pressed():
                    wait(10)
                return b
        show(header + [last_result, "refl now {}".format(color.reflection()),
                       "CENTER = go", "DOWN = quit"])
        wait(150)


table = qlearn.QTable()
if table.load("q_table.txt"):
    source = "q_table.txt (robot)"
elif table.load("q_start.dat"):
    source = "q_start.dat (PC)"
else:
    source = "empty table"
if CONTROLLER == "P":
    log("=== P follower (for comparing): KP {}, edge {}, SPEED {}, STEP {} ms".format(
        qlearn.BASE_KP, FOLLOW_SIDE, SPEED, STEP_MS))
else:
    log("=== Q follower (P + correction): {}, edge {}, table from {}, SPEED {}, STEP {} ms, EPSILON {}".format(
        "TRAIN" if TRAIN else "MEASURE", FOLLOW_SIDE, source, SPEED, STEP_MS, EPSILON if TRAIN else 0))

episode = 0
last_result = ""
while True:
    episode += 1
    mode = "P (compare)" if CONTROLLER == "P" else ("TRAIN" if TRAIN else "MEASURE")
    header = ["Q follower", mode, "episode {}".format(episode)]
    if wait_button() == Button.DOWN:
        break
    show(header + ["", "running...", "CENTER = stop"])

    watch = StopWatch()
    start_mm = robot.distance()
    prev_error = 0.0
    black = 0
    s = a = None
    steps = 0
    err_sum = 0.0
    reward_sum = 0.0
    ending = "time up"
    eps = EPSILON if TRAIN else 0.0
    next_step = 0
    while watch.time() < EPISODE_SECONDS * 1000:
        if Button.CENTER in ev3.buttons.pressed():
            ending = "CENTER pressed"
            break
        reading = color.reflection()
        error = min(reading, config.WHITE_REFLECTION) - TARGET
        black = black + 1 if reading < LOST_LEVEL else 0
        lost = black >= 2
        s2 = qlearn.state_of(error, prev_error)
        if s is not None:
            r = qlearn.reward_of(error, MAX_ERROR, lost)
            reward_sum += r
            if TRAIN:
                table.update(s, a, r, s2, lost, ALPHA, GAMMA)
        if lost:
            ending = "lost the line"
            break
        if CONTROLLER == "P":
            a = qlearn.NO_CORRECTION                # plain P
        else:
            a = table.choose(s2, eps)               # P + the chosen correction
        turn = qlearn.turn_of(error, a)
        s = s2
        robot.drive(SPEED, SIDE * turn)
        steps += 1
        err_sum += abs(error)
        prev_error = error
        next_step += STEP_MS
        while watch.time() < next_step:       # keep a steady 30 ms step
            wait(2)
    robot.stop()
    if ending == "lost the line":
        ev3.speaker.beep()

    seconds = watch.time() / 1000
    if TRAIN:
        table.save("q_table.txt")
    log("ep {:3}: {:5.1f} s, {:5} mm, avg |error| {:4.2f}, reward {:7.1f}, {} steps, ended: {}".format(
        episode, seconds, robot.distance() - start_mm, err_sum / max(steps, 1),
        reward_sum, steps, ending))
    last_result = "last: {:.0f}s err {:.1f}".format(seconds, err_sum / max(steps, 1))

if CONTROLLER == "Q":
    log("rule now: " + " | ".join(
        ["{}={}".format(s, qlearn.CORRECTIONS[table.best(s)]) for s in range(qlearn.N_STATES)]))
show(["Q follower", "", "saved, bye"])
