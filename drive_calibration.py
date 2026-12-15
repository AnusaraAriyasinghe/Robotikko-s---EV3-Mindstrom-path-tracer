"""
Step 2: drive calibration. The robot DRIVES in this program.

The robot uses WHEEL_DIAMETER and AXLE_TRACK from config.py to work out how
far it has gone and how much it has turned. Tracks slip, so the starting
values are guesses. Here we command an exact move, you measure what really
happened, and we correct the numbers.

Buttons on the brick:
  UP     = drive straight 1000 mm (needs about 1.2 m of clear floor)
  RIGHT  = spin 360 degrees on the spot
  CENTER = quit

Do the tests on the real arena mat: tracks grip differently on other floors.
"""
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor
from pybricks.parameters import Button
from pybricks.robotics import DriveBase
from pybricks.tools import wait
import config

STRAIGHT_MM = 1000
SPIN_DEG = 360

ev3 = EV3Brick()
left = Motor(config.LEFT_MOTOR_PORT)
right = Motor(config.RIGHT_MOTOR_PORT)
robot = DriveBase(left, right, config.WHEEL_DIAMETER, config.AXLE_TRACK)
# Slow and gentle, so the tracks slip as little as possible.
robot.settings(straight_speed=150, straight_acceleration=150,
               turn_rate=60, turn_acceleration=60)


def show(lines):
    ev3.screen.clear()
    for line in lines:
        ev3.screen.print(line)


def wait_for_button():
    """Wait for a button press and release, and return which button it was."""
    while True:
        pressed = ev3.buttons.pressed()
        for b in (Button.UP, Button.RIGHT, Button.CENTER):
            if b in pressed:
                while ev3.buttons.pressed():
                    wait(10)
                return b
        wait(20)


def log(text):
    """Print a line AND add it to drive_log.txt on the brick (kept between runs)."""
    print(text)
    with open("drive_log.txt", "a") as f:
        f.write(text + "\n")


log("--- new run: WHEEL_DIAMETER = {} mm, AXLE_TRACK = {} mm".format(
    config.WHEEL_DIAMETER, config.AXLE_TRACK))

while True:
    show(["Drive calibration", "", "UP    = 1 m straight",
          "RIGHT = spin 360", "CENTER = quit"])
    button = wait_for_button()
    if button == Button.CENTER:
        break

    show(["Hands off!", "starting in 2 s"])
    wait(200)
    # After the first move the DriveBase keeps control of the motors, so we
    # can't reset them (EPERM error). Instead, note where they start.
    left_start = left.angle()
    right_start = right.angle()

    if button == Button.UP:
        robot.straight(STRAIGHT_MM)
        log("STRAIGHT: asked for {} mm. Motors turned L {} / R {} degrees.".format(
            STRAIGHT_MM, left.angle() - left_start, right.angle() - right_start))
        print("  -> Measure how far it REALLY went (mm).")
    else:
        robot.turn(SPIN_DEG)
        log("SPIN: asked for {} deg. Motors turned L {} / R {} degrees.".format(
            SPIN_DEG, left.angle() - left_start, right.angle() - right_start))
        print("  -> Did it turn too far or not far enough? By how many degrees?")
    ev3.speaker.beep()

show(["Done"])
