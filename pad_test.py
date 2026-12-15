"""
Step 5b test: what does the sensor see when crossing a pad? The robot DRIVES.

Put the robot on the line just before a pad, pointing straight along the line,
with the sensor over the MIDDLE of the white line. Press UP: the robot drives
TEST_MM straight (no line following) and reads RGB every few mm.

Afterwards it shows (and saves in pad_log.txt) the stretches it saw, e.g.
    WHITE   0-112 mm
    BLACK 112-131 mm   (the black tape border)
    GREEN 131-270 mm
    ...
Every reading also goes to pad_trace.csv (run number, mm, R, G, B, name).

UP = drive across, CENTER = quit. Do each pad (and a black tape seam) a few times.
"""
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor
from pybricks.parameters import Button
from pybricks.robotics import DriveBase
from pybricks.tools import wait
import config
import colors

TEST_MM = 200     # how far to drive across (pads are about 15-20 cm long)
SPEED = 60        # mm/s, slow so we get a reading every 1 mm or so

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
    with open("pad_log.txt", "a") as f:
        f.write(text + "\n")


def wait_for_button():
    while True:
        pressed = ev3.buttons.pressed()
        for b in (Button.UP, Button.CENTER):
            if b in pressed:
                while ev3.buttons.pressed():
                    wait(10)
                return b
        wait(20)


run = 0
while True:
    r, g, b = color.rgb()
    show(["Pad test", "", "now: {}".format(colors.classify(r, g, b)),
          "rgb {} {} {}".format(r, g, b), "", "UP = drive across", "CENTER = quit"])
    button = wait_for_button()
    if button == Button.CENTER:
        break

    run += 1
    show(["Driving..."])
    color.rgb()                      # first reading after a mode switch can be old
    rows = []
    start = robot.distance()
    robot.drive(SPEED, 0)
    while robot.distance() - start < TEST_MM:
        if Button.CENTER in ev3.buttons.pressed():
            break
        r, g, b = color.rgb()
        rows.append((robot.distance() - start, r, g, b, colors.classify(r, g, b)))
        wait(5)
    robot.stop()

    # Join readings with the same name into stretches.
    stretches = []                   # [name, from mm, to mm, readings, r sum, g sum, b sum]
    for mm, r, g, b, name in rows:
        if stretches and stretches[-1][0] == name:
            s = stretches[-1]
            s[2] = mm
            s[3] += 1
            s[4] += r
            s[5] += g
            s[6] += b
        else:
            stretches.append([name, mm, mm, 1, r, g, b])

    log("--- pad test run {} ({} readings)".format(run, len(rows)))
    for name, a, z, n, rs, gs, bs in stretches:
        log("  {:6} {:4}-{:4} mm  {:3} readings  avg rgb ({:2.0f},{:2.0f},{:2.0f})".format(
            name, a, z, n, rs / n, gs / n, bs / n))
    with open("pad_trace.csv", "a") as f:
        for mm, r, g, b, name in rows:
            f.write("{},{},{},{},{},{}\n".format(run, mm, r, g, b, name))

    # On screen: the stretches that are at least 5 mm long.
    lines = ["Run {}:".format(run)]
    for name, a, z, n, rs, gs, bs in stretches:
        if z - a >= 5:
            lines.append("{} {}-{}".format(name, a, z))
    lines = lines[:7]
    lines.append("UP=menu CENTER=quit")
    show(lines)
    ev3.speaker.beep()
    if wait_for_button() == Button.CENTER:
        break
