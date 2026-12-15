"""
Step 0: hardware check. Run this first, with the robot LIFTED so the tracks
don't touch the table (put it on a box or a roll of tape).

What it does:
  1. Beeps and shows the battery voltage (proves the upload worked).
  2. Tries to connect to each motor and sensor on the ports in config.py
     and says which ones are missing.
  3. Turns the LEFT motor forward for 1 s, then the RIGHT motor.
     Watch which track moves and in which direction.
  4. Shows live sensor values until you press CENTER.
"""
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, InfraredSensor
from pybricks.parameters import Button
from pybricks.tools import wait
import config

ev3 = EV3Brick()
ev3.speaker.beep()


def show(lines):
    ev3.screen.clear()
    for line in lines:
        ev3.screen.print(line)


def connect(name, device_class, port):
    """Return the device, or None if nothing is plugged into that port."""
    try:
        device = device_class(port)
        print("OK      {} on {}".format(name, port))
        return device
    except OSError:
        print("MISSING {} on {}  <-- check the cable".format(name, port))
        return None


# ---- 1. Battery ----
volts = ev3.battery.voltage() / 1000
print("Battery: {:.2f} V".format(volts))
if volts < 7.5:
    print("  Battery is low. Charge it before calibrating (readings drift).")

# ---- 2. Devices ----
left = connect("Left motor", Motor, config.LEFT_MOTOR_PORT)
right = connect("Right motor", Motor, config.RIGHT_MOTOR_PORT)
color = connect("Colour sensor", ColorSensor, config.COLOR_SENSOR_PORT)
ir = connect("IR sensor", InfraredSensor, config.IR_SENSOR_PORT)

# ---- 3. Motors, one at a time ----
for name, motor in (("LEFT", left), ("RIGHT", right)):
    if motor is None:
        continue
    show(["Motor test", "", name + " motor", "forward 1 s"])
    print("Now turning the {} motor forward...".format(name))
    motor.reset_angle(0)
    motor.run_time(300, 1000)          # 300 degrees/second for 1000 ms
    print("  it turned {} degrees (about 300 expected)".format(motor.angle()))
    wait(500)

# ---- 4. Live sensors ----
print("Showing live sensor values on the brick. Press CENTER to finish.")
while Button.CENTER not in ev3.buttons.pressed():
    lines = ["Live sensors", ""]
    if color is not None:
        lines.append("refl  {}".format(color.reflection()))
    if ir is not None:
        lines.append("IR    {}".format(ir.distance()))
    lines.append("")
    lines.append("CENTER = finish")
    show(lines)
    wait(150)

show(["Hardware check", "done!"])
print("Done.")
ev3.speaker.beep()
wait(1500)
