# Robot settings shared by every program. Change things HERE, not in each program.
from pybricks.parameters import Port

# ---- Ports (checked on the brick 2026-12-15: both drive motors are LARGE motors) ----
LEFT_MOTOR_PORT = Port.B
RIGHT_MOTOR_PORT = Port.A
COLOR_SENSOR_PORT = Port.S1
IR_SENSOR_PORT = Port.S4

# ---- Drive geometry (measured in step 2) ----
# Tracks act like a smaller wheel than the standard 43.2 mm one.
WHEEL_DIAMETER = 31.5   # mm, step 2: 43.2 x 730/1000, confirmed (2 runs about 1000 mm)
AXLE_TRACK = 171        # mm, step 2: 140 x 360/294 (spin turned 294 deg). Bigger than the real gap because tracks slide when turning
SENSOR_OFFSET = 80      # mm, colour sensor is this far AHEAD of the robot's turning centre (measured by hand)
CORNER_DRIVE_ON = 0     # mm to drive on at a corner before turning. 80 (= SENSOR_OFFSET) gives the smoothest
                        # corners, but drove the robot off the table edge near yellow (C3/C4), so 0 for now.

# ---- Colour sensor reflection (measured in step 1, sensor about 1 cm high) ----
# The arena is a BLACK floor with WHITE lines.
BLACK_REFLECTION = 4.5   # black floor
WHITE_REFLECTION = 26    # white line
