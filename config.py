# Robot settings shared by every program. Change things HERE, not in each program.
from pybricks.parameters import Port

# ---- Ports (checked on the brick 2026-12-15: both drive motors are LARGE motors) ----
LEFT_MOTOR_PORT = Port.B
RIGHT_MOTOR_PORT = Port.A
COLOR_SENSOR_PORT = Port.S1
IR_SENSOR_PORT = Port.S4

# ---- Drive geometry (PLACEHOLDERS: measured in step 2) ----
# 43.2 mm is the standard EV3 wheel. Tracks behave differently, so it will be measured.
WHEEL_DIAMETER = 31.5   # mm, step 2: 43.2 x 730/1000, confirmed (2 runs about 1000 mm)
AXLE_TRACK = 171        # mm, step 2: 140 x 360/294 (spin turned 294 deg). Bigger than the real gap because tracks slide when turning
