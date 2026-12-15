# Robot settings shared by every program. Change things HERE, not in each program.
from pybricks.parameters import Port

# ---- Ports (taken from test.py; check them against the cables on the brick) ----
LEFT_MOTOR_PORT = Port.A
RIGHT_MOTOR_PORT = Port.B
COLOR_SENSOR_PORT = Port.S1
IR_SENSOR_PORT = Port.S4

# ---- Drive geometry (PLACEHOLDERS: measured in step 2) ----
# 43.2 mm is the standard EV3 wheel. Tracks behave differently, so it will be measured.
WHEEL_DIAMETER = 43.2   # mm
AXLE_TRACK = 140        # mm, distance between the middles of the two tracks
