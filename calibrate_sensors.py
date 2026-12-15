"""
Step 1: sensor calibration. The robot does NOT drive in this program.

What it does:
  Part A: for each surface (white floor, black line, line edge, each pad),
          you place the colour sensor over it and press the CENTER button.
          The robot records 50 readings and prints min / average / max.
  Part B: measures how fast the colour sensor can be read (needed later
          for the Q-learning time step).
  Part C: for each distance (5, 10, 15... cm), you put a rock in front of
          the IR sensor and press CENTER.

Results are printed in the VS Code output panel AND saved on the brick
as calibration_results.txt.
"""
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import ColorSensor, InfraredSensor
from pybricks.parameters import Button
from pybricks.tools import wait, StopWatch
import config

# Edit these lists to match the real arena.
SURFACES = ["BLACK floor", "WHITE line", "LINE EDGE", "START area",
            "GREEN pad", "RED pad", "BLUE pad", "YELLOW pad"]
IR_DISTANCES_CM = [5, 10, 15, 20, 30, 40]
SAMPLES = 50

ev3 = EV3Brick()
color = ColorSensor(config.COLOR_SENSOR_PORT)
ir = InfraredSensor(config.IR_SENSOR_PORT)
results = []          # every line we print, saved to a file at the end


def log(text):
    print(text)
    results.append(text)


def show(lines):
    """Write a few lines on the brick's screen."""
    ev3.screen.clear()
    for line in lines:
        ev3.screen.print(line)


def wait_for_center(prompt, live_text):
    """Show a prompt and a live sensor value until CENTER is pressed."""
    while Button.CENTER not in ev3.buttons.pressed():
        show([prompt, "", live_text(), "", "CENTER = record"])
        wait(150)
    while Button.CENTER in ev3.buttons.pressed():   # wait for release
        wait(10)
    show([prompt, "", "recording..."])


def stats(values):
    return min(values), sum(values) / len(values), max(values)


# ---------------- Part A: colour sensor on each surface ----------------
log("=== Part A: colour sensor ===")
log("surface       | reflection min/avg/max | rgb avg        | color()")
for surface in SURFACES:
    wait_for_center(surface, lambda: "refl {}".format(color.reflection()))

    # Read one mode at a time. Switching modes on every reading is slow
    # on the real sensor, and the first reading after a switch can be old,
    # so each batch throws its first reading away.
    color.reflection()
    refl = []
    for i in range(SAMPLES):
        refl.append(color.reflection())
        wait(10)

    color.rgb()
    r_sum = g_sum = b_sum = 0
    for i in range(SAMPLES):
        r, g, b = color.rgb()
        r_sum += r
        g_sum += g
        b_sum += b
        wait(10)

    color.color()
    counts = {}
    for i in range(SAMPLES):
        name = str(color.color())
        counts[name] = counts.get(name, 0) + 1
        wait(10)
    most_common = max(counts, key=lambda k: counts[k])

    lo, avg, hi = stats(refl)
    log("{:13} | {:3} / {:5.1f} / {:3}       | ({:3.0f},{:3.0f},{:3.0f})  | {} ({}/{})".format(
        surface, lo, avg, hi, r_sum / SAMPLES, g_sum / SAMPLES, b_sum / SAMPLES,
        most_common, counts[most_common], SAMPLES))

# ---------------- Part B: how fast can we read? ----------------
log("")
log("=== Part B: reading speed ===")
show(["Speed test", "", "keep still..."])
color.reflection()
watch = StopWatch()
reads = 0
while watch.time() < 2000:
    color.reflection()
    reads += 1
log("reflection(): {} reads in 2 s = {:.1f} ms per read".format(reads, 2000 / reads))

# ---------------- Part C: IR sensor vs rock distance ----------------
log("")
log("=== Part C: IR sensor (rock straight ahead) ===")
log("distance cm | ir.distance() min/avg/max")
for cm in IR_DISTANCES_CM:
    wait_for_center("Rock at {} cm".format(cm), lambda: "IR {}".format(ir.distance()))
    values = []
    for i in range(20):
        values.append(ir.distance())
        wait(20)
    lo, avg, hi = stats(values)
    log("{:11} | {:3} / {:5.1f} / {:3}".format(cm, lo, avg, hi))
wait_for_center("NO rock at all", lambda: "IR {}".format(ir.distance()))
values = []
for i in range(20):
    values.append(ir.distance())
    wait(20)
lo, avg, hi = stats(values)
log("    no rock | {:3} / {:5.1f} / {:3}".format(lo, avg, hi))

# ---------------- Save ----------------
with open("calibration_results.txt", "w") as f:
    for line in results:
        f.write(line + "\n")
show(["Done!", "", "Saved to", "calibration_", "results.txt"])
ev3.speaker.beep()
wait(3000)
