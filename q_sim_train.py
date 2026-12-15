"""
Step 4, stage 1: train the Q-learning line follower ON THE PC, in a simulator,
so the robot starts with sensible corrections (correction design, see qlearn.py).

Run on the PC (normal Python, not on the brick):
    python q_sim_train.py
It prints how learning goes, compares the result with plain P in the same
simulator (on curvy and on straight lines), prints the learned corrections,
and saves the table as q_start.dat. F5 copies q_start.dat to the brick, where
q_follower.py starts from it.

The simulator, matched to the real robot (ROBOT_NOTES.md, step 4):
  - a line of 25 mm white tape on black, with gentle curves
  - the robot with its sensor SENSOR_OFFSET (80 mm) ahead of its turning centre
  - readings blur across the edge, with noise of about +-1.5
  - the robot reacts to readings 2 steps (60 ms) old; the motors react at once
With these settings, the first (too jumpy) table failed here just like on the
real robot, and plain P behaved about like on the real robot.
"""
import math
import random
import sys
import types

# config.py imports pybricks (only on the brick); give it a stand-in so the
# same numbers (black, white, sensor offset) are used here.
fake = types.ModuleType("pybricks")
fake.parameters = types.ModuleType("pybricks.parameters")
fake.parameters.Port = type("Port", (), {k: k for k in ("A", "B", "C", "D", "S1", "S2", "S3", "S4")})
sys.modules["pybricks"] = fake
sys.modules["pybricks.parameters"] = fake.parameters
import config
import qlearn

# ---- Settings (keep SPEED and STEP_MS the same as in q_follower.py) ----
SPEED = 60            # mm/s
STEP_MS = 30          # one decision every 30 ms
EPISODES = 2000
EPISODE_STEPS = 2000  # 60 s
ALPHA = 0.1           # learning rate: how far each update moves the number
GAMMA = 0.9           # how much future reward counts
EPSILON_START = 0.2   # chance of a random correction at the start ...
EPSILON_END = 0.05    # ... falling to this by the last episode

TAPE_WIDTH = 25.0         # mm
SPOT_RADIUS = 5.0         # mm, the light spot of the sensor
NOISE = 1.5               # reading noise (points)
SENSOR_DELAY_STEPS = 2    # the robot reacts to readings this many steps old
TARGET = (config.BLACK_REFLECTION + config.WHITE_REFLECTION) / 2
MAX_ERROR = TARGET - config.BLACK_REFLECTION
LOST_LEVEL = config.BLACK_REFLECTION + 3
DT = STEP_MS / 1000.0


class CurvyLine:
    """y = f(x): long gentle curves (the 90 deg corners are handled by corner moves, not here)."""
    def __init__(self):
        self.p1 = random.uniform(0, 6.3)
        self.p2 = random.uniform(0, 6.3)

    def y(self, x):
        return 150 * math.sin(x / 400.0 + self.p1) + 20 * math.sin(x / 150.0 + self.p2)

    def slope(self, x):
        return 150 / 400.0 * math.cos(x / 400.0 + self.p1) + 20 / 150.0 * math.cos(x / 150.0 + self.p2)


class StraightLine:
    def y(self, x):
        return 0.0

    def slope(self, x):
        return 0.0


class Robot:
    def __init__(self, line):
        self.line = line
        x = 0.0
        # Sensor on the RIGHT edge (heading +x, right = -y), robot lined up with the line.
        self.th = math.atan(line.slope(x))
        sx, sy = x, line.y(x) - TAPE_WIDTH / 2
        self.x = sx - config.SENSOR_OFFSET * math.cos(self.th)
        self.y = sy - config.SENSOR_OFFSET * math.sin(self.th)
        self.th += math.radians(random.uniform(-5, 5))
        self.history = []

    def sensor(self):
        return (self.x + config.SENSOR_OFFSET * math.cos(self.th),
                self.y + config.SENSOR_OFFSET * math.sin(self.th))

    def fresh_reading(self):
        sx, sy = self.sensor()
        mid = self.line.y(sx)
        lo, hi = max(sy - SPOT_RADIUS, mid - TAPE_WIDTH / 2), min(sy + SPOT_RADIUS, mid + TAPE_WIDTH / 2)
        frac = max(0.0, hi - lo) / (2 * SPOT_RADIUS)
        r = config.BLACK_REFLECTION + (config.WHITE_REFLECTION - config.BLACK_REFLECTION) * frac
        return int(round(r + random.gauss(0, NOISE)))

    def reading(self):
        """The reading the robot gets now: the one from SENSOR_DELAY_STEPS steps ago."""
        self.history.append(self.fresh_reading())
        return self.history[max(0, len(self.history) - 1 - SENSOR_DELAY_STEPS)]

    def step(self, turn):
        self.th -= math.radians(turn) * DT          # + turn = right = clockwise
        self.x += SPEED * math.cos(self.th) * DT
        self.y += SPEED * math.sin(self.th) * DT


def run_episode(line_class, choose, learn=None):
    """choose(state, error) -> correction index. learn(s, a, r, s2, done) after
    each step when training. Returns (seconds on the line, average abs(error), lost?)."""
    robot = Robot(line_class())
    prev_error = 0.0
    black = 0
    err_sum = 0.0
    s = a = None
    for step in range(EPISODE_STEPS):
        reading = robot.reading()
        error = min(reading, config.WHITE_REFLECTION) - TARGET
        black = black + 1 if reading < LOST_LEVEL else 0
        lost = black >= 2
        s2 = qlearn.state_of(error, prev_error)
        if learn and s is not None:
            learn(s, a, qlearn.reward_of(error, MAX_ERROR, lost), s2, lost)
        if lost:
            return step * DT, err_sum / max(step, 1), True
        a = choose(s2, error)
        s = s2
        robot.step(qlearn.turn_of(error, a))
        err_sum += abs(error)
        prev_error = error
    return EPISODE_STEPS * DT, err_sum / EPISODE_STEPS, False


def evaluate(choose, line_class):
    random.seed(99)                          # the same 50 lines every time
    res = [run_episode(line_class, choose) for i in range(50)]
    return (sum(r[2] for r in res), sum(r[1] for r in res) / 50)


def main():
    random.seed(1)
    table = qlearn.QTable()
    plain_p = lambda s, e: qlearn.NO_CORRECTION
    print("Training {} episodes (each up to {:.0f} s)...".format(EPISODES, EPISODE_STEPS * DT))
    print("episodes    avg time on line   avg |error|   lost")
    stats = []
    for ep in range(EPISODES):
        eps = EPSILON_START + (EPSILON_END - EPSILON_START) * ep / (EPISODES - 1)
        stats.append(run_episode(
            CurvyLine, lambda s, e: table.choose(s, eps),
            lambda s, a, r, s2, done: table.update(s, a, r, s2, done, ALPHA, GAMMA)))
        if (ep + 1) % 250 == 0:
            chunk = stats[-250:]
            print("{:4}-{:4}    {:6.1f} s          {:5.2f}        {:3}/250".format(
                ep - 248, ep + 1, sum(c[0] for c in chunk) / 250,
                sum(c[1] for c in chunk) / 250, sum(1 for c in chunk if c[2])))

    learned = lambda s, e: table.best(s)
    print("\nComparison on the same 50 simulated lines (no exploring, no learning):")
    for name, line_class in (("curvy lines", CurvyLine), ("straight lines", StraightLine)):
        q, p = evaluate(learned, line_class), evaluate(plain_p, line_class)
        print("  {:15} Q: lost {:2}/50, avg |error| {:4.2f}    plain P: lost {:2}/50, avg |error| {:4.2f}".format(
            name, q[0], q[1], p[0], p[1]))

    print("\nThe learned corrections (state -> best correction to the P steering):")
    for line in table.policy_lines():
        print("  " + line)
    table.save("q_start.dat")
    print("\nSaved q_start.dat (F5 copies it to the brick).")


if __name__ == "__main__":
    main()
