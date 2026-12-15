"""
Step 4: Q-learning for the line follower ("correction design"). Shared by:
  q_sim_train.py  (on the PC: practice in a simulator)
  q_follower.py   (on the robot: keeps learning on the real mat)
Written for both normal Python and the brick's MicroPython (no f-strings).

The idea
  The plain P rule steers  turn = BASE_KP x error  and already follows the
  line. Q-learning learns a CORRECTION to add to it, for every situation:
      turn = BASE_KP x error + correction
  The robot keeps a TABLE: rows = states (what it sees), columns = the 7
  possible corrections. Each number Q[state][correction] = how good that
  correction is in that state (the reward it expects from now on).
  Learning = nudging these numbers after every step.

Why a correction and not the whole steering? The real robot reacts to sensor
readings about 60 ms old. Letting Q-learning choose the whole steering made it
far too jumpy (it lost the line in 0.4 s on the robot), and in the simulator it
never learned to cope. With P underneath, the robot stays on the line even
while it tries things out, so it can learn safely on the real mat.
(Details: ROBOT_NOTES.md, step 4.)

State (what the robot "sees"), 7 x 3 = 21 states:
  1. where the sensor is: error = reading - TARGET, in 7 bands
     (deep in the black ... on the edge ... deep in the white)
  2. which way the error is moving since the last step:
     towards black / steady / towards white

Action: one of 7 corrections (deg/s), for following the RIGHT edge.
  The follower multiplies the whole turn by SIDE (-1 for the left edge), so
  one table works for both edges.

Reward: +1 with the sensor right on the edge, falling to 0 far from it,
  and -10 when the line is lost.
"""
import random

BASE_KP = 4.0              # the P rule underneath (same KP as the step 3 follower)
MAX_TURN = 60              # deg/s, never steer harder than this

# Where the sensor is: band edges for error = reading - TARGET (TARGET about 15).
ERROR_EDGES = (-8, -4, -1.5, 1.5, 4, 8)
ERROR_NAMES = ("deep black", "black", "bit black", "ON EDGE", "bit white", "white", "deep white")
# Which way it moves: a change of more than TREND_STEP points per step counts.
TREND_STEP = 2.5        # bigger than the reading noise (+-1.5), so "moving" is real movement
TREND_NAMES = ("to black", "steady", "to white")

CORRECTIONS = (-12, -6, -3, 0, 3, 6, 12)   # deg/s added to the P steering (+ = more right)
CORRECTION_NAMES = ("-12 (more L)", "-6", "-3", "0 (as P)", "+3", "+6", "+12 (more R)")
NO_CORRECTION = 3                          # index of the 0 correction

N_STATES = (len(ERROR_EDGES) + 1) * len(TREND_NAMES)
N_ACTIONS = len(CORRECTIONS)
LOST_REWARD = -10.0
START_VALUE = 5.0          # every Q value starts here ...
START_BONUS = 0.5          # ... and "no correction" a bit higher, so the robot starts as plain P.
# (Starting everything at 0 went wrong: after a few losses the P choice dropped
#  below untried choices still at 0, and the robot switched to wild ones.)


def error_band(error):
    band = 0
    for edge in ERROR_EDGES:
        if error > edge:
            band += 1
    return band


def state_of(error, prev_error):
    change = error - prev_error
    if change < -TREND_STEP:
        trend = 0
    elif change > TREND_STEP:
        trend = 2
    else:
        trend = 1
    return error_band(error) * len(TREND_NAMES) + trend


def state_name(s):
    return "{} / {}".format(ERROR_NAMES[s // len(TREND_NAMES)], TREND_NAMES[s % len(TREND_NAMES)])


def turn_of(error, a):
    """The steering for the RIGHT edge: P rule + the chosen correction."""
    return max(-MAX_TURN, min(MAX_TURN, BASE_KP * error + CORRECTIONS[a]))


def reward_of(error, max_error, lost):
    if lost:
        return LOST_REWARD
    return 1.0 - min(abs(error), max_error) / max_error


class QTable:
    def __init__(self):
        self.q = []
        for s in range(N_STATES):
            row = [START_VALUE] * N_ACTIONS
            row[NO_CORRECTION] += START_BONUS
            self.q.append(row)

    def best(self, s):
        row = self.q[s]
        b = 0
        for a in range(1, N_ACTIONS):
            if row[a] > row[b]:
                b = a
        return b

    def choose(self, s, epsilon):
        """Explore (random correction) with chance epsilon, otherwise the best known one."""
        if random.random() < epsilon:
            return random.randrange(N_ACTIONS)
        return self.best(s)

    def update(self, s, a, r, s2, done, alpha, gamma):
        """The Q-learning rule: move Q[s][a] a step (alpha) towards
        reward + gamma * (best value of the next state)."""
        target = r if done else r + gamma * max(self.q[s2])
        self.q[s][a] += alpha * (target - self.q[s][a])

    def save(self, path):
        with open(path, "w") as f:
            for s in range(N_STATES):
                f.write(" ".join(["{:.4f}".format(v) for v in self.q[s]]) + "\n")

    def load(self, path):
        """Returns True if the file was there and had the right size."""
        try:
            with open(path) as f:
                rows = [line.split() for line in f if line.strip()]
        except OSError:
            return False
        if len(rows) != N_STATES or any(len(r) != N_ACTIONS for r in rows):
            return False
        self.q = [[float(v) for v in r] for r in rows]
        return True

    def policy_lines(self):
        """The learned rule as text: for each state, the best correction."""
        return ["{:24} -> {}".format(state_name(s), CORRECTION_NAMES[self.best(s)])
                for s in range(N_STATES)]
