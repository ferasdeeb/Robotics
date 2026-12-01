#!/usr/bin/env python3
"""Fuzzy logic right-edge (right-wall) follower.

Pure Python, no ROS or third-party dependencies, so it can be tested on its own.

Mamdani-style controller:
  Inputs   right_error   = right distance - desired distance   [m]
           error_rate    = change of right_error per second    [m/s]
           front         = distance straight ahead             [m]
  Outputs  angular.z     [rad/s], positive = turn left (away from the right wall)
           linear.x      [m/s]

Wall-following rule base (error x error rate -> turn):

                      closing      steady     opening
    too close         HARD LEFT    LEFT       ZERO
    on target         LEFT         ZERO       RIGHT
    too far           ZERO         RIGHT      HARD RIGHT

A front-obstacle term blends the result towards a hard left turn and slows the robot.
"""


# --------------------------------------------------------------------------
# Membership functions
# --------------------------------------------------------------------------
def tri(x, a, b, c):
    """Triangular membership with feet at a and c and peak at b."""
    if x <= a or x >= c:
        return 0.0
    if x == b:
        return 1.0
    if x < b:
        return (x - a) / (b - a)
    return (c - x) / (c - b)


def shoulder_low(x, a, b):
    """1 below a, falling linearly to 0 at b."""
    if x <= a:
        return 1.0
    if x >= b:
        return 0.0
    return (b - x) / (b - a)


def shoulder_high(x, a, b):
    """0 below a, rising linearly to 1 at b."""
    if x <= a:
        return 0.0
    if x >= b:
        return 1.0
    return (x - a) / (b - a)


class FuzzyRightEdgeController:
    def __init__(
        self,
        desired_distance=0.3,   # m, target distance from the right edge
        dt=0.2,                 # s, time between scans
        max_linear=0.2,         # m/s
        max_angular=0.8,        # rad/s
        front_stop=0.2,         # m, front reading at which the robot is fully "blocked"
        front_clear=0.5,        # m, front reading above which the front is fully "clear"
    ):
        self.desired = desired_distance
        self.dt = dt
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.front_stop = front_stop
        self.front_clear = front_clear
        self.prev_error = None

        # Output sets: triangles on the angular velocity universe [-max, +max].
        m = max_angular
        self.out_sets = {
            'HR': (-1.5 * m, -m, -0.5 * m),
            'R':  (-m, -0.5 * m, 0.0),
            'SR': (-0.5 * m, -0.25 * m, 0.0),
            'Z':  (-0.5 * m, 0.0, 0.5 * m),
            'L':  (0.0, 0.5 * m, m),
            'HL': (0.5 * m, m, 1.5 * m),
        }
        # Rule base: (error set, rate set) -> output set
        self.rules = {
            ('NEAR', 'CLOSING'): 'HL', ('NEAR', 'STEADY'): 'L', ('NEAR', 'OPENING'): 'Z',
            ('GOOD', 'CLOSING'): 'HL', ('GOOD', 'STEADY'): 'Z', ('GOOD', 'OPENING'): 'R',
            ('FAR',  'CLOSING'): 'L',  ('FAR',  'STEADY'): 'SR', ('FAR',  'OPENING'): 'HR',
        }

    def reset(self):
        self.prev_error = None

    # ---------------------------- fuzzification ----------------------------
    @staticmethod
    def _fuzzify_error(e):
        return {
            'NEAR': shoulder_low(e, -0.15, -0.02),   # too close to the edge
            'GOOD': tri(e, -0.10, 0.0, 0.10),        # about right
            'FAR':  shoulder_high(e, 0.02, 0.15),    # too far / edge lost
        }

    @staticmethod
    def _fuzzify_rate(de):
        return {
            # Typical rates are +-0.05 m/s at 0.2 m/s forward speed, so keep the sets narrow
            'CLOSING': shoulder_low(de, -0.08, -0.01),
            'STEADY':  tri(de, -0.05, 0.0, 0.05),
            'OPENING': shoulder_high(de, 0.01, 0.08),
        }

    def _front_blocked(self, front):
        """Degree (0..1) to which the way ahead is blocked."""
        return shoulder_low(front, self.front_stop, self.front_clear)

    # ---------------------------- inference --------------------------------
    def _wall_angular(self, e_sets, r_sets):
        """Mamdani inference (min / max) with centroid defuzzification."""
        strengths = {}
        for (e_name, r_name), out_name in self.rules.items():
            w = min(e_sets[e_name], r_sets[r_name])
            strengths[out_name] = max(strengths.get(out_name, 0.0), w)

        m = self.max_angular
        steps = 101
        num = den = 0.0
        for i in range(steps):
            x = -m + 2.0 * m * i / (steps - 1)
            mu = 0.0
            for out_name, w in strengths.items():
                if w > 0.0:
                    mu = max(mu, min(w, tri(x, *self.out_sets[out_name])))
            num += x * mu
            den += mu
        return num / den if den > 1e-9 else 0.0

    def compute(self, right, front):
        """Return (linear_x, angular_z) for the given right and front distances."""
        error = max(-0.5, min(0.5, right - self.desired))
        rate = 0.0 if self.prev_error is None else (error - self.prev_error) / self.dt
        self.prev_error = error

        wall_ang = self._wall_angular(self._fuzzify_error(error), self._fuzzify_rate(rate))

        blocked = self._front_blocked(front)
        angular = (1.0 - blocked) * wall_ang + blocked * self.max_angular
        linear = self.max_linear * (1.0 - blocked)

        angular = max(-self.max_angular, min(self.max_angular, angular))
        return linear, angular
