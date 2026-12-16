"""Threat assessment, the mode logic and the avoidance manoeuvre.

Modes (the same state machine as in model/drone_daa.sysml):

    cruise --track confirmed--> tracking --threat predicted--> avoiding --threat passed--> resuming
       ^                           |  ^                                                        |
       +-------track lost----------+  +-------------------cruise regained----------------------+

Threat: the drone must move sideways to keep the required separation, and there is only just
enough time left to do it. Four rules make this robust to a camera that measures direction
well but range poorly:
- size: a single camera cannot tell a big, distant drone from a small, close one, so predicted
  miss distances are converted to metres assuming a small drone (assumed_min_size_m);
- maturity: a track is only judged once its time-to-go is known to within 30 %, so the wild
  first estimates of a new track cannot trigger a manoeuvre;
- timing: the closest approach is treated as one standard deviation sooner than estimated,
  because acting late is worse than acting early;
- persistence: 3 threat frames are needed in the last 5, not one.

Manoeuvre: accelerate at full power away from where the intruder will pass, never towards it.
The direction is fixed when the alert is raised, so noise cannot make the drone weave. The
manoeuvre is held until the closest approach has passed with confidence, even if the camera
loses the intruder.
"""
from collections import deque
from dataclasses import dataclass

import numpy as np

import config
from daa.geometry import unit

UP = np.array([0.0, 0.0, 1.0])


@dataclass
class Prediction:
    time_s: float            # time until closest approach (negative once it has passed)
    time_sigma_s: float      # one standard deviation of uncertainty in that time
    miss_vector: np.ndarray  # where the intruder will be, relative to us, at closest approach
    miss_m: float            # predicted miss distance
    miss_sigma_m: float      # one standard deviation of uncertainty in that distance


@dataclass
class Command:
    """What the detect-and-avoid computer tells the flight controller."""
    mode: str = "cruise"
    direction: np.ndarray | None = None   # escape direction while avoiding
    accelerate: bool = False              # False while avoiding = hold the current velocity


def predict_closest_approach(x, P):
    """Closest approach from a track (state x, covariance P), assuming straight relative motion.

    Time of closest approach: t = -(r . v) / |v|^2. The uncertainties come from the track's
    covariance by first-order error propagation (gradient^T P gradient).
    """
    r, v = x[:3], x[3:]
    speed2 = max(float(v @ v), 1e-9)
    t = -float(r @ v) / speed2
    t_gradient = np.r_[-v, -r - 2.0 * t * v] / speed2           # d t / d (r, v)
    t_sigma = float(np.sqrt(max(t_gradient @ P @ t_gradient, 0.0)))

    t_ahead = min(max(t, 0.0), 1e3)
    miss_vector = r + v * t_ahead
    miss = float(np.linalg.norm(miss_vector))
    # Uncertainty of the predicted position at that time, measured along the miss direction
    A = np.hstack([np.eye(3), t_ahead * np.eye(3)])
    direction = miss_vector / miss if miss > 1e-6 else unit(np.cross(v, UP))
    miss_sigma = float(np.sqrt(max(direction @ (A @ P @ A.T) @ direction, 0.0)))
    return Prediction(t, t_sigma, miss_vector, miss, miss_sigma)


def escape_direction(prediction, rel_pos, rel_vel, own_vel):
    """Unit vector to accelerate along: directly away from where the intruder will pass.

    If the passing side is not known (predicted miss smaller than its uncertainty), turn right
    and climb, at right angles to the relative motion ("both turn right" is the head-on
    convention pilots use). Either way, any part of the direction that points towards the
    intruder is removed: speeding towards it would bring the closest approach sooner.
    """
    if prediction.miss_m > max(prediction.miss_sigma_m, 1.0):
        direction = -prediction.miss_vector / prediction.miss_m
    else:
        default = unit(np.cross(own_vel, UP)) + 0.5 * UP
        along = unit(rel_vel)
        direction = default - (default @ along) * along
    line_of_sight = unit(rel_pos)
    towards = float(direction @ line_of_sight)
    if towards > 0.0:
        direction = direction - towards * line_of_sight
    return unit(direction) if np.linalg.norm(direction) > 1e-6 else UP


class DetectAndAvoid:
    """The mode logic. Call step() once per camera frame; it returns the command for the flight controller."""

    def __init__(self, design):
        self.design = design
        self.mode = "cruise"
        self.recent_threats = deque(maxlen=config.ALERT_PERSIST_WINDOW)
        self.escape = None
        self.passed_at = None                 # predicted time of closest approach
        self.alert_time = None                # when the alert was raised (for the results)

    def deviation_needed(self, miss_m):
        """How far we must still move sideways (in true metres) for this predicted miss distance.

        Range comes from apparent size assuming a typical drone, so predicted distances are scaled
        by (true size / assumed size). Assuming the intruder is small converts them cautiously.
        """
        ratio = self.design.assumed_min_size_m / config.ASSUMED_INTRUDER_SIZE_M
        target = config.REQ_SEP_MIN_SEPARATION_M + self.design.separation_margin_m
        return target - ratio * miss_m

    def is_threat(self, p):
        """Alert when the time left is only just enough to move far enough sideways."""
        d = self.design
        mature = p.time_sigma_s <= d.max_relative_time_error * p.time_s
        if p.time_s <= 0.0 or not mature:
            return False                     # moving apart, or the track is not mature yet
        deviation = self.deviation_needed(p.miss_m)
        if deviation <= 0.0:
            return False                     # it will pass far enough away
        time_needed = config.DAA_LATENCY_S + np.sqrt(2.0 * deviation / config.OWN_MAX_ACCEL_MS2) + d.time_margin_s
        earliest_time = p.time_s - d.time_sigmas * p.time_sigma_s
        return earliest_time <= time_needed

    def step(self, now, tracker, own_vel, cruise_vel):
        prediction = predict_closest_approach(tracker.x, tracker.P) if tracker.confirmed else None
        self.recent_threats.append(prediction is not None and self.is_threat(prediction))
        threat = sum(self.recent_threats) >= config.ALERT_PERSIST_HITS

        if self.mode == "cruise" and tracker.confirmed:
            self.mode = "tracking"
        elif self.mode == "tracking" and not tracker.confirmed:
            self.mode = "cruise"
        if self.mode in ("tracking", "resuming") and threat:
            self.mode = "avoiding"
            self.escape = escape_direction(prediction, tracker.x[:3], tracker.x[3:], own_vel)
            self.alert_time = now if self.alert_time is None else self.alert_time
        if self.mode == "avoiding":
            if prediction is not None:        # with no track, rely on the last prediction (memory)
                self.passed_at = now + prediction.time_s + 2.0 * prediction.time_sigma_s   # passed, with confidence
            if now >= self.passed_at + config.PASSED_MARGIN_S:
                self.mode = "resuming"
        if self.mode == "resuming" and np.linalg.norm(own_vel - cruise_vel) < 0.1:
            self.mode = "tracking" if tracker.confirmed else "cruise"

        accelerate = self.mode == "avoiding" and (prediction is None or self.deviation_needed(prediction.miss_m) > 0.0)
        return Command(self.mode, self.escape, accelerate)


def flight_controller(command, own_vel, cruise_vel, dt):
    """Acceleration the drone flies for the current command."""
    if command.mode == "avoiding":
        return config.OWN_MAX_ACCEL_MS2 * command.direction if command.accelerate else np.zeros(3)
    if command.mode == "resuming":            # ease back to the cruise velocity at half power
        back = cruise_vel - own_vel
        gap = np.linalg.norm(back)
        return min(config.OWN_MAX_ACCEL_MS2 / 2, gap / dt) * back / gap if gap > 1e-9 else np.zeros(3)
    return np.zeros(3)                        # cruise or tracking: fly straight
