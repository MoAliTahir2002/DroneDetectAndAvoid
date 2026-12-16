"""Kalman-filter tracker for one intruder (constant-velocity model).

State: intruder position and velocity relative to our drone (6 numbers). Each frame:
predict where it has moved, then blend in the new measurement, weighting each by its
uncertainty.

Track management:
- a track is confirmed after 3 detections in the last 5 frames, so one stray detection
  cannot trigger a manoeuvre;
- it is dropped after 0.5 s without a detection WHILE THE INTRUDER SHOULD BE IN VIEW;
- if the intruder has left the picture (for example because we turned away from it),
  the track is kept and predicted forward for up to 8 s. The drone "remembers" it.
"""
from collections import deque

import numpy as np

import config

H = np.hstack([np.eye(3), np.zeros((3, 3))])      # we measure position, not velocity


class Tracker:
    def __init__(self):
        self.x = None                       # [px, py, pz, vx, vy, vz] relative to our drone
        self.P = None                       # its covariance (uncertainty)
        self.history = deque(maxlen=config.CONFIRM_WINDOW)
        self.missing_s = 0.0                # time without a detection while it should be in view
        self.unseen_s = 0.0                 # time without a detection at all
        self.confirmed = False

    def _predict(self, dt, own_accel):
        F = np.eye(6)
        F[:3, 3:] = dt * np.eye(3)
        G = np.vstack([0.5 * dt**2 * np.eye(3), dt * np.eye(3)])
        self.x = F @ self.x
        self.x[:3] -= 0.5 * own_accel * dt**2      # our own manoeuvre changes the relative motion,
        self.x[3:] -= own_accel * dt               # and we know it exactly
        self.P = F @ self.P @ F.T + config.TRACKER_ACCEL_NOISE_MS2**2 * G @ G.T

    def step(self, dt, measurement, own_vel, own_accel, in_view):
        """Advance one frame. in_view(position) says whether the camera can currently see that point."""
        self.history.append(measurement is not None)
        if self.x is not None:
            self._predict(dt, own_accel)

        if measurement is None:
            if self.x is not None:
                self.unseen_s += dt
                if in_view(self.x[:3]):
                    self.missing_s += dt
                if self.missing_s > config.DROP_AFTER_MISSING_S or self.unseen_s > config.COAST_LIMIT_S:
                    self.__init__()         # track lost: start again
            return

        z, R = measurement
        self.missing_s = self.unseen_s = 0.0
        if self.x is None:
            # First sighting: position measured; for velocity, assume a hovering intruder, so the
            # relative velocity is minus our own, with a wide uncertainty.
            self.x = np.r_[z, -own_vel]
            self.P = np.block([[R, np.zeros((3, 3))],
                               [np.zeros((3, 3)), config.INITIAL_SPEED_UNCERTAINTY_MS**2 * np.eye(3)]])
        else:
            S = H @ self.P @ H.T + R
            K = self.P @ H.T @ np.linalg.inv(S)
            self.x = self.x + K @ (z - H @ self.x)
            self.P = (np.eye(6) - K @ H) @ self.P
        if sum(self.history) >= config.CONFIRM_HITS:
            self.confirmed = True
