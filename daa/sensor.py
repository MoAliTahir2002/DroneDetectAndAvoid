"""Forward-looking camera plus an AI detector, modelled statistically.

The camera points along our drone's velocity. An intruder of width D at range r appears
focal_px * D / r pixels wide. Small, distant targets are detected less often: detection
probability is an S-curve in apparent size that falls to zero for a target only a pixel
or two wide. The detector reports where the target is (bearing, small error) and how big
it looks (size, larger error). The tracker turns apparent size into range by assuming a
typical drone size, so every range to a drone bigger or smaller than assumed is off by
the same fixed factor.
"""
import numpy as np

import config
from daa.geometry import unit


def camera_axes(own_vel):
    """Forward, left and up unit vectors of a camera looking along the velocity."""
    fwd = unit(own_vel)
    left = unit(np.cross([0.0, 0.0, 1.0], fwd))
    up = np.cross(fwd, left)
    return fwd, left, up


def in_view(rel_pos, own_vel, camera):
    """Is this point inside the picture? (rectangular image, ideal lens)"""
    fwd, left, up = camera_axes(own_vel)
    x, y, z = rel_pos @ fwd, rel_pos @ left, rel_pos @ up
    return bool(x > 0
                and abs(y) <= x * np.tan(np.radians(camera.hfov_deg / 2))
                and abs(z) <= x * np.tan(np.radians(camera.vfov_deg / 2)))


def detection_probability(size_px):
    """50 % at DETECT_50_PCT_SIZE_PX, rising towards 100 % for bigger targets and falling to 0 for tiny ones."""
    return 1.0 / (1.0 + (config.DETECT_50_PCT_SIZE_PX / np.maximum(size_px, 1e-9)) ** config.DETECT_STEEPNESS)


def observe(rel_pos, own_vel, true_size_m, rng, camera):
    """One camera frame. Returns (measured position relative to us, its covariance), or None if not detected."""
    if not in_view(rel_pos, own_vel, camera):
        return None
    fwd, left, up = camera_axes(own_vel)
    r = np.linalg.norm(rel_pos)
    size_px = camera.focal_px * true_size_m / r
    if rng.random() > detection_probability(size_px):
        return None                                     # missed in this frame

    # What the detector reports: direction (accurate) and apparent size (less so)
    sigma_angle = config.BEARING_NOISE_PX / camera.focal_px
    az = np.arctan2(rel_pos @ left, rel_pos @ fwd) + rng.normal(0, sigma_angle)
    el = np.arcsin((rel_pos @ up) / r) + rng.normal(0, sigma_angle)
    size_measured = max(size_px * (1 + rng.normal(0, config.SIZE_NOISE_FRACTION)), 0.5)

    # What the tracker makes of it: range from apparent size, assuming a typical drone
    range_est = camera.focal_px * config.ASSUMED_INTRUDER_SIZE_M / size_measured
    line_of_sight = np.cos(el) * np.cos(az) * fwd + np.cos(el) * np.sin(az) * left + np.sin(el) * up

    # Uncertainty: large along the line of sight (range from size), small across it (bearing).
    # Only the frame-to-frame size noise goes in here. A drone bigger or smaller than assumed
    # scales the whole track by a fixed factor that no filter can remove.
    sigma_range = range_est * config.SIZE_NOISE_FRACTION
    sigma_cross = range_est * sigma_angle
    e1 = unit(np.cross(line_of_sight, up if abs(line_of_sight @ up) < 0.9 else left))
    e2 = np.cross(line_of_sight, e1)
    basis = np.column_stack([line_of_sight, e1, e2])
    cov = basis @ np.diag([sigma_range**2, sigma_cross**2, sigma_cross**2]) @ basis.T
    return range_est * line_of_sight, cov
