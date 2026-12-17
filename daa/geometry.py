import numpy as np


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def closest_approach(rel_pos, rel_vel):
    """Time and distance of closest approach for straight line motion.

    rel_pos, rel_vel: intruder position and velocity relative to our drone.
    Distance at time t is |rel_pos + rel_vel t|; it is smallest at t = -(rel_pos . rel_vel) / |rel_vel|^2.
    """
    speed2 = float(rel_vel @ rel_vel)
    if speed2 < 1e-9:
        return np.inf, float(np.linalg.norm(rel_pos))
    t = -float(rel_pos @ rel_vel) / speed2
    return t, float(np.linalg.norm(rel_pos + rel_vel * max(t, 0.0)))


def direction_angles(v):
    """Azimuth (left positive) and elevation (up positive) of a direction, in degrees, with x forward."""
    return (float(np.degrees(np.arctan2(v[1], v[0]))),
            float(np.degrees(np.arctan2(v[2], np.hypot(v[0], v[1])))))
