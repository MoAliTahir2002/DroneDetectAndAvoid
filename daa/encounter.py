"""One encounter between our drone and an intruder, simulated frame by frame.

Geometry: our drone flies straight along +x at OWN_SPEED_MS. The intruder flies in a straight
line at its own speed and heading, set up so that, if nobody manoeuvred, it would pass a chosen
"nominal miss distance" away from us after TIME_TO_CLOSEST_APPROACH_S. Each frame:

    camera observes -> tracker updates -> mode logic decides -> (after the latency) drone flies it
"""
from collections import deque

import numpy as np

import config
from daa import sensor
from daa.avoidance import Command, DetectAndAvoid, flight_controller
from daa.geometry import direction_angles, unit
from daa.tracker import Tracker


def sample_encounter(rng, kind):
    """Random encounter of one kind from config.ENCOUNTER_SETS ('conflict', 'harmless' or 'explore')."""
    spec = config.ENCOUNTER_SETS[kind]
    own_vel = np.array([config.OWN_SPEED_MS, 0.0, 0.0])
    while True:
        speed = rng.uniform(*spec["speed_ms"])
        heading = rng.uniform(-np.pi, np.pi)
        climb = np.radians(rng.uniform(*config.INTRUDER_CLIMB_RANGE_DEG))
        int_vel = speed * np.array([np.cos(climb) * np.cos(heading), np.cos(climb) * np.sin(heading), np.sin(climb)])
        rel_vel = int_vel - own_vel
        if np.linalg.norm(rel_vel) < 3.0:               # almost no closing speed: not an encounter
            continue
        azimuth, elevation = direction_angles(-rel_vel)  # the direction the intruder comes from, seen from us
        inside = (abs(azimuth) <= config.REQ_FOR_HALF_AZIMUTH_DEG
                  and abs(elevation) <= config.REQ_FOR_HALF_ELEVATION_DEG)
        if inside or not spec["inside_field_of_regard"]:
            break
    miss = rng.uniform(*spec["miss_m"])
    u = rng.normal(size=3)
    side = unit(u - (u @ unit(rel_vel)) * unit(rel_vel))  # a random direction at right angles to the relative motion
    rel_pos0 = miss * side - rel_vel * config.TIME_TO_CLOSEST_APPROACH_S   # so the miss happens at that time
    return {
        "kind": kind, "intruder_speed_ms": speed, "nominal_miss_m": miss,
        "closing_speed_ms": float(np.linalg.norm(rel_vel)),
        "approach_azimuth_deg": azimuth, "approach_elevation_deg": elevation,
        "inside_field_of_regard": inside,
        "true_size_m": rng.uniform(*config.TRUE_INTRUDER_SIZE_RANGE_M),
        "_rel_pos0": rel_pos0, "_int_vel": int_vel,
    }


def simulate(enc, rng, design=config.DESIGN, avoid=True):
    """Fly one encounter and return what happened. avoid=False flies straight, for comparison."""
    camera = design.camera
    dt = 1.0 / camera.frame_rate_hz
    cruise_vel = np.array([config.OWN_SPEED_MS, 0.0, 0.0])
    own_pos, own_vel, own_accel = np.zeros(3), cruise_vel.copy(), np.zeros(3)
    int_pos, int_vel = enc["_rel_pos0"].copy(), enc["_int_vel"]
    tracker, logic = Tracker(), DetectAndAvoid(design)
    in_transit = deque([Command()] * int(round(config.DAA_LATENCY_S / dt)))   # commands still in the pipeline
    out = {"detected": False, "confirmed_range_m": np.nan, "alert_range_m": np.nan,
           "alert_time_to_go_s": np.nan, "manoeuvred": False, "max_deviation_m": 0.0}
    min_separation = np.inf

    for step in range(int((config.TIME_TO_CLOSEST_APPROACH_S + 6.0) / dt)):
        now = step * dt
        rel = int_pos - own_pos
        min_separation = min(min_separation, float(np.linalg.norm(rel)))

        measurement = sensor.observe(rel, own_vel, enc["true_size_m"], rng, camera)
        tracker.step(dt, measurement, own_vel, own_accel, lambda p: sensor.in_view(p, own_vel, camera))
        command = logic.step(now, tracker, own_vel, cruise_vel)

        out["detected"] |= measurement is not None
        if tracker.confirmed and np.isnan(out["confirmed_range_m"]):
            out["confirmed_range_m"] = float(np.linalg.norm(rel))
        if logic.alert_time is not None and np.isnan(out["alert_range_m"]):
            out["alert_range_m"] = float(np.linalg.norm(rel))
            out["alert_time_to_go_s"] = config.TIME_TO_CLOSEST_APPROACH_S - now

        in_transit.append(command)                       # this frame's decision...
        command = in_transit.popleft()                   # ...is flown DAA_LATENCY_S later
        if not avoid:
            command = Command()
        out["manoeuvred"] |= command.mode == "avoiding"

        wanted = own_vel + flight_controller(command, own_vel, cruise_vel, dt) * dt
        speed = np.linalg.norm(wanted)
        new_vel = wanted if speed <= config.OWN_MAX_SPEED_MS else wanted * config.OWN_MAX_SPEED_MS / speed
        own_accel = (new_vel - own_vel) / dt             # what the drone actually flew (the tracker is told)
        own_pos = own_pos + own_vel * dt + 0.5 * own_accel * dt**2
        own_vel = new_vel
        int_pos = int_pos + int_vel * dt
        out["max_deviation_m"] = max(out["max_deviation_m"], float(np.linalg.norm(own_pos - cruise_vel * (now + dt))))

    out["min_separation_m"] = min_separation
    return out
