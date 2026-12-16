"""Checks on the detect-and-avoid building blocks: run  pytest  from the project folder."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import config  # noqa: E402
from daa import sensor  # noqa: E402
from daa.avoidance import DetectAndAvoid, Prediction, escape_direction, predict_closest_approach  # noqa: E402
from daa.encounter import sample_encounter, simulate  # noqa: E402
from daa.geometry import closest_approach  # noqa: E402
from daa.tracker import Tracker  # noqa: E402

CAMERA = config.DESIGN.camera
OWN_VEL = np.array([config.OWN_SPEED_MS, 0.0, 0.0])


def test_closest_approach_for_a_crossing_target():
    # 100 m ahead, 10 m to the left, coming straight back at 20 m/s: passes 10 m away after 5 s
    t, d = closest_approach(np.array([100.0, 10.0, 0.0]), np.array([-20.0, 0.0, 0.0]))
    assert abs(t - 5.0) < 1e-9 and abs(d - 10.0) < 1e-9


def test_selected_camera_covers_the_field_of_regard():
    assert CAMERA.hfov_deg / 2 >= config.REQ_FOR_HALF_AZIMUTH_DEG
    assert CAMERA.vfov_deg / 2 >= config.REQ_FOR_HALF_ELEVATION_DEG


def test_detection_is_50_percent_at_the_design_size_and_rises_with_size():
    assert abs(sensor.detection_probability(config.DETECT_50_PCT_SIZE_PX) - 0.5) < 1e-9
    assert sensor.detection_probability(2) < 0.02 < sensor.detection_probability(12)


def test_target_behind_us_is_never_seen():
    rng = np.random.default_rng(0)
    assert all(sensor.observe(np.array([-50.0, 0, 0]), OWN_VEL, 0.5, rng, CAMERA) is None for _ in range(100))


def test_tracker_time_to_go_is_unbiased_and_honest_about_its_uncertainty():
    # The alert logic relies on the time to closest approach AND on how uncertain it is.
    # Over 50 runs of a head-on 30 m/s closure, checked 5 s before closest approach:
    errors, sigmas = [], []
    for seed in range(50):
        rng, tracker, dt = np.random.default_rng(seed), Tracker(), 1 / CAMERA.frame_rate_hz
        rel_pos, rel_vel = np.array([300.0, 20.0, 0.0]), np.array([-30.0, 0.0, 0.0])
        for _ in range(150):                               # 5 seconds of frames
            z = sensor.observe(rel_pos, OWN_VEL, 0.5, rng, CAMERA)
            tracker.step(dt, z, OWN_VEL, np.zeros(3), lambda p: sensor.in_view(p, OWN_VEL, CAMERA))
            rel_pos = rel_pos + rel_vel * dt
        assert tracker.confirmed
        estimate = predict_closest_approach(tracker.x, tracker.P)
        errors.append(estimate.time_s - closest_approach(rel_pos, rel_vel)[0])
        sigmas.append(estimate.time_sigma_s)
    errors, sigmas = np.array(errors), np.array(sigmas)
    assert abs(errors.mean()) < 0.3                        # no systematic error (seconds)
    assert np.mean(np.abs(errors) <= 2 * sigmas) >= 0.9    # about 95 % expected if the uncertainty is honest


def test_the_size_rule_still_protects_the_smallest_drone():
    # Predicted miss distances assume a 0.5 m drone. A 0.3 m drone looks further away than it is,
    # so a pass that the logic accepts as safe must still clear 20 m for the smallest drone.
    logic = DetectAndAvoid(config.DESIGN)
    accepted_miss = (config.REQ_SEP_MIN_SEPARATION_M + config.DESIGN.separation_margin_m) \
        * config.ASSUMED_INTRUDER_SIZE_M / config.DESIGN.assumed_min_size_m
    assert abs(logic.deviation_needed(accepted_miss)) < 1e-9
    smallest = config.TRUE_INTRUDER_SIZE_RANGE_M[0]
    assert accepted_miss * smallest / config.ASSUMED_INTRUDER_SIZE_M >= config.REQ_SEP_MIN_SEPARATION_M


def test_escape_never_heads_towards_the_intruder():
    rng = np.random.default_rng(3)
    for _ in range(200):
        rel_pos, rel_vel = rng.normal(0, 50, 3), rng.normal(0, 10, 3)
        t, _ = closest_approach(rel_pos, rel_vel)
        miss_vector = rel_pos + rel_vel * max(t, 0)
        p = Prediction(t, 1.0, miss_vector, float(np.linalg.norm(miss_vector)), 1.0)
        direction = escape_direction(p, rel_pos, rel_vel, OWN_VEL)
        assert abs(np.linalg.norm(direction) - 1) < 1e-9
        assert direction @ rel_pos <= 1e-9


def head_on(miss=5.0, speed=25.0):
    own_v, int_v = OWN_VEL, np.array([-speed, 0, 0])
    return {"true_size_m": 0.5, "_int_vel": int_v,
            "_rel_pos0": np.array([0, miss, 0]) - (int_v - own_v) * config.TIME_TO_CLOSEST_APPROACH_S}


def test_avoidance_resolves_a_head_on_conflict():
    with_daa = simulate(head_on(), np.random.default_rng(2), avoid=True)
    without = simulate(head_on(), np.random.default_rng(2), avoid=False)
    assert without["min_separation_m"] < 6
    assert with_daa["manoeuvred"] and with_daa["min_separation_m"] >= config.REQ_SEP_MIN_SEPARATION_M


def test_harmless_slow_crossing_does_not_trigger_a_manoeuvre():
    out = simulate(head_on(miss=90.0, speed=10.0), np.random.default_rng(4))
    assert not out["manoeuvred"]


def test_encounter_sets_match_their_definitions():
    rng = np.random.default_rng(5)
    for kind, spec in config.ENCOUNTER_SETS.items():
        for _ in range(50):
            e = sample_encounter(rng, kind)
            assert spec["speed_ms"][0] <= e["intruder_speed_ms"] <= spec["speed_ms"][1]
            assert spec["miss_m"][0] <= e["nominal_miss_m"] <= spec["miss_m"][1]
            if spec["inside_field_of_regard"]:
                assert e["inside_field_of_regard"]
