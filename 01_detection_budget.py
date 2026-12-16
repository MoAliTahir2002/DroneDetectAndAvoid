"""Step 1 (analysis): how far away must the camera find an intruder, and how far can each camera see?

Range needed. Against a drone heading straight at us, our drone must confirm the track,
pass the decision to the flight controller, then move sideways far enough:
    t_confirm   = 3 frames
    t_latency   = camera-to-command delay (REQ-LAT-01)
    t_manoeuvre = sqrt(2 * d / a_max), the time to move d metres sideways from rest,
                  with d = required separation + margin
    range needed = closing speed * (t_confirm + t_latency + t_manoeuvre)
Head-on is the worst case: the closing speed is our speed plus the intruder's.

Range available. A drone of width D appears focal_px * D / r pixels wide at range r, so the
range at which the detector finds it in 50 % of frames is focal_px * D / s50. More pixels or
a narrower lens give a longer focal length: the camera sees further, but a narrower lens
covers fewer directions.

Run:  python 01_detection_budget.py
"""
import json

import numpy as np

import config
from plotstyle import AQUA, BLUE, INK_2, ORANGE, plt

SMALL, TYPICAL = config.TRUE_INTRUDER_SIZE_RANGE_M[0], config.ASSUMED_INTRUDER_SIZE_M
COLOURS = [INK_2, AQUA, ORANGE, BLUE]                    # one per camera option, selected design last


def range_needed(intruder_speed_ms, camera=config.DESIGN.camera):
    deviation = config.REQ_SEP_MIN_SEPARATION_M + config.DESIGN.separation_margin_m
    t_confirm = config.CONFIRM_HITS / camera.frame_rate_hz
    t_manoeuvre = np.sqrt(2 * deviation / config.OWN_MAX_ACCEL_MS2)
    return (config.OWN_SPEED_MS + intruder_speed_ms) * (t_confirm + config.DAA_LATENCY_S + t_manoeuvre)


def detection_range_50(camera, size_m):
    return camera.focal_px * size_m / config.DETECT_50_PCT_SIZE_PX


def main():
    config.RESULTS_DIR.mkdir(exist_ok=True)
    speeds = np.linspace(0, 45, 91)
    need = range_needed(speeds)
    at_requirement = float(range_needed(config.REQ_SEP_MAX_INTRUDER_SPEED_MS))

    rows = []
    for cam in config.CAMERA_OPTIONS:
        small, typical = detection_range_50(cam, SMALL), detection_range_50(cam, TYPICAL)
        rows.append({"camera": cam.name, "covers_azimuth_deg": round(cam.hfov_deg / 2, 1),
                     "covers_elevation_deg": round(cam.vfov_deg / 2, 1),
                     "meets_field_of_regard": bool(cam.hfov_deg / 2 >= config.REQ_FOR_HALF_AZIMUTH_DEG
                                                   and cam.vfov_deg / 2 >= config.REQ_FOR_HALF_ELEVATION_DEG),
                     "edge_margin_deg": round(cam.hfov_deg / 2 - config.REQ_FOR_HALF_AZIMUTH_DEG, 1),
                     f"range_50pct_{SMALL}m_drone_m": round(small),
                     f"range_50pct_{TYPICAL}m_drone_m": round(typical)})

    fig, ax = plt.subplots(figsize=(8.5, 5))
    ax.plot(speeds, need, color=INK_2, linewidth=2.5)
    ax.text(speeds[-1], need[-1], "  range needed\n  (head-on)", color=INK_2, va="center", fontsize=9)
    for cam, colour in zip(config.CAMERA_OPTIONS, COLOURS):
        r = detection_range_50(cam, SMALL)
        ax.axhline(r, color=colour, linewidth=2, linestyle="--" if cam != config.DESIGN.camera else "-")
        ax.text(0.5, r, f"{cam.name}: {r:.0f} m", color=colour, va="bottom", fontsize=9)
    ax.axvline(config.REQ_SEP_MAX_INTRUDER_SPEED_MS, color=INK_2, linewidth=1)
    ax.text(config.REQ_SEP_MAX_INTRUDER_SPEED_MS, 12, " required: intruders up to 30 m/s", color=INK_2, fontsize=9)
    ax.set_xlim(0, 56)
    ax.set_ylim(0, max(need.max(), max(detection_range_50(c, SMALL) for c in config.CAMERA_OPTIONS)) * 1.15)
    ax.set(xlabel="Intruder speed (m/s)", ylabel="Range (m)",
           title=f"Detection budget for the smallest drone ({SMALL} m): range where each camera "
                 f"finds it in 50 % of frames")
    fig.tight_layout(); fig.savefig(config.RESULTS_DIR / "detection_budget.png"); plt.close(fig)

    summary = {"range_needed_head_on_at_30ms_m": round(at_requirement, 1), "cameras": rows}
    (config.RESULTS_DIR / "detection_budget.json").write_text(json.dumps(summary, indent=2))
    print(f"Range needed head-on against a 30 m/s intruder: {at_requirement:.0f} m\n")
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
