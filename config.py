"""All requirements, design choices and assumptions in one place.

The requirement values match model/drone_daa.sysml. Every camera and detector number is
an assumption until it is calibrated on real drone video (phase 2).
"""
import math
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RESULTS_DIR = ROOT / "results"

# --- Requirements (see model/drone_daa.sysml) --------------------------------------------
REQ_SEP_MIN_SEPARATION_M = 20.0       # REQ-SEP-01: keep at least 20 m from an intruder...
REQ_SEP_SUCCESS_RATE = 0.99           # ...in at least 99 % of conflict encounters...
REQ_SEP_MAX_INTRUDER_SPEED_MS = 30.0  # ...with intruders up to 30 m/s that approach inside the field of regard
REQ_FA_MAX_FALSE_ALERT_RATE = 0.05    # REQ-FA-01: at most 5 % of harmless encounters trigger a manoeuvre
REQ_FA_HARMLESS_MISS_M = 60.0         #   "harmless" = would pass at least 60 m away with no action
REQ_LAT_MAX_LATENCY_S = 0.2           # REQ-LAT-01: camera frame to manoeuvre command
REQ_FOR_HALF_AZIMUTH_DEG = 45.0       # REQ-FOR-01: watch +/-45 deg either side of the flight path...
REQ_FOR_HALF_ELEVATION_DEG = 20.0     # ...and +/-20 deg above and below it

# --- Own drone ----------------------------------------------------------------------------
OWN_SPEED_MS = 15.0
OWN_MAX_SPEED_MS = 22.0
OWN_MAX_ACCEL_MS2 = 4.0               # manoeuvre limit (about 0.4 g)
DAA_LATENCY_S = 0.2                   # assumed camera-to-command delay: the most REQ-LAT-01 allows


# --- Camera: the main design decision -------------------------------------------------------
@dataclass(frozen=True)
class Camera:
    """A forward-looking camera. More pixels see further; a wider lens watches more sky."""
    name: str
    image_width_px: int
    hfov_deg: float                   # horizontal field of view
    aspect_ratio: float = 16 / 9
    frame_rate_hz: float = 30.0

    @property
    def focal_px(self):
        """Focal length in pixels: an object of width D at range r appears focal_px * D / r pixels wide."""
        return (self.image_width_px / 2) / math.tan(math.radians(self.hfov_deg / 2))

    @property
    def vfov_deg(self):
        return 2 * math.degrees(math.atan(math.tan(math.radians(self.hfov_deg / 2)) / self.aspect_ratio))


CAMERA_OPTIONS = [
    Camera("4K, 90 deg lens", 3840, 90.0),      # the iteration 1 design
    Camera("4K, 100 deg lens", 3840, 100.0),
    Camera("8K, 90 deg lens", 7680, 90.0),
    Camera("8K, 100 deg lens", 7680, 100.0),
]

# --- Detector (assumptions until calibrated on real drone video) ---------------------------
DETECT_50_PCT_SIZE_PX = 6.0           # an intruder this many pixels wide is detected in 50 % of frames
DETECT_STEEPNESS = 4.0                # how sharply detection falls away for smaller targets
BEARING_NOISE_PX = 1.0                # error in where the detector puts the box centre
SIZE_NOISE_FRACTION = 0.2             # error in the box size
ASSUMED_INTRUDER_SIZE_M = 0.5         # the tracker guesses range from apparent size...
TRUE_INTRUDER_SIZE_RANGE_M = (0.3, 0.8)   # ...but real drones vary, so its ranges are off by a fixed factor

# --- Tracker -------------------------------------------------------------------------------
CONFIRM_HITS, CONFIRM_WINDOW = 3, 5   # confirm a track after 3 detections in the last 5 frames
DROP_AFTER_MISSING_S = 0.5            # drop it after 0.5 s without a detection while it should be in view
COAST_LIMIT_S = 8.0                   # remember an intruder that left the picture for up to 8 s
TRACKER_ACCEL_NOISE_MS2 = 3.0         # how hard the tracker assumes the intruder might manoeuvre
INITIAL_SPEED_UNCERTAINTY_MS = 30.0   # before its speed is measured, assume the intruder is hovering, +/- this


# --- Alerting and avoidance logic -----------------------------------------------------------
@dataclass(frozen=True)
class Design:
    """One complete design: a camera plus the settings of the alerting logic."""
    camera: Camera
    separation_margin_m: float = 5.0  # aim to miss by the required 20 m plus this margin...
    assumed_min_size_m: float = 0.35  # ...assuming the intruder is at least this small (closer than it looks).
    #   A 0.3 m drone is then still guaranteed 20 m: (0.3 / 0.35) x 25 m = 21.4 m.
    time_margin_s: float = 2.0        # alert this long before the last moment a manoeuvre could still work
    time_sigmas: float = 1.0          # treat the closest approach as this many standard deviations sooner than estimated
    max_relative_time_error: float = 0.3  # only judge a track once its time-to-go is known to within 30 %


ALERT_PERSIST_HITS, ALERT_PERSIST_WINDOW = 3, 5   # alert on 3 threat frames in the last 5, not on one
PASSED_MARGIN_S = 0.5                 # keep the manoeuvre this long after the predicted closest approach

DESIGN = Design(camera=CAMERA_OPTIONS[3])         # the selected design (iteration 2)

# --- Encounter Monte Carlo -------------------------------------------------------------------
RANDOM_SEED = 42
N_ENCOUNTERS_PER_SET = 3000
TIME_TO_CLOSEST_APPROACH_S = 20.0     # every encounter starts 20 s before the closest approach
INTRUDER_CLIMB_RANGE_DEG = (-10.0, 10.0)
ENCOUNTER_SETS = {
    # Scope of REQ-SEP-01: conflicts, intruders up to 30 m/s, approaching inside the field of regard
    "conflict": {"speed_ms": (5.0, REQ_SEP_MAX_INTRUDER_SPEED_MS), "miss_m": (0.0, REQ_SEP_MIN_SEPARATION_M),
                 "inside_field_of_regard": True},
    # Scope of REQ-FA-01: the same traffic, but passing 60-100 m away
    "harmless": {"speed_ms": (5.0, REQ_SEP_MAX_INTRUDER_SPEED_MS), "miss_m": (REQ_FA_HARMLESS_MISS_M, 100.0),
                 "inside_field_of_regard": True},
    # Beyond the requirements: faster intruders from any direction, to see where the design breaks
    "explore": {"speed_ms": (5.0, 45.0), "miss_m": (0.0, REQ_SEP_MIN_SEPARATION_M),
                "inside_field_of_regard": False},
}
ENCOUNTERS_FILE = RESULTS_DIR / "encounters.csv"
