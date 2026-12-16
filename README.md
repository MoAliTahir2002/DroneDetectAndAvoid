# Drone detect-and-avoid: SysML model, camera tracking and Monte Carlo verification

**Status: iteration 2 complete (December 2026).** Three of the four requirements pass, including both that are checked by simulation: 99.5 % of conflicts resolved (99 % required) and 1.0 % false manoeuvres (5 % allowed). The fourth, latency, stays open until the detector runs on real hardware. The camera and detector numbers are assumptions until they are calibrated on real drone video (phase 2).

An autonomous drone shares the sky with other drones, some of them fast. This project designs a camera-based detect-and-avoid system and verifies it against written requirements, the way a systems engineer would:

1. **Requirements** in a SysML v2 model, each with a number that can be tested.
2. **Architecture and behaviour** in the same model: camera → AI detector → Kalman tracker → threat assessment → flight controller, and the cruise / tracking / avoiding / resuming modes.
3. **Analysis:** a detection budget that links the requirements to the camera choice.
4. **Simulation:** thousands of random encounters, flown frame by frame at 30 frames per second.
5. **Verification:** each requirement checked against the simulation, with a 95 % confidence interval and a pass/fail rule fixed in advance.
6. **Iteration:** iteration 1 failed two requirements. The causes were traced, the design was changed (a camera trade study and new threat logic), and the new design was verified on fresh encounters.

## Requirements

| ID | Requirement |
|---|---|
| REQ-SEP-01 | Keep at least 20 m from the intruder in at least 99 % of conflicts, for intruders up to 30 m/s that approach inside the field of regard |
| REQ-FA-01 | At most 5 % of harmless encounters (the intruder would pass at least 60 m away) cause a manoeuvre |
| REQ-LAT-01 | At most 0.2 s from camera frame to manoeuvre command |
| REQ-FOR-01 | The camera covers at least ±45° either side of the flight path and ±20° above and below it |

## Verification (iteration 2)

9,000 fresh encounters, none of them used for tuning (`results/verification.md`): 3,000 conflicts and 3,000 harmless encounters inside the scope of the requirements, plus 3,000 "explore" encounters beyond it. The verdict rule was fixed before the run: PASS or FAIL only if the whole 95 % confidence interval is on one side of the requirement; otherwise INCONCLUSIVE.

| Requirement | Result | Verdict |
|---|---|---|
| REQ-SEP-01 | 99.5 % of 3,000 conflicts resolved (95 % CI 99.2-99.7 %); 0 % with no avoidance | **PASS** |
| REQ-FA-01 | 1.0 % of 3,000 harmless encounters caused a manoeuvre (95 % CI 0.7-1.4 %) | **PASS** |
| REQ-LAT-01 | 0.2 s assumed in every run; to be measured on a real detector | OPEN |
| REQ-FOR-01 | The camera covers ±50° × ±34° | **PASS** |

In a typical conflict (medians), the intruder is confirmed 373 m away, the alert comes 6.0 s before the closest approach, and the drone moves 57 m off its path.

**The 15 conflicts that were not resolved** (each can be replayed from its `encounter_id`):

- 11 were slow intruders (closing at 5-11 m/s) coming from 34-45° off the nose. They drifted out of the picture well before the closest approach. The tracker remembered them for 8 s, but the alert rule waits for the last safe moment, so the track was dropped first.
- 2 raised an alert slightly late and passed 18.9 m and 19.95 m away instead of 20 m.
- 1 slow intruder near the nose was tracked throughout, but the alert rule came within 0.3 s of triggering and never did (14.7 m).
- 1 small (0.33 m) drone at the very edge of the field of regard (45°) was never confirmed.

So the next design step is an earlier alert for intruders that are about to leave the picture.

**Beyond the requirements:** inside the field of regard, 98-100 % of conflicts are resolved for intruders up to 40 m/s, falling to 92 % at 40-45 m/s. Outside the camera's view the drone is blind, so conflicts from the side or behind are mostly not resolved; covering them needs more cameras or another sensor, which is why the requirement is limited to ±45°. False manoeuvres come almost entirely from the largest drones (4.1 % for 0.7-0.8 m drones), which look closer than they are.

![Conflicts resolved against intruder speed](results/success_vs_speed.png)
![Conflicts resolved against approach direction](results/success_vs_direction.png)

## Design history: from iteration 1 to iteration 2

### Iteration 1 (14 December 2026)

A 4K camera with a 90° lens, and a simple alert rule: manoeuvre if the predicted miss distance is under 40 m within 15 s, treating the tracker's range estimate as exact. Two requirements failed (full results in `results/iteration_1/`):

| Requirement | Iteration 1 result | Verdict |
|---|---|---|
| REQ-SEP-01 | 95.6 % of 270 conflicts resolved (95 % CI 92.4-97.4 %) | FAIL |
| REQ-FA-01 | 25.9 % of 846 harmless encounters caused a manoeuvre (95 % CI 23.0-28.9 %) | FAIL |

There were two causes:

- **The edge of the picture.** Every unresolved conflict in scope came from 41-45° off the nose. With a 90° lens, the ±45° requirement sits exactly at the edge of the image, so intruders there were seen late or drifted out of view.
- **Range from size.** One camera cannot measure range, so the tracker estimates it from the intruder's apparent size, assuming a 0.5 m drone. A 0.8 m drone looks closer than it is, its predicted miss distance shrinks, and the old rule manoeuvred for it: 55 % false manoeuvres for large drones, 1.5 % for small ones.

### Iteration 2 (16 December 2026)

- **Camera.** A trade study of four options (below) chose an 8K sensor with a 100° lens: 5° of margin beyond the ±45° requirement, and enough pixels to see a 0.3 m drone from 161 m (50 % detection probability per frame).
- **Threat logic built on time, not range.** The time until closest approach does not depend on the size guess: a wrong size scales the estimated range and closing speed by the same factor, so their ratio is unchanged. The new rule raises an alert when the time left is only just enough to move far enough sideways (latency + manoeuvre time + a 2 s margin). Three cautious settings make it robust to a camera that measures direction well but range poorly:
  - *maturity gate:* a track is only judged once its time-to-go is known to within 30 %, so the wild first estimates of a new track cannot trigger a manoeuvre;
  - *timing caution:* the closest approach is treated as one standard deviation sooner than estimated, because acting late is worse than acting early;
  - *size caution:* predicted miss distances are converted assuming a small (0.35 m) drone, and the drone aims for 25 m rather than 20 m. Even a 0.3 m drone then passes 25 × 0.3 / 0.35 = 21.4 m away.

  An alert also needs 3 threat frames in the last 5, not one.
- **Escape manoeuvre.** Full acceleration away from where the intruder will pass, never towards it. The direction is fixed when the alert is raised, so noise cannot make the drone weave, and the manoeuvre is held until the closest approach has passed with confidence, even if the camera loses the intruder.
- **Tracker.** An intruder that leaves the picture (for example because we turned away from it) is remembered and predicted forward for up to 8 s. New tracks start by assuming a hovering intruder, with a wide uncertainty on its speed.
- **Verification method.** A separate set of encounters for each requirement's scope, a verdict rule fixed before the run, and tuning on different random encounters from the verification run (`05_threat_logic_sweep.py`), so the verification result was not used to choose the settings.

## Camera trade study

A wider lens watches more of the sky but makes distant drones smaller in the image, so they are seen later. A sharper sensor puts more pixels on the same drone. To dodge a head-on intruder at 30 m/s, our drone (15 m/s, 0.4 g manoeuvre) must confirm it about **173 m** away (`01_detection_budget.py`):

| Camera | Covers | Margin beyond ±45° | 50 % detection range, 0.3 m drone | 0.5 m drone |
|---|---|---|---|---|
| 4K, 90° lens | ±45° × ±29° | 0° | 96 m | 160 m |
| 4K, 100° lens | ±50° × ±34° | 5° | 81 m | 134 m |
| 8K, 90° lens | ±45° × ±29° | 0° | 192 m | 320 m |
| **8K, 100° lens (chosen)** | **±50° × ±34°** | **5°** | **161 m** | **269 m** |

For the smallest drone, even the chosen camera's 161 m is a little short of the 173 m needed head-on at 30 m/s ([chart](results/detection_budget.png)). The simulation shows the margin is enough in practice: at 30 frames per second, a drone seen in somewhat fewer than half the frames still gives three detections in five frames within a fraction of a second.

All four meet the field-of-regard requirement on paper, so each option then flew the same 500 conflicts and 500 harmless encounters with the same logic (`04_camera_trade_study.py`):

| Camera | Conflicts resolved (95 % CI) | Harmless encounters with a manoeuvre (95 % CI) |
|---|---|---|
| 4K, 90° lens | 93.4 % (90.9-95.3) | 1.6 % (0.8-3.1) |
| 4K, 100° lens | 93.6 % (91.1-95.4) | 1.6 % (0.8-3.1) |
| 8K, 90° lens | 97.6 % (95.9-98.6) | 0.6 % (0.2-1.7) |
| **8K, 100° lens (chosen)** | **99.2 % (98.0-99.7)** | **0.4 % (0.1-1.4)** |

![Camera trade study](results/camera_trade_study.png)

The sensor matters most: at 4K, small drones are seen too late. The wider lens then adds margin at the edge of the field of regard. The trade study used its own encounters, separate from the verification run.

## Tuning the threat logic

Each variant changes one setting from the chosen design and flies the same 400 conflicts and 400 harmless encounters. These are tuning encounters, separate from the verification run (`05_threat_logic_sweep.py`):

| Variant (one change from the chosen design) | Conflicts resolved (95 % CI) | Harmless encounters with a manoeuvre (95 % CI) |
|---|---|---|
| **Chosen design** | **99.5 % (98.2-99.9)** | **0.25 % (0.0-1.4)** |
| Maturity gate 40 % | 99.5 % (98.2-99.9) | 1.50 % (0.7-3.2) |
| Maturity gate 50 % | 99.8 % (98.6-100.0) | 3.75 % (2.3-6.1) |
| No timing caution | 98.5 % (96.8-99.3) | 0.25 % (0.0-1.4) |
| Size caution for a 0.30 m drone | 99.5 % (98.2-99.9) | 5.00 % (3.3-7.6) |
| No size caution (trust the 0.5 m guess) | 98.5 % (96.8-99.3) | 0.00 % (0.0-1.0) |

![Threat-logic tuning](results/threat_logic_sweep.png)

What the sweep shows:

- **The maturity gate is the main lever on false alerts.** Loosening it from 30 % to 50 % multiplies false manoeuvres by 15 (0.25 % to 3.75 %) for almost no gain in conflicts resolved.
- **Timing caution costs nothing in false alerts** and lifts conflicts resolved from 98.5 % to 99.5 %.
- **Size caution has a sweet spot.** Assuming a 0.30 m drone pushes false manoeuvres to 5 %; trusting the 0.5 m guess drops conflicts resolved to 98.5 %.

## How it works

| File | What it does |
|---|---|
| `model/drone_daa.sysml` | SysML v2 model: requirements, parts and ports, mode state machine, detection-range and separation calculations, verification cases |
| `config.py` | Every requirement and design value in one place |
| `daa/sensor.py` | Camera + detector: field of view, detection probability vs apparent size, bearing and size errors |
| `daa/tracker.py` | Kalman filter (constant velocity), track confirmation (3 of 5 frames), coasting and dropping |
| `daa/avoidance.py` | Closest-approach prediction with its uncertainty, the threat rule, the mode logic and the escape manoeuvre |
| `daa/encounter.py` | Random encounter geometry and the frame-by-frame simulation, including the 0.2 s latency |
| `01_detection_budget.py` | The detection budget in the camera table above |
| `02_run_encounters.py` | 9,000 encounters in three sets; each has its own seed, so any one can be replayed |
| `03_verify_requirements.py` | The verification table (`results/verification.md`) and charts |
| `04_camera_trade_study.py` | The camera trade study |
| `05_threat_logic_sweep.py` | The tuning record |
| `tests/test_daa.py` | 10 checks of the geometry, camera, tracker and threat logic |
| `results/iteration_1/` | The iteration 1 results, kept so the change can be traced |

## The SysML model

`model/drone_daa.sysml` is written in the SysML v2 textual notation. It holds:

- the four requirements, each with its numbers and a constraint that can be checked, grouped into one specification for the drone;
- the architecture: the drone and its camera, detector, tracker, threat assessment and flight controller, connected through ports;
- the mode state machine (cruise, tracking, avoiding, resuming), the same one the Python code runs;
- two calculations: the detection range needed, and the separation guaranteed by the size caution;
- a verification case for each requirement, saying how it is checked (simulation, analysis or inspection).

The model follows the patterns in the official SysML v2 examples, but it has not yet been run through a SysML v2 tool; to view and check it, open it in a SysML v2 editor such as the open-source [SysON](https://mbse-syson.org) or a SysML v2 extension for VS Code.

## Phase 2: calibrate the camera model on real drone video

The detection numbers in `config.py` (50 % detection at 6 pixels, bearing and size errors) are assumptions. Phase 2 trains an object detector on a public drone-tracking dataset such as [Anti-UAV](https://github.com/ucas-vg/Anti-UAV) or [DUT Anti-UAV](https://github.com/wangdongdut/DUT-Anti-UAV), measures how often it finds drones of each apparent size and how accurate its boxes are, and replaces the assumptions with those measurements. The verification is then run again.

## Run it yourself

Needs Python 3.12 or newer.

```
python -m venv .venv
.venv\Scripts\activate          (Windows)   or   source .venv/bin/activate   (macOS/Linux)
pip install -r requirements.txt
pytest
python 01_detection_budget.py
python 02_run_encounters.py       (about 10 minutes on 2 CPU cores; faster with more)
python 03_verify_requirements.py
python 04_camera_trade_study.py   (about 5 minutes)
python 05_threat_logic_sweep.py   (about 5 minutes)
```

## Limitations

- One intruder at a time, flying in a straight line; no clutter, birds or false detections yet.
- Our drone is modelled as a point with a speed and acceleration limit, not a full flight-dynamics model.
- The camera and detector model is statistical until phase 2, and the 0.2 s latency is assumed, not measured.
- Intruders are 0.3-0.8 m drones; smaller ones are outside the design.

## Author

Mohammed Ali Tahir, BEng Aerospace Engineering (First Class), Queen Mary University of London  
[LinkedIn](https://www.linkedin.com/in/ali-tahir-545607240) · [GitHub](https://github.com/MoAliTahir2002)
