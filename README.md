# Drone detect and avoid

Detect and avoid for a small autonomous drone, using one camera. The requirements, architecture and flight modes are modelled in SysML v2. The design is then tested in a Python simulation of thousands of encounters between drones, with each requirement checked against the results.

Where it stands: 3 of the 4 requirements pass. 99.5% of conflicts were resolved against a 99% requirement. 1.0% of harmless encounters caused a manoeuvre against a 5% limit. Latency is still open because it can only be measured once the detector runs on real hardware. The camera and detector figures are assumptions until they are calibrated on real drone video.

The system has five stages: camera, object detector, Kalman filter tracker, threat assessment and the flight controller. The drone switches between four modes (cruise, tracking, avoiding, resuming). Each encounter is simulated frame by frame at 30 frames per second.

## Requirements

| ID | Requirement |
|---|---|
| REQ-SEP-01 | Keep at least 20 m from the intruder in at least 99% of conflicts. Covers intruders up to 30 m/s that approach inside the field of regard |
| REQ-FA-01 | No more than 5% of harmless encounters cause a manoeuvre. Harmless means the intruder would pass at least 60 m away |
| REQ-LAT-01 | No more than 0.2 s from camera frame to manoeuvre command |
| REQ-FOR-01 | The camera covers at least ±45° either side of the flight path and ±20° above and below it |

## Results

The final design was tested on 9,000 encounters that were not used for any tuning. There were 3,000 conflicts, 3,000 harmless encounters and 3,000 faster or wider angle encounters outside the scope of the requirements. The pass/fail rule was set before the run. A requirement passes or fails only if its whole 95% confidence interval is on one side of the limit. Otherwise the result is inconclusive. The full report is in `results/verification.md`.

| Requirement | Result | Verdict |
|---|---|---|
| REQ-SEP-01 | 99.5% of 3,000 conflicts resolved (95% CI 99.2 to 99.7%). With no avoidance none are resolved | Pass |
| REQ-FA-01 | 1.0% of 3,000 harmless encounters caused a manoeuvre (95% CI 0.7 to 1.4%) | Pass |
| REQ-LAT-01 | 0.2 s assumed in every run. Needs measuring on a real detector | Open |
| REQ-FOR-01 | The camera covers ±50° x ±34° | Pass |

In a typical conflict the intruder is confirmed 373 m away. The alert comes 6.0 s before closest approach and the drone moves 57 m off its path (median values).

15 conflicts were not resolved. Each one can be replayed from its `encounter_id`.

- 11 were slow intruders (closing at 5 to 11 m/s) coming from 34 to 45° off the nose. They drifted out of the camera view well before closest approach. The tracker kept them for 8 s but the alert rule waits for the last safe moment, so the track was dropped first.
- 2 alerted slightly late and passed at 18.9 m and 19.95 m.
- 1 slow intruder near the nose was tracked the whole time. The alert rule came within 0.3 s of triggering but never did (closest pass 14.7 m).
- 1 small 0.33 m drone at the very edge of the field of regard (45°) was never confirmed.

The next design change would be an earlier alert for intruders that are about to leave the camera view.

Outside the requirements, 98 to 100% of conflicts inside the field of regard are resolved for intruders up to 40 m/s. This drops to 92% at 40 to 45 m/s. Outside the camera view the drone is blind, so conflicts from the side or behind mostly aren't resolved. Covering those would need more cameras or another sensor, which is why REQ-FOR-01 is limited to ±45°. Almost all false manoeuvres come from the largest drones (4.1% for 0.7 to 0.8 m drones) because they look closer than they are.

![Conflicts resolved against intruder speed](results/success_vs_speed.png)
![Conflicts resolved against approach direction](results/success_vs_direction.png)

## How the design changed

### First version

This used a 4K camera with a 90° lens. The alert rule was simple: manoeuvre if the predicted miss distance is under 40 m within the next 15 s, using the tracker's range estimate as if it were exact. Two requirements failed. The full results are kept in `results/iteration_1/`.

| Requirement | Result | Verdict |
|---|---|---|
| REQ-SEP-01 | 95.6% of 270 conflicts resolved (95% CI 92.4 to 97.4%) | Fail |
| REQ-FA-01 | 25.9% of 846 harmless encounters caused a manoeuvre (95% CI 23.0 to 28.9%) | Fail |

There were two causes.

1. Every unresolved conflict in scope came from 41 to 45° off the nose. With a 90° lens the ±45° requirement sits right at the edge of the image, so these intruders were seen late or drifted out of view.
2. One camera can't measure range directly. The tracker estimates it from how big the intruder looks, assuming a 0.5 m drone. A 0.8 m drone looks closer than it really is, so its predicted miss distance comes out too small. The old rule gave false manoeuvres for 55% of large drones and 1.5% of small ones.

### Second version

The camera was changed to an 8K sensor with a 100° lens, chosen from the trade study below. It gives 5° of margin beyond the ±45° requirement and can see a 0.3 m drone at 161 m (50% detection chance per frame).

The threat logic now works on time to closest approach instead of range. Time to go doesn't depend on the size guess. A wrong size scales the estimated range and closing speed by the same factor, so their ratio stays the same. The drone alerts when the time left is only just enough to move far enough sideways (latency + manoeuvre time + a 2 s margin). Three extra settings deal with a camera that measures direction well but range badly:

- Maturity gate. A track is only judged once its time to go is known to within 30%. This stops the rough first estimates of a new track from triggering a manoeuvre.
- Timing caution. Closest approach is treated as one standard deviation sooner than estimated, because acting late is worse than acting early.
- Size caution. Miss distances are worked out assuming a small 0.35 m drone and the drone aims for 25 m instead of 20 m. A 0.3 m drone then still passes 25 x 0.3 / 0.35 = 21.4 m away.

An alert also needs 3 threat frames in the last 5 rather than one.

The escape manoeuvre uses full acceleration away from where the intruder will pass. The direction is fixed when the alert is raised so noise can't make the drone weave. The manoeuvre is held until closest approach has clearly passed, even if the camera loses the intruder.

The tracker now keeps predicting an intruder for up to 8 s after it leaves the picture. New tracks start by assuming the intruder is hovering, with a wide uncertainty on its speed.

Testing was also changed. Each requirement has its own set of encounters and the pass/fail rule is fixed before the run. The settings were tuned on different random encounters from the final test (`05_threat_logic_sweep.py`), so the final result wasn't used to pick them.

## Camera trade study

A wider lens covers more sky but makes distant drones smaller in the image, so they're seen later. A higher resolution sensor puts more pixels on the same drone. To avoid a head on intruder at 30 m/s, our drone (15 m/s, 0.4 g manoeuvre) needs to confirm it about 173 m away (`01_detection_budget.py`).

| Camera | Coverage | 50% detection range, 0.3 m drone | 50% detection range, 0.5 m drone |
|---|---|---|---|
| 4K, 90° lens | ±45° x ±29° | 96 m | 160 m |
| 4K, 100° lens | ±50° x ±34° | 81 m | 134 m |
| 8K, 90° lens | ±45° x ±29° | 192 m | 320 m |
| 8K, 100° lens (chosen) | ±50° x ±34° | 161 m | 269 m |

For the smallest drone, the chosen camera's 161 m is a bit short of the 173 m needed head on at 30 m/s ([chart](results/detection_budget.png)). In the simulation this is still enough. At 30 frames per second a drone seen in a bit under half the frames still gives 3 detections in 5 frames within a fraction of a second.

All four cameras meet the field of regard requirement on paper. Each one then flew the same 500 conflicts and 500 harmless encounters with the same logic (`04_camera_trade_study.py`).

| Camera | Conflicts resolved (95% CI) | Harmless encounters with a manoeuvre (95% CI) |
|---|---|---|
| 4K, 90° lens | 93.4% (90.9 to 95.3) | 1.6% (0.8 to 3.1) |
| 4K, 100° lens | 93.6% (91.1 to 95.4) | 1.6% (0.8 to 3.1) |
| 8K, 90° lens | 97.6% (95.9 to 98.6) | 0.6% (0.2 to 1.7) |
| 8K, 100° lens (chosen) | 99.2% (98.0 to 99.7) | 0.4% (0.1 to 1.4) |

![Camera trade study](results/camera_trade_study.png)

Resolution made the biggest difference. At 4K small drones are seen too late. The wider lens then adds margin at the edge of the field of regard. These were separate encounters from the final test.

## Tuning the threat logic

Each variant changes one setting from the chosen design and flies the same 400 conflicts and 400 harmless encounters. These are tuning encounters, separate from the final test (`05_threat_logic_sweep.py`).

| Variant | Conflicts resolved (95% CI) | Harmless encounters with a manoeuvre (95% CI) |
|---|---|---|
| Chosen design | 99.5% (98.2 to 99.9) | 0.25% (0.0 to 1.4) |
| Maturity gate 40% | 99.5% (98.2 to 99.9) | 1.50% (0.7 to 3.2) |
| Maturity gate 50% | 99.8% (98.6 to 100.0) | 3.75% (2.3 to 6.1) |
| No timing caution | 98.5% (96.8 to 99.3) | 0.25% (0.0 to 1.4) |
| Size caution for a 0.30 m drone | 99.5% (98.2 to 99.9) | 5.00% (3.3 to 7.6) |
| No size caution (trust the 0.5 m guess) | 98.5% (96.8 to 99.3) | 0.00% (0.0 to 1.0) |

![Threat logic tuning](results/threat_logic_sweep.png)

The maturity gate has the biggest effect on false alerts. Loosening it from 30% to 50% made false manoeuvres 15 times more common (0.25% to 3.75%) for almost no gain in conflicts resolved. Timing caution costs nothing in false alerts and raises conflicts resolved from 98.5% to 99.5%. Size caution needs balancing. Assuming a 0.30 m drone pushes false manoeuvres up to 5%, while trusting the 0.5 m guess drops conflicts resolved to 98.5%.

## Files

| File | Contents |
|---|---|
| `model/drone_daa.sysml` | SysML v2 model: requirements, parts and ports, mode state machine, calculations, verification cases |
| `config.py` | All requirement and design values |
| `daa/sensor.py` | Camera and detector model: field of view, detection probability against apparent size, bearing and size errors |
| `daa/tracker.py` | Kalman filter (constant velocity) with track confirmation (3 of 5 frames), coasting and dropping |
| `daa/avoidance.py` | Closest approach prediction with its uncertainty, the threat rule, mode logic and the escape manoeuvre |
| `daa/encounter.py` | Random encounter geometry and the frame by frame simulation, including the 0.2 s latency |
| `01_detection_budget.py` | Detection budget for the camera table |
| `02_run_encounters.py` | Runs the 9,000 encounters. Each has its own seed so any one can be replayed |
| `03_verify_requirements.py` | Verification report (`results/verification.md`) and charts |
| `04_camera_trade_study.py` | Camera trade study |
| `05_threat_logic_sweep.py` | Threat logic tuning |
| `tests/test_daa.py` | 10 tests of the geometry, camera, tracker and threat logic |
| `results/iteration_1/` | Results from the first version |

## SysML model

`model/drone_daa.sysml` uses the SysML v2 textual notation. It has the four requirements with their values and constraints that can be checked. It also has the architecture (drone, camera, detector, tracker, threat assessment, flight controller) connected through ports. The mode state machine (cruise, tracking, avoiding, resuming) is the same one the Python code runs. There are two calculations, one for the detection range needed and one for the separation given by the size caution. Each requirement has a verification case saying how it is checked (simulation, analysis or inspection).

The model follows the patterns in the official SysML v2 examples but hasn't been checked in a SysML v2 tool yet. It can be opened in a SysML v2 editor such as [SysON](https://mbse-syson.org) or a SysML v2 extension for VS Code.

## Next step: real drone video

The detection numbers in `config.py` (50% detection at 6 pixels, bearing and size errors) are assumptions. The next phase is to train an object detector on a public drone dataset such as [Anti-UAV](https://github.com/ucas-vg/Anti-UAV) or [DUT Anti-UAV](https://github.com/wangdongdut/DUT-Anti-UAV). Measuring how often it finds drones of each size and how accurate its boxes are would replace those assumptions. The verification can then be run again.

## Running it

Needs Python 3.12 or newer.

```
python -m venv .venv
.venv\Scripts\activate              # Windows (macOS/Linux: source .venv/bin/activate)
pip install -r requirements.txt
pytest
python 01_detection_budget.py
python 02_run_encounters.py         # about 10 minutes on 2 CPU cores
python 03_verify_requirements.py
python 04_camera_trade_study.py     # about 5 minutes
python 05_threat_logic_sweep.py     # about 5 minutes
```

## Limitations

- One intruder at a time, flying in a straight line. No clutter, birds or false detections yet.
- Our drone is modelled as a point with speed and acceleration limits, not a full flight dynamics model.
- The camera and detector model is statistical until it's calibrated on real video. The 0.2 s latency is assumed, not measured.
- Intruders are 0.3 to 0.8 m drones. Anything smaller is outside the design.

## Author

Mohammed Ali Tahir, BEng Aerospace Engineering (First Class), Queen Mary University of London

[LinkedIn](https://www.linkedin.com/in/ali-tahir-545607240) | [GitHub](https://github.com/MoAliTahir2002)
