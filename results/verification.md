# Requirements verification (iteration 2)

Design: 8K, 100 deg lens; alert logic as in `config.py`. 9000 simulated encounters in `encounters.csv`. Camera and detector values are assumptions until they are calibrated on real drone video.

Verdict rule (fixed before the run): PASS or FAIL only if the whole 95 % confidence interval is on one side of the requirement; otherwise INCONCLUSIVE.

| Requirement   | Criterion                                                                                  | Method                               | Result                                                            | Verdict   |
|:--------------|:-------------------------------------------------------------------------------------------|:-------------------------------------|:------------------------------------------------------------------|:----------|
| REQ-SEP-01    | >= 20 m separation in >= 99% of conflicts (intruders <= 30 m/s inside the field of regard) | Monte Carlo simulation               | 99.50% of 3000 (95 % CI 99.18% to 99.70%); 0 % with no avoidance  | PASS      |
| REQ-FA-01     | <= 5% of harmless encounters (miss >= 60 m) cause a manoeuvre                              | Monte Carlo simulation               | 1.00% of 3000 (95 % CI 0.70% to 1.42%)                            | PASS      |
| REQ-LAT-01    | <= 0.2 s from camera frame to manoeuvre command                                            | Analysis (modelled as a fixed delay) | 0.2 s assumed in every run; must be measured on the real detector | OPEN      |
| REQ-FOR-01    | Camera covers +/-45 deg azimuth and +/-20 deg elevation                                    | Inspection of the design             | +/-50 deg x +/-34 deg                                             | PASS      |

Conflicts not resolved: 15 of 3000. Closest pass: 6.9 m (intruder 0.45 m wide at 12 m/s, closing at 5 m/s).

Every unresolved conflict (replay one with its encounter_id):

|   encounter_id |   true_size_m |   intruder_speed_ms |   closing_speed_ms |   approach_azimuth_deg |   nominal_miss_m |   confirmed_range_m |   alert_time_to_go_s |   min_separation_m |
|---------------:|--------------:|--------------------:|-------------------:|-----------------------:|-----------------:|--------------------:|---------------------:|-------------------:|
|            377 |          0.33 |               22.03 |              29.88 |                  44.95 |            19.44 |              nan    |                nan   |              19.44 |
|            438 |          0.71 |               11.67 |               4.76 |                 -37.26 |            17.52 |               96.58 |                nan   |              17.52 |
|            635 |          0.31 |               11.33 |               5.18 |                 -35.95 |            19.84 |              104.95 |                nan   |              19.84 |
|           1167 |          0.58 |               11.29 |               5.85 |                  41.3  |            15.88 |              117.65 |                nan   |              15.88 |
|           1251 |          0.33 |               11.39 |               3.83 |                   0.16 |             4.87 |               76.4  |                  6   |              18.94 |
|           1379 |          0.45 |               12.09 |               4.78 |                  43.37 |             6.87 |               95.57 |                nan   |               6.87 |
|           1463 |          0.32 |               10.08 |              10.69 |                 -42.19 |            19.38 |              212.6  |                nan   |              19.38 |
|           1576 |          0.56 |               10.31 |               9.39 |                  42.75 |            14.75 |              187.37 |                nan   |              14.75 |
|           1683 |          0.8  |               11.22 |               4.02 |                   7.36 |            14.7  |               81.4  |                nan   |              14.7  |
|           1965 |          0.59 |               11.66 |               5.11 |                 -39.34 |            13.81 |              102.78 |                nan   |              13.81 |
|           2018 |          0.42 |               11.05 |               6.65 |                 -41.08 |            14.24 |              133.23 |                nan   |              14.24 |
|           2064 |          0.6  |               10.43 |               7.42 |                  38.81 |            13.24 |              148.51 |                nan   |              13.24 |
|           2223 |          0.36 |               10.74 |               4.82 |                 -21.78 |             6.49 |               96.22 |                  5.1 |              19.95 |
|           2390 |          0.77 |                9.63 |               7.96 |                  34.11 |            18.76 |              159.82 |                nan   |              18.76 |
|           2676 |          0.67 |               10.72 |               8.76 |                 -44.16 |            12.41 |              174.98 |                nan   |              12.41 |

