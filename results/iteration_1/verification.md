# Requirements verification

4000 simulated encounters (encounters.csv). Sensor values are assumptions until calibrated on real drone video.

| Requirement   | Criterion                                                                           | Method                             | Result                                                    | Verdict   |
|:--------------|:------------------------------------------------------------------------------------|:-----------------------------------|:----------------------------------------------------------|:----------|
| REQ-SEP-01    | >= 20 m separation in >= 99% of conflicts (intruders <= 30 m/s, inside camera view) | Monte Carlo simulation             | 95.6% of 270 (95 % CI 92.4% to 97.4%); 0 % without avoidance | FAIL      |
| REQ-FA-01     | <= 5% of harmless encounters (miss >= 60 m) cause a manoeuvre                       | Monte Carlo simulation             | 25.9% of 846 (95 % CI 23.0% to 28.9%)                        | FAIL      |
| REQ-LAT-01    | <= 0.2 s from camera frame to command                                               | Design (modelled as a fixed delay) | 0.2 s assumed; to be measured on the real detector        | OPEN      |
| REQ-FOR-01    | Camera covers >= ±45 deg of the flight path                                       | Inspection of the design           | ±45 deg                                                 | PASS      |
