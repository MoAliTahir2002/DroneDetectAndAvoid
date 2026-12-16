# Iteration 1 results (14 December 2026)

These files were produced by the first version of the design, before the changes described in the
project README ("Design history"). They are kept so the iteration can be traced.

- Camera: 4K sensor, 90 degree lens (+/-45 degrees, the exact edge of the field of regard).
- Alert logic: alert if the predicted miss distance was under 40 m within 15 s, using the
  tracker's range estimate as if it were exact.
- Encounters: one mixed set of 4,000 random encounters (`encounters.csv`); the requirements were
  checked on the subsets in scope (270 conflicts, 846 harmless encounters).
- Verdicts used the point estimate; both failed requirements also fail on their 95 % confidence
  intervals.

| Requirement | Result | Verdict |
|---|---|---|
| REQ-SEP-01 | 95.6 % of 270 conflicts resolved (95 % CI 92.4-97.4 %) | FAIL |
| REQ-FA-01 | 25.9 % of 846 harmless encounters caused a manoeuvre (95 % CI 23.0-28.9 %) | FAIL |
| REQ-LAT-01 | 0.2 s assumed | OPEN |
| REQ-FOR-01 | +/-45 degrees | PASS |
