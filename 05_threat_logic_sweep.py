"""Step 5 (tuning record): why the threat logic uses the values in config.py.

The threat logic has three cautious settings (see daa/avoidance.py):
- maturity gate: only judge a track once its time-to-go is known to within 30 %;
- timing caution: treat the closest approach as one standard deviation sooner than estimated;
- size caution: convert predicted miss distances assuming a small (0.35 m) intruder.

Each variant below changes one setting and flies the same encounters. These are the TUNING
encounters (seed 7), kept separate from the verification run (seed 42) and the camera trade
study (seed 43), so the verification result was not used to choose the settings.

Run:  python 05_threat_logic_sweep.py      (uses all CPU cores; a few minutes)
"""
import os
import time
from dataclasses import replace
from multiprocessing import Pool

import numpy as np
import pandas as pd

import config
from plotstyle import rate_dot_chart

N_PER_SET = 400
TUNING_SEED = 7

VARIANTS = [
    ("Chosen design", {}),
    ("Maturity gate 40 %", {"max_relative_time_error": 0.4}),
    ("Maturity gate 50 %", {"max_relative_time_error": 0.5}),
    ("No timing caution", {"time_sigmas": 0.0}),
    ("Size caution 0.30 m", {"assumed_min_size_m": 0.30}),
    ("No size caution (0.5 m)", {"assumed_min_size_m": 0.50}),
]


def run_one(task):
    from daa.encounter import sample_encounter, simulate
    variant_index, kind, i = task
    design = replace(config.DESIGN, **VARIANTS[variant_index][1])
    rng = np.random.default_rng([TUNING_SEED, list(config.ENCOUNTER_SETS).index(kind), i])
    enc = sample_encounter(rng, kind)
    out = simulate(enc, rng, design)
    return {"variant": VARIANTS[variant_index][0], "kind": kind, "encounter_id": i,
            "resolved": out["min_separation_m"] >= config.REQ_SEP_MIN_SEPARATION_M,
            "manoeuvred": out["manoeuvred"]}


def wilson(k, n, z=1.96):
    p = k / n
    centre = (p + z**2 / (2 * n)) / (1 + z**2 / n)
    half = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / (1 + z**2 / n)
    return max(centre - half, 0.0), min(centre + half, 1.0)   # clamp rounding error at 0 and 1


def main():
    config.RESULTS_DIR.mkdir(exist_ok=True)
    tasks = [(v, kind, i) for v in range(len(VARIANTS))
             for kind in ("conflict", "harmless") for i in range(N_PER_SET)]
    print(f"{len(VARIANTS)} variants x {N_PER_SET} conflicts and {N_PER_SET} harmless encounters "
          f"on {os.cpu_count()} CPU cores...")
    t0, rows = time.perf_counter(), []
    with Pool(os.cpu_count() or 1) as pool:
        for k, row in enumerate(pool.imap_unordered(run_one, tasks, chunksize=16), 1):
            rows.append(row)
            if k % 1000 == 0 or k == len(tasks):
                print(f"  {k}/{len(tasks)} done ({time.perf_counter() - t0:.0f} s)", flush=True)
    df = pd.DataFrame(rows)

    summary = []
    for name, changes in VARIANTS:
        c = df[(df.variant == name) & (df.kind == "conflict")]
        h = df[(df.variant == name) & (df.kind == "harmless")]
        r_lo, r_hi = wilson(int(c.resolved.sum()), len(c))
        f_lo, f_hi = wilson(int(h.manoeuvred.sum()), len(h))
        summary.append({"variant": name, "change": ", ".join(f"{k}={v}" for k, v in changes.items()) or "-",
                        "resolved_pct": 100 * c.resolved.mean(),
                        "resolved_ci_low_pct": 100 * r_lo, "resolved_ci_high_pct": 100 * r_hi,
                        "false_alert_pct": 100 * h.manoeuvred.mean(),
                        "false_alert_ci_low_pct": 100 * f_lo, "false_alert_ci_high_pct": 100 * f_hi})
    table = pd.DataFrame(summary)
    table.to_csv(config.RESULTS_DIR / "threat_logic_sweep.csv", index=False)
    print(table.round(2).to_string(index=False))

    rate_dot_chart(table, "variant", config.REQ_SEP_SUCCESS_RATE * 100, config.REQ_FA_MAX_FALSE_ALERT_RATE * 100,
                   f"Threat-logic tuning: the same {N_PER_SET} conflicts and {N_PER_SET} harmless encounters "
                   "per variant (lines: 95 % confidence intervals)", config.RESULTS_DIR / "threat_logic_sweep.png")


if __name__ == "__main__":
    main()
