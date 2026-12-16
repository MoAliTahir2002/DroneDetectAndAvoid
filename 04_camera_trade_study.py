"""Step 4 (trade study): which camera? Each option flies the same encounters with the same logic.

Every camera meets the field-of-regard requirement on paper, so the choice comes down to
how often each one resolves conflicts and how often it manoeuvres for nothing. All options
fly the SAME encounter geometries (same random seeds), so the differences come from the
camera, not from luck of the draw.

Run:  python 04_camera_trade_study.py      (uses all CPU cores; a few minutes)
"""
import os
import time
from dataclasses import replace
from multiprocessing import Pool

import numpy as np
import pandas as pd

import config
from plotstyle import rate_dot_chart

N_PER_SET = 500
TRADE_SEED = config.RANDOM_SEED + 1      # different encounters from the verification run


def run_one(task):
    from daa.encounter import sample_encounter, simulate
    camera_index, kind, i = task
    design = replace(config.DESIGN, camera=config.CAMERA_OPTIONS[camera_index])
    rng = np.random.default_rng([TRADE_SEED, list(config.ENCOUNTER_SETS).index(kind), i])
    enc = sample_encounter(rng, kind)
    out = simulate(enc, rng, design)
    return {"camera": design.camera.name, "kind": kind, "encounter_id": i,
            "resolved": out["min_separation_m"] >= config.REQ_SEP_MIN_SEPARATION_M,
            "manoeuvred": out["manoeuvred"], "max_deviation_m": out["max_deviation_m"]}


def wilson(k, n, z=1.96):
    p = k / n
    centre = (p + z**2 / (2 * n)) / (1 + z**2 / n)
    half = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / (1 + z**2 / n)
    return max(centre - half, 0.0), min(centre + half, 1.0)   # clamp rounding error at 0 and 1


def main():
    config.RESULTS_DIR.mkdir(exist_ok=True)
    tasks = [(c, kind, i) for c in range(len(config.CAMERA_OPTIONS))
             for kind in ("conflict", "harmless") for i in range(N_PER_SET)]
    print(f"{len(config.CAMERA_OPTIONS)} cameras x {N_PER_SET} conflicts and {N_PER_SET} harmless encounters "
          f"on {os.cpu_count()} CPU cores...")
    t0, rows = time.perf_counter(), []
    with Pool(os.cpu_count() or 1) as pool:
        for k, row in enumerate(pool.imap_unordered(run_one, tasks, chunksize=16), 1):
            rows.append(row)
            if k % 1000 == 0 or k == len(tasks):
                print(f"  {k}/{len(tasks)} done ({time.perf_counter() - t0:.0f} s)", flush=True)
    df = pd.DataFrame(rows)

    summary = []
    for cam in config.CAMERA_OPTIONS:
        c = df[(df.camera == cam.name) & (df.kind == "conflict")]
        h = df[(df.camera == cam.name) & (df.kind == "harmless")]
        r_lo, r_hi = wilson(int(c.resolved.sum()), len(c))
        f_lo, f_hi = wilson(int(h.manoeuvred.sum()), len(h))
        summary.append({"camera": cam.name, "resolved_pct": 100 * c.resolved.mean(),
                        "resolved_ci_low_pct": 100 * r_lo, "resolved_ci_high_pct": 100 * r_hi,
                        "false_alert_pct": 100 * h.manoeuvred.mean(),
                        "false_alert_ci_low_pct": 100 * f_lo, "false_alert_ci_high_pct": 100 * f_hi,
                        "median_deviation_m": float(c.max_deviation_m.median())})
    table = pd.DataFrame(summary)
    table.to_csv(config.RESULTS_DIR / "camera_trade_study.csv", index=False)
    print(table.round(2).to_string(index=False))

    rate_dot_chart(table, "camera", config.REQ_SEP_SUCCESS_RATE * 100, config.REQ_FA_MAX_FALSE_ALERT_RATE * 100,
                   f"Camera trade study: the same {N_PER_SET} conflicts and {N_PER_SET} harmless encounters "
                   "for each option (lines: 95 % confidence intervals)", config.RESULTS_DIR / "camera_trade_study.png")


if __name__ == "__main__":
    main()
