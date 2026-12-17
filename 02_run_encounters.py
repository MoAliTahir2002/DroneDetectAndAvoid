"""Runs the verification encounters with the selected design.

Three sets (see ENCOUNTER_SETS in config.py):
- conflict: intruders up to 30 m/s inside the field of regard that would pass within 20 m (REQ-SEP-01)
- harmless: same traffic but passing 60 to 100 m away (REQ-FA-01)
- explore: faster intruders from any direction, beyond the requirements

Each encounter has its own seed so it can be replayed. These seeds are different from the
ones used for tuning.

Run: python 02_run_encounters.py   (uses all CPU cores, a few minutes)
"""
import os
import time
from multiprocessing import Pool

import numpy as np
import pandas as pd

import config


def run_one(task):
    from daa.encounter import sample_encounter, simulate
    kind, i = task
    set_number = list(config.ENCOUNTER_SETS).index(kind)
    rng = np.random.default_rng([config.RANDOM_SEED, set_number, i])
    enc = sample_encounter(rng, kind)
    row = {"encounter_id": i, **{k: v for k, v in enc.items() if not k.startswith("_")}}
    row.update(simulate(enc, rng, config.DESIGN))
    return row


def run_sets(kinds, n, workers=None):
    tasks = [(kind, i) for kind in kinds for i in range(n)]
    workers = workers or os.cpu_count() or 1
    rows, t0 = [], time.perf_counter()
    with Pool(workers) as pool:
        for k, row in enumerate(pool.imap_unordered(run_one, tasks, chunksize=16), 1):
            rows.append(row)
            if k % 1000 == 0 or k == len(tasks):
                print(f"  {k}/{len(tasks)} done ({time.perf_counter() - t0:.0f} s)", flush=True)
    return pd.DataFrame(rows).sort_values(["kind", "encounter_id"]).reset_index(drop=True)


def main():
    config.RESULTS_DIR.mkdir(exist_ok=True)
    kinds, n = list(config.ENCOUNTER_SETS), config.N_ENCOUNTERS_PER_SET
    print(f"Design: {config.DESIGN}\nSimulating {n} encounters in each of {len(kinds)} sets "
          f"on {os.cpu_count()} CPU cores...")
    df = run_sets(kinds, n)
    df.to_csv(config.ENCOUNTERS_FILE, index=False)
    print(f"Saved {config.ENCOUNTERS_FILE}")


if __name__ == "__main__":
    main()
