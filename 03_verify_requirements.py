"""Step 3 (verification): check each requirement against the simulation results.

The verdict rule was fixed before the final run. A Monte Carlo estimate has statistical
uncertainty, so each requirement gets a 95 % confidence interval (Wilson score interval):
- PASS:         the whole interval is on the passing side of the requirement;
- FAIL:         the whole interval is on the failing side;
- INCONCLUSIVE: the interval straddles the requirement, so more encounters are needed.

Writes results/verification.md (requirement -> method -> result -> verdict) and the charts.

Run:  python 03_verify_requirements.py   (after 02_run_encounters.py)
"""
import json

import numpy as np
import pandas as pd

import config
from plotstyle import BLUE, INK, INK_2, plt

SEP = config.REQ_SEP_MIN_SEPARATION_M


def wilson(successes, n, z=1.96):
    """95 % confidence interval for a rate (Wilson score interval; honest for rates near 0 or 1)."""
    if n == 0:
        return np.nan, np.nan
    p = successes / n
    centre = (p + z**2 / (2 * n)) / (1 + z**2 / n)
    half = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / (1 + z**2 / n)
    return max(centre - half, 0.0), min(centre + half, 1.0)   # clamp rounding error at 0 and 1


def verdict(low, high, limit, at_least):
    passing = low >= limit if at_least else high <= limit
    failing = high < limit if at_least else low > limit
    return "PASS" if passing else "FAIL" if failing else "INCONCLUSIVE"


def rate_chart(df, column, bins, title, xlabel, filename, marks=()):
    """Bar chart of the share of conflicts resolved in each bin, with the 99 % line."""
    groups = df.groupby(pd.cut(df[column], bins), observed=False)["resolved"]
    rate, count = groups.mean() * 100, groups.size()
    centres = [b.mid for b in rate.index]
    fig, ax = plt.subplots(figsize=(8, 4.5))
    bars = ax.bar(centres, rate.values, width=(bins[1] - bins[0]) * 0.8, color=BLUE)
    ax.bar_label(bars, labels=[f"{r:.0f}%" if n else "" for r, n in zip(rate.values, count.values)],
                 padding=3, fontsize=8, color=INK)
    ax.axhline(config.REQ_SEP_SUCCESS_RATE * 100, color=INK_2, linestyle="--", linewidth=1)
    # Requirement label in the right margin, so it can never sit on top of a bar label
    ax.text(1.01, config.REQ_SEP_SUCCESS_RATE * 100, "required\n99 %", transform=ax.get_yaxis_transform(),
            va="center", ha="left", color=INK_2, fontsize=9)
    # Vertical marks are labelled above the bars: the first to the left of its line, the next to the right
    for k, (x, label) in enumerate(marks):
        ax.axvline(x, color=INK_2, linewidth=1)
        left = k % 2 == 0
        ax.text(x - 0.5 if left else x + 0.5, 119, label, ha="right" if left else "left", va="center",
                color=INK_2, fontsize=9)
    ax.set(xlabel=xlabel, ylabel="Conflicts resolved (%)", ylim=(0, 126), title=title)
    ax.set_yticks(range(0, 101, 20))
    ax.grid(axis="x", visible=False)
    fig.tight_layout(); fig.savefig(config.RESULTS_DIR / filename); plt.close(fig)


def main():
    df = pd.read_csv(config.ENCOUNTERS_FILE)
    df["resolved"] = df["min_separation_m"] >= SEP
    conflict, harmless, explore = (df[df.kind == k] for k in ("conflict", "harmless", "explore"))
    cam = config.DESIGN.camera

    n_s, k_s = len(conflict), int(conflict["resolved"].sum())
    s_low, s_high = wilson(k_s, n_s)
    n_f, k_f = len(harmless), int(harmless["manoeuvred"].sum())
    f_low, f_high = wilson(k_f, n_f)
    rows = [
        ("REQ-SEP-01", f">= {SEP:.0f} m separation in >= {config.REQ_SEP_SUCCESS_RATE:.0%} of conflicts "
                       f"(intruders <= {config.REQ_SEP_MAX_INTRUDER_SPEED_MS:.0f} m/s inside the field of regard)",
         "Monte Carlo simulation",
         f"{k_s / n_s:.2%} of {n_s} (95 % CI {s_low:.2%} to {s_high:.2%}); 0 % with no avoidance",
         verdict(s_low, s_high, config.REQ_SEP_SUCCESS_RATE, at_least=True)),
        ("REQ-FA-01", f"<= {config.REQ_FA_MAX_FALSE_ALERT_RATE:.0%} of harmless encounters "
                      f"(miss >= {config.REQ_FA_HARMLESS_MISS_M:.0f} m) cause a manoeuvre",
         "Monte Carlo simulation",
         f"{k_f / n_f:.2%} of {n_f} (95 % CI {f_low:.2%} to {f_high:.2%})",
         verdict(f_low, f_high, config.REQ_FA_MAX_FALSE_ALERT_RATE, at_least=False)),
        ("REQ-LAT-01", f"<= {config.REQ_LAT_MAX_LATENCY_S} s from camera frame to manoeuvre command",
         "Analysis (modelled as a fixed delay)",
         f"{config.DAA_LATENCY_S} s assumed in every run; must be measured on the real detector", "OPEN"),
        ("REQ-FOR-01", f"Camera covers +/-{config.REQ_FOR_HALF_AZIMUTH_DEG:.0f} deg azimuth and "
                       f"+/-{config.REQ_FOR_HALF_ELEVATION_DEG:.0f} deg elevation",
         "Inspection of the design", f"+/-{cam.hfov_deg / 2:.0f} deg x +/-{cam.vfov_deg / 2:.0f} deg",
         "PASS" if cam.hfov_deg / 2 >= config.REQ_FOR_HALF_AZIMUTH_DEG
         and cam.vfov_deg / 2 >= config.REQ_FOR_HALF_ELEVATION_DEG else "FAIL"),
    ]
    table = pd.DataFrame(rows, columns=["Requirement", "Criterion", "Method", "Result", "Verdict"])

    failures = conflict[~conflict["resolved"]]
    worst = conflict.loc[conflict["min_separation_m"].idxmin()]
    md = ["# Requirements verification (iteration 2)", "",
          f"Design: {cam.name}; alert logic as in `config.py`. {len(df)} simulated encounters "
          f"in `{config.ENCOUNTERS_FILE.name}`. Camera and detector values are assumptions until "
          "they are calibrated on real drone video.", "",
          "Verdict rule (fixed before the run): PASS or FAIL only if the whole 95 % confidence "
          "interval is on one side of the requirement; otherwise INCONCLUSIVE.", "",
          table.to_markdown(index=False), "",
          f"Conflicts not resolved: {len(failures)} of {n_s}. Closest pass: {worst.min_separation_m:.1f} m "
          f"(intruder {worst.true_size_m:.2f} m wide at {worst.intruder_speed_ms:.0f} m/s, "
          f"closing at {worst.closing_speed_ms:.0f} m/s).", ""]
    if len(failures):
        cols = ["encounter_id", "true_size_m", "intruder_speed_ms", "closing_speed_ms", "approach_azimuth_deg",
                "nominal_miss_m", "confirmed_range_m", "alert_time_to_go_s", "min_separation_m"]
        md += ["Every unresolved conflict (replay one with its encounter_id):", "",
               failures[cols].round(2).to_markdown(index=False), ""]
    (config.RESULTS_DIR / "verification.md").write_text("\n".join(md) + "\n")
    print(table.to_string(index=False))

    # Where the design stops working: faster intruders and wider approach angles (explore set)
    explore = explore.copy()
    explore["abs_azimuth_deg"] = explore["approach_azimuth_deg"].abs()
    inside = explore[explore["inside_field_of_regard"]]
    rate_chart(inside, "intruder_speed_ms", np.arange(5, 50, 5),
               "Conflicts resolved against intruder speed (approaching inside the field of regard)",
               "Intruder speed (m/s)", "success_vs_speed.png",
               marks=[(config.REQ_SEP_MAX_INTRUDER_SPEED_MS, "required up to here")])
    within_speed = explore[explore["intruder_speed_ms"] <= config.REQ_SEP_MAX_INTRUDER_SPEED_MS]
    rate_chart(within_speed, "abs_azimuth_deg", np.arange(0, 181, 15),
               "Conflicts resolved against approach direction (intruders up to 30 m/s)",
               "Direction the intruder comes from (degrees off our nose)", "success_vs_direction.png",
               marks=[(config.REQ_FOR_HALF_AZIMUTH_DEG, f"field of regard ±{config.REQ_FOR_HALF_AZIMUTH_DEG:.0f}°"),
                      (cam.hfov_deg / 2, f"camera edge ±{cam.hfov_deg / 2:.0f}°")])

    # False alerts by intruder size: the range-from-size ambiguity
    groups = harmless.groupby(pd.cut(harmless["true_size_m"], np.arange(0.3, 0.81, 0.1)), observed=False)["manoeuvred"]
    rate = groups.mean() * 100
    fig, ax = plt.subplots(figsize=(7, 4.2))
    bars = ax.bar([f"{b.left:.1f}-{b.right:.1f}" for b in rate.index], rate.values, color=BLUE, width=0.6)
    ax.bar_label(bars, labels=[f"{r:.1f}%" for r in rate.values], padding=3, fontsize=9, color=INK)
    ax.axhline(config.REQ_FA_MAX_FALSE_ALERT_RATE * 100, color=INK_2, linestyle="--", linewidth=1)
    ax.text(-0.4, config.REQ_FA_MAX_FALSE_ALERT_RATE * 100 + 0.2, " allowed: 5 %", color=INK_2, fontsize=9)
    ax.set_ylim(0, max(config.REQ_FA_MAX_FALSE_ALERT_RATE * 100, rate.max()) * 1.35)
    ax.grid(axis="x", visible=False)
    ax.set(xlabel="True intruder width (m)", ylabel="Harmless encounters with a manoeuvre (%)",
           title="False alerts by intruder size (harmless encounters)")
    fig.tight_layout(); fig.savefig(config.RESULTS_DIR / "false_alerts_by_size.png"); plt.close(fig)

    summary = {"design": cam.name, "n_encounters": len(df),
               "req_sep_rate": round(k_s / n_s, 5), "req_sep_ci": [round(s_low, 5), round(s_high, 5)], "req_sep_n": n_s,
               "req_fa_rate": round(k_f / n_f, 5), "req_fa_ci": [round(f_low, 5), round(f_high, 5)], "req_fa_n": n_f,
               "unresolved_conflicts": len(failures), "closest_pass_m": round(float(worst.min_separation_m), 2),
               "median_confirm_range_conflicts_m": round(float(conflict["confirmed_range_m"].median()), 1),
               "median_alert_time_to_go_s": round(float(conflict["alert_time_to_go_s"].median()), 2),
               "median_max_deviation_conflicts_m": round(float(conflict["max_deviation_m"].median()), 1),
               "explore_resolved_inside_field_of_regard_by_speed": {
                   f"{b.left:.0f}-{b.right:.0f} m/s": round(float(v), 4) for b, v in
                   inside.groupby(pd.cut(inside["intruder_speed_ms"], np.arange(5, 50, 5)), observed=False)["resolved"].mean().items()},
               "verdicts": dict(zip(table.Requirement, table.Verdict))}
    (config.RESULTS_DIR / "verification_summary.json").write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
