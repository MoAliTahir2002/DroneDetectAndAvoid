"""Shared chart style: one blue for single series, then orange and aqua; grey text and grid."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
INK, INK_2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": INK_2, "axes.labelcolor": INK,
                     "xtick.color": INK_2, "ytick.color": INK_2, "axes.grid": True,
                     "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
                     "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})
MONTHS = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"]


def rate_dot_chart(table, label_col, sep_limit_pct, fa_limit_pct, suptitle, path):
    """Two panels of dots with 95 % confidence intervals: conflicts resolved, and false alerts.

    Dots, not bars: the left axis is zoomed in (rates of 90-100 %), and bars on an axis that
    does not start at zero would exaggerate the differences.
    """
    fig, (left, right) = plt.subplots(1, 2, figsize=(10, 0.55 * len(table) + 1.6), sharey=True)
    y = list(range(len(table)))[::-1]
    panels = [(left, "resolved", sep_limit_pct, "Conflicts resolved (%)", f"required ≥ {sep_limit_pct:g} %"),
              (right, "false_alert", fa_limit_pct, "Harmless encounters with a manoeuvre (%)",
               f"allowed ≤ {fa_limit_pct:g} %")]
    for ax, key, limit, title, limit_label in panels:
        mid, lo, hi = table[f"{key}_pct"], table[f"{key}_ci_low_pct"], table[f"{key}_ci_high_pct"]
        ax.hlines(y, lo, hi, color=BLUE, linewidth=2)
        ax.plot(mid, y, "o", color=BLUE, markersize=7)
        ax.axvline(limit, color=INK_2, linestyle="--", linewidth=1)
        ax.text(limit, len(table) - 0.45, limit_label, ha="center", va="bottom", color=INK_2, fontsize=8)
        for yi, m in zip(y, mid):          # values in a column at the right edge, clear of lines and dots
            ax.text(0.995, yi, f"{m:.1f}", transform=ax.get_yaxis_transform(), ha="right", va="center",
                    fontsize=8, color=INK)
        ax.set_title(title, fontsize=10, pad=16)
        ax.grid(axis="y", visible=False)
        ax.set_ylim(-0.6, len(table) - 0.1)
    span = 100.0 - table["resolved_ci_low_pct"].min()
    left.set_xlim(table["resolved_ci_low_pct"].min() - 0.08 * span, 100.0 + 0.22 * span)
    low_edge = left.get_xlim()[0]
    left.set_xticks([t for t in left.get_xticks() if low_edge <= t <= 100])   # no ticks above 100 %
    right.set_xlim(0, max(fa_limit_pct, table["false_alert_ci_high_pct"].max()) * 1.3)
    left.set_yticks(y, table[label_col])
    fig.suptitle(suptitle, fontsize=10)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
