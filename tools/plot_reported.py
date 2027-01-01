"""Generate an overview using only Table 1's reported values."""
import argparse
import csv
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=ROOT / "runs/reported_comparison.png")
    a = p.parse_args()
    with (ROOT / "results/paper/table_1_position_error.csv").open() as f:
        rows = list(csv.DictReader(f))
    names = [r["run"] for r in rows]
    rmse = [float(r["rmse_after_5s_mm"]) for r in rows]
    near = [float(r["within_20mm_pct"]) for r in rows]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7))
    colors = ["#8da0af"] * 6 + ["#147e74"]
    for ax, values, title, unit in zip(axes, (rmse, near),
        ("Position RMSE after 5 s", "Time within 20 mm"), ("mm", "%")):
        bars = ax.barh(names, values, color=colors)
        ax.invert_yaxis()
        ax.set_title(title, loc="left", fontweight="bold")
        ax.set_xlabel(unit)
        ax.bar_label(bars, fmt="%.1f", padding=3)
        ax.set_xlim(0, max(values)*1.20)
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="x", alpha=.18)
        ax.set_axisbelow(True)
    fig.suptitle("Experimental comparison — manuscript Table 1", fontweight="bold")
    fig.text(.02,.012,"Reported values; PID trial ended at 8 s. Not recomputed from training workbooks.",fontsize=9)
    fig.tight_layout(rect=(0,.06,1,.95))
    a.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.output, dpi=170, bbox_inches="tight")


if __name__ == "__main__":
    main()
