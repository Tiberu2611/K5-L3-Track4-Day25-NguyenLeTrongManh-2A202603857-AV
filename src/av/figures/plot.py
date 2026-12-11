"""Plot CTE rms against actuator delay from results/delay_sweep.csv (one panel per speed, one line per law).

Run from src/av/:  python figures/plot.py
A run that left the road (completed = 0) is drawn as a red cross: its CTE rms covers only the part driven
before the exit, so it is not comparable with a completed run.
"""
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
rows = list(csv.DictReader(open(HERE.parent / "results" / "delay_sweep.csv", encoding="utf-8")))

LABEL = {"pure_pursuit": "pure pursuit", "stanley": "Stanley", "mpc": "MPC (no delay comp.)"}
STYLE = {"pure_pursuit": ("tab:blue", "o"), "stanley": ("tab:orange", "s"), "mpc": ("tab:green", "^")}
series = defaultdict(list)                       # (kind, comp, v) -> [(delay, cte, completed)]
for r in rows:
    comp = bool(r["comp_delay"]) and float(r["comp_delay"]) > 0
    series[(r["kind"], comp, int(float(r["v_set"])))].append((float(r["delay"]), float(r["cte_rms"]), r["completed"] == "1"))

speeds = sorted({k[2] for k in series})
fig, axes = plt.subplots(1, len(speeds), figsize=(11, 3.8), sharey=True)
for ax, v in zip(axes, speeds):
    for (kind, comp, vv), pts in sorted(series.items()):
        if vv != v:
            continue
        pts.sort()
        color, marker = STYLE[kind]
        name = "MPC (delay comp. = tau)" if comp else LABEL[kind]
        if comp:
            color, marker = "tab:red", "D"
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, marker=marker, ms=4, lw=1.3, label=name)
        bad = [p for p in pts if not p[2]]
        ax.plot([p[0] for p in bad], [p[1] for p in bad], "x", color="k", ms=9, mew=2)
    ax.set_yscale("log")
    ax.set_title(f"{v} m/s")
    ax.set_xlabel("actuator delay tau (s)")
    ax.set_xticks([0, 0.1, 0.2, 0.3])
    ax.grid(alpha=0.3, which="both")
axes[0].set_ylabel("CTE rms (m), log scale")
h, l = axes[0].get_legend_handles_labels()
h.append(plt.Line2D([], [], marker="x", color="k", ls="", ms=8, mew=2))
l.append("left the road (not completed)")
fig.legend(h, l, loc="lower center", ncol=5, fontsize=8, frameon=False)
fig.suptitle("Empty road, simulation only: CTE rms vs actuator delay (results/delay_sweep.csv)", fontsize=10)
fig.tight_layout(rect=(0, 0.1, 1, 0.94))
fig.savefig(HERE / "cte_vs_delay.png", dpi=110)
print("saved", HERE / "cte_vs_delay.png")
