"""Plots a run recorded by the trace tool. Needs matplotlib.

    python3 tools/plot_trace.py trace.csv

If the file also has est_x and est_y columns, the estimate is drawn too and its
error is printed.
"""
import csv
import math
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

with open(sys.argv[1] if len(sys.argv) > 1 else "trace.csv") as f:
    rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]
if not rows:
    sys.exit("no rows in the trace")

fig, ax = plt.subplots(figsize=(9, 5))
ax.plot([r["x"] for r in rows], [r["y"] for r in rows], label="true path")
if "est_x" in rows[0]:
    ax.plot([r["est_x"] for r in rows], [r["est_y"] for r in rows], "--", label="estimate")
    errors = [math.hypot(r["x"] - r["est_x"], r["y"] - r["est_y"]) for r in rows]
    print(f"error: mean {sum(errors) / len(errors):.3f} m, final {errors[-1]:.3f} m, worst {max(errors):.3f} m")
ax.set_xlabel("x, metres")
ax.set_ylabel("y, metres")
ax.set_aspect("equal")
ax.invert_yaxis()  # y points down in the game
ax.legend()
fig.savefig("trace.png", dpi=150, bbox_inches="tight")
print("wrote trace.png")
