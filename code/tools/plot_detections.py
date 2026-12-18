"""
tools/plot_detections.py  -  see HOW the mine map was built after a flight.

  python tools/plot_detections.py logs/run_20261211_101500

Draws every raw detection (small dots, coloured) and the confirmed mines
(big circles). Tight clusters = good. Spread-out clouds = position error
(check CAM_FX, camera flips, drone alignment, optical-flow drift).
Saves detections_plot.png inside the run folder.
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C
from map_plot import COLOURS

run = sys.argv[1]
dets = list(csv.DictReader(open(os.path.join(run, "detections.csv"))))
mines = list(csv.DictReader(open(os.path.join(run, "mines.csv")))) \
    if os.path.exists(os.path.join(run, "mines.csv")) else []

fig, ax = plt.subplots(figsize=(12, 4.2))
ax.add_patch(plt.Rectangle((0, -C.FIELD_HALF_WIDTH), C.FIELD_LENGTH,
                           2 * C.FIELD_HALF_WIDTH, fc="#f4f8f1", ec="black"))
for colour in sorted({d["colour"] for d in dets}):
    pts = [(float(d["x"]), float(d["y"])) for d in dets if d["colour"] == colour]
    ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=4, alpha=0.35,
               color=COLOURS.get(colour, "gray"), label=f"{colour} ({len(pts)})")
spreads = []
for m in mines:
    mx, my = float(m["x_m"]), float(m["y_m"])
    near = [(float(d["x"]), float(d["y"])) for d in dets
            if math.hypot(float(d["x"]) - mx, float(d["y"]) - my) < C.MERGE_DISTANCE]
    if near:
        spreads.append(max(math.hypot(x - mx, y - my) for x, y in near))
    ax.add_patch(plt.Circle((mx, my), 0.25, fill=False, ec="black", lw=1.5))
ax.set_xlim(-0.5, C.FIELD_LENGTH + 0.5)
ax.set_ylim(-C.FIELD_HALF_WIDTH - 0.8, C.FIELD_HALF_WIDTH + 0.8)
ax.invert_yaxis()
ax.set_aspect("equal")
ax.set_xlabel("x: metres along the field")
ax.set_ylabel("y: metres (right +)")
title = f"{len(dets)} raw detections -> {len(mines)} confirmed mines"
if spreads:
    title += f"   (cluster radius: median {sorted(spreads)[len(spreads)//2]:.2f} m)"
ax.set_title(title)
ax.legend(loc="lower right", fontsize=7, ncol=3)
fig.tight_layout()
out = os.path.join(run, "detections_plot.png")
fig.savefig(out, dpi=130)
print(title)
print("saved", out)
