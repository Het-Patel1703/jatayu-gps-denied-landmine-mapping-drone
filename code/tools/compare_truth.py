"""
tools/compare_truth.py  -  score the drone's mine map against the REAL layout.

  python tools/compare_truth.py true_mines.csv logs/run_20261211_101500/mines.csv

true_mines.csv is measured with a tape on the mock field (columns id,x_m,y_m,colour).
A detected mine counts as "found" if it is within MATCH_DIST metres of a real one
(each real mine can be matched only once).

Prints: found / missed / false alarms, recall, precision, average position error,
and saves compare.png next to the drone's mines.csv. Put these numbers on a slide!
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

MATCH_DIST = float(sys.argv[3]) if len(sys.argv) > 3 else 0.75


def load(path):
    return [(float(r["x_m"]), float(r["y_m"])) for r in csv.DictReader(open(path))]


truth, found = load(sys.argv[1]), load(sys.argv[2])
pairs = sorted((math.dist(t, f), i, j) for i, t in enumerate(truth)
               for j, f in enumerate(found))
used_t, used_f, matches = set(), set(), []
for d, i, j in pairs:                       # greedy: closest pairs first
    if d > MATCH_DIST:
        break
    if i not in used_t and j not in used_f:
        used_t.add(i); used_f.add(j); matches.append((i, j, d))

tp = len(matches)
missed = [truth[i] for i in range(len(truth)) if i not in used_t]
false = [found[j] for j in range(len(found)) if j not in used_f]
recall = tp / len(truth) if truth else 0
precision = tp / len(found) if found else 0
err = sum(d for _, _, d in matches) / tp if tp else float("nan")

print(f"real mines: {len(truth)}   detected: {len(found)}")
print(f"found: {tp}   missed: {len(missed)}   false alarms: {len(false)}")
print(f"recall {recall*100:.0f} %   precision {precision*100:.0f} %   "
      f"average position error {err:.2f} m")

fig, ax = plt.subplots(figsize=(12, 4.2))
ax.add_patch(plt.Rectangle((0, -C.FIELD_HALF_WIDTH), C.FIELD_LENGTH,
                           2 * C.FIELD_HALF_WIDTH, fc="#f4f8f1", ec="black"))
for i, j, _ in matches:
    (tx, ty), (fx, fy) = truth[i], found[j]
    ax.plot([tx, fx], [ty, fy], color="#2a9d8f", lw=1)
ax.scatter([t[0] for t in truth], [t[1] for t in truth], s=60, facecolors="none",
           edgecolors="black", label="real mine")
ax.scatter([f[0] for f in found], [f[1] for f in found], s=18, color="#2a9d8f",
           label="drone found")
if missed:
    ax.scatter([m[0] for m in missed], [m[1] for m in missed], s=120, marker="x",
               color="#e63946", label="MISSED")
if false:
    ax.scatter([f[0] for f in false], [f[1] for f in false], s=90, marker="^",
               color="#f4a261", label="false alarm")
ax.set_xlim(-0.5, C.FIELD_LENGTH + 0.5)
ax.set_ylim(-C.FIELD_HALF_WIDTH - 0.8, C.FIELD_HALF_WIDTH + 0.8)
ax.invert_yaxis()
ax.set_aspect("equal")
ax.set_title(f"found {tp}/{len(truth)}  |  false alarms {len(false)}  |  "
             f"mean error {err:.2f} m")
ax.legend(loc="lower right", fontsize=8, ncol=4)
fig.tight_layout()
out = os.path.join(os.path.dirname(os.path.abspath(sys.argv[2])), "compare.png")
fig.savefig(out, dpi=130)
print("saved", out)
