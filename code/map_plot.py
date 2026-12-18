"""
map_plot.py  -  draws the final minefield map as a picture (PNG).
Great for the presentation and for the judges' questions.
"""
import matplotlib
matplotlib.use("Agg")            # no screen needed (works on the Pi)
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

import config as C

COLOURS = {"red": "#d62728", "orange": "#ff7f0e", "yellow": "#e6c200",
           "blue": "#1f77b4", "purple": "#9467bd", "white": "#999999"}


def save_map(path, mines, obstacles=(), safe_path=None, flight_trail=None,
             title="Minefield map", possible=()):
    fig, ax = plt.subplots(figsize=(12, 4.2))
    L, W = C.FIELD_LENGTH, C.FIELD_HALF_WIDTH
    ax.add_patch(Rectangle((0, -W), L, 2 * W, fc="#eef6e8", ec="black"))
    ax.add_patch(Rectangle((0, -W), 1, 2 * W, fc="#cfe8ff", ec="none"))
    ax.add_patch(Rectangle((L - 1, -W), 1, 2 * W, fc="#ffe3c4", ec="none"))
    ax.text(0.5, -W - 0.3, "START", ha="center", fontsize=8)
    ax.text(L - 0.5, -W - 0.3, "EXIT", ha="center", fontsize=8)

    if flight_trail:
        xs, ys = zip(*flight_trail)
        ax.plot(xs, ys, color="#aaaaaa", lw=0.8, label="drone flight")
    for m in mines:
        ax.add_patch(Circle((m["x"], m["y"]), C.MINE_CLEARANCE, fc="#ff000018",
                            ec="#ff000060", ls="--"))
        ax.add_patch(Circle((m["x"], m["y"]), 0.15,
                            fc=COLOURS.get(m.get("colour"), "red"), ec="black"))
    for m in possible:                       # seen too rarely to be "confirmed", still avoided
        ax.add_patch(Circle((m["x"], m["y"]), C.MINE_CLEARANCE, fc="none",
                            ec="#888888", ls=":"))
        ax.add_patch(Circle((m["x"], m["y"]), 0.12, fc="none", ec="#888888"))
    for (ox, oy) in obstacles:
        ax.add_patch(Rectangle((ox - 0.15, oy - 0.15), 0.3, 0.3, fc="black"))
    if safe_path:
        xs, ys = zip(*safe_path)
        ax.plot(xs, ys, color="#1a9e3a", lw=3, marker="o", ms=5,
                label="safe path")
    ax.set_xlim(-0.5, L + 0.5)
    ax.set_ylim(-W - 0.8, W + 0.8)
    ax.set_aspect("equal")
    ax.set_xlabel("x: metres along the field")
    ax.set_ylabel("y: metres (right +)")
    ax.set_title(f"{title}   ({len(mines)} mines)")
    ax.invert_yaxis()            # so "right" is drawn below, like looking from start
    if safe_path or flight_trail:
        ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
