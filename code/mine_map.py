"""
mine_map.py  -  the drone's "notebook" of mines.

The camera sees the same mine in many pictures (maybe 20 times while
flying over it). We must not count it 20 times. Rule:
  * a new sighting close to a known mine (< MERGE_DISTANCE) = same mine,
    we just improve its position (average) and add 1 to its count
  * otherwise it is a NEW mine
  * a mine is CONFIRMED only after CONFIRM_COUNT sightings
    (one strange flash of colour should not become a mine)
"""
import csv
import math
import threading

import config as C


class MineMap:
    def __init__(self):
        self.mines = []          # each: dict(x, y, count, colour)
        self.obstacles = []      # each: (x, y) of a pole / tree we met
        self.lock = threading.Lock()

    def add_sighting(self, x, y, colour):
        """Returns True the moment a mine becomes confirmed (to blink LEDs)."""
        with self.lock:
            best, best_d = None, 1e9
            for m in self.mines:
                d = math.hypot(m["x"] - x, m["y"] - y)
                if d < best_d:
                    best, best_d = m, d
            if best is not None and best_d < C.MERGE_DISTANCE:
                k = best["count"]
                best["x"] = (best["x"] * k + x) / (k + 1)    # running average
                best["y"] = (best["y"] * k + y) / (k + 1)
                best["count"] = k + 1
                return best["count"] == C.CONFIRM_COUNT
            self.mines.append(dict(x=x, y=y, count=1, colour=colour))
            return C.CONFIRM_COUNT <= 1

    def consolidate(self):
        """After the scan: two 'mines' closer than MERGE_DISTANCE are really
        one mine seen twice -> join them (weighted by how often each was seen)."""
        with self.lock:
            merged = True
            while merged:
                merged = False
                for i in range(len(self.mines)):
                    for j in range(i + 1, len(self.mines)):
                        a, b = self.mines[i], self.mines[j]
                        if math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < C.MERGE_DISTANCE:
                            n = a["count"] + b["count"]
                            a["x"] = (a["x"] * a["count"] + b["x"] * b["count"]) / n
                            a["y"] = (a["y"] * a["count"] + b["y"] * b["count"]) / n
                            if b["count"] > a["count"]:
                                a["colour"] = b["colour"]
                            a["count"] = n
                            del self.mines[j]
                            merged = True
                            break
                    if merged:
                        break

    def add_obstacle(self, x, y):
        with self.lock:
            for (ox, oy) in self.obstacles:
                if math.hypot(ox - x, oy - y) < 1.0:
                    return
            self.obstacles.append((x, y))

    def confirmed(self):
        with self.lock:
            return [m for m in self.mines if m["count"] >= C.CONFIRM_COUNT]

    def planning_mines(self):
        """Mines the SAFE PATH must avoid: everything seen at least PLAN_MIN_COUNT
        times. Slightly more cautious than confirmed(): a real mine seen only twice
        (e.g. at the edge of the picture) must not be walked over, while a false
        alarm only costs a little detour."""
        with self.lock:
            return [m for m in self.mines if m["count"] >= min(C.PLAN_MIN_COUNT, C.CONFIRM_COUNT)]

    def save_csv(self, path):
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["id", "x_m", "y_m", "colour", "times_seen"])
            for i, m in enumerate(self.confirmed(), 1):
                w.writerow([i, f"{m['x']:.2f}", f"{m['y']:.2f}",
                            m["colour"], m["count"]])
