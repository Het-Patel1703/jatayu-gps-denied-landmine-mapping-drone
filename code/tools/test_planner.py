"""
tools/test_planner.py  -  test the safe-path planner with random mines.
  python tools/test_planner.py          -> writes test_output/planner_test.png
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from map_plot import save_map
from planner import plan_safe_path
from sim_world import make_world

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 7
true_mines, poles = make_world(seed=seed)
mines = [dict(x=m[0], y=m[1], colour=m[3]) for m in true_mines]
t0 = time.time()
path, grid = plan_safe_path(mines, poles)
print(f"planning took {time.time() - t0:.2f} s")
print("waypoints:", [(round(x, 1), round(y, 1)) for x, y in path] if path else None)
os.makedirs("test_output", exist_ok=True)
save_map("test_output/planner_test.png", mines, poles, path, title="Planner test")
print("saved test_output/planner_test.png")
