"""
tools/lane_planner.py  -  choose scan altitude and lanes for any field width.

  python tools/lane_planner.py 10 3.5        (10 m wide field, fly at 3.5 m)
  python tools/lane_planner.py 15 4.0        (the 15 m final-round field)

Prints the camera footprint, how many lanes you need, their y positions
(copy into config.SCAN_LANES_Y), the overlap, and how big a mine looks.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C

width, alt = float(sys.argv[1]), float(sys.argv[2])
min_overlap = float(sys.argv[3]) if len(sys.argv) > 3 else 0.8   # metres

foot_w = C.CAM_WIDTH / C.CAM_FX * alt          # across the lane
foot_l = C.CAM_HEIGHT / C.CAM_FY * alt         # along the lane
n = max(1, math.ceil((width - foot_w) / (foot_w - min_overlap)) + 1)
if n % 2:                                      # even number -> ends back at start
    n += 1
spacing = (width - foot_w) / (n - 1) if n > 1 else 0
lanes = [round(-width / 2 + foot_w / 2 + i * spacing, 2) for i in range(n)]
r_px = (C.MINE_RADIUS_MIN * C.CAM_FX / alt, C.MINE_RADIUS_MAX * C.CAM_FX / alt)

print(f"camera sees {foot_w:.2f} m across x {foot_l:.2f} m along at {alt} m")
print(f"lanes: {n}  spacing {spacing:.2f} m  overlap {foot_w - spacing:.2f} m")
print(f"SCAN_LANES_Y = {lanes}")
print(f"a mine looks {2*r_px[0]:.0f}-{2*r_px[1]:.0f} pixels wide "
      f"({'good' if r_px[0] >= 10 else 'TOO SMALL - fly lower'})")
dist = n * (C.SCAN_X_END - C.SCAN_X_START) + width
print(f"scan distance about {dist:.0f} m -> {dist / (C.SCAN_SPEED_CMS/100):.0f} s "
      f"at {C.SCAN_SPEED_CMS/100} m/s")
