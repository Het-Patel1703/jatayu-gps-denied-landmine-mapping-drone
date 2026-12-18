"""
sim_world.py  -  a pretend minefield for testing on a laptop with SITL.

Creates random 'true' mines and poles. The fake camera draws the mines,
and the fake forward lidar measures distance to the poles. Your mission
code cannot tell the difference -> you can debug everything at home.
"""
import math
import random

import config as C

COLOURS = ["red", "orange", "yellow", "blue", "purple"]


def make_world(n_mines=20, n_poles=4, seed=7):
    rnd = random.Random(seed)
    mines = []
    while len(mines) < n_mines:
        x = rnd.uniform(C.MINE_ZONE_START + 0.3, C.MINE_ZONE_END - 0.3)
        y = rnd.uniform(-C.FIELD_HALF_WIDTH + 0.4, C.FIELD_HALF_WIDTH - 0.4)
        if all(math.hypot(x - m[0], y - m[1]) > 1.2 for m in mines):
            mines.append((x, y, rnd.uniform(C.MINE_RADIUS_MIN, C.MINE_RADIUS_MAX),
                          rnd.choice(COLOURS)))
    poles = []
    for k in range(n_poles):          # poles placed ON the scan lanes, to test avoidance
        lane = C.SCAN_LANES_Y[k % len(C.SCAN_LANES_Y)]
        poles.append((8 + k * 8 + rnd.uniform(-1, 1), lane))
    poles.append((15.0, 0.0))         # one on the centre line, for --task obstacles
    return mines, poles


class SimFrontLidar:
    """Pretend forward lidar: sees a pole if it is almost straight ahead."""

    def __init__(self, poles_field, frame_getter, max_range=8.0):
        self.poles = poles_field
        self.get_frame = frame_getter
        self.max_range = max_range

    def distance(self, drone):
        ff = self.get_frame()
        if ff is None:
            return None
        best = None
        for (px, py) in self.poles:
            n, e = ff.to_ned(px, py)
            dn, de = n - drone.north, e - drone.east
            fwd = dn * math.cos(drone.yaw) + de * math.sin(drone.yaw)
            side = -dn * math.sin(drone.yaw) + de * math.cos(drone.yaw)
            if 0 < fwd < self.max_range and abs(side) < 0.35:
                best = fwd if best is None else min(best, fwd)
        return best
