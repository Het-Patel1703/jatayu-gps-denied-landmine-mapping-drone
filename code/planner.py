"""
planner.py  -  finds a SAFE walking path across the field with A* ("A-star").

Real-life example: Google Maps finding the shortest road route while
avoiding closed roads. Here the "closed roads" are circles of 1 m around
every mine.

Steps:
  1. cut the field into small squares (a grid, 0.25 m each)
  2. mark every square within 1 m (+ margin) of a mine as BLOCKED
  3. A* searches from the start zone to ANY square in the exit zone
  4. remove unnecessary zig-zags -> a few straight-line waypoints
"""
import heapq
import math

import numpy as np

import config as C


class Grid:
    def __init__(self, mines, obstacles=(), extra_margin=None, obstacle_radius=None):
        self.res = C.GRID_RES
        self.nx = int(round(C.FIELD_LENGTH / self.res))          # along field
        self.ny = int(round(2 * C.FIELD_HALF_WIDTH / self.res))  # across field
        self.blocked = np.zeros((self.nx, self.ny), dtype=bool)
        margin = C.EXTRA_MARGIN if extra_margin is None else extra_margin
        r_obs = C.OBSTACLE_SAFE_RADIUS if obstacle_radius is None else obstacle_radius
        r_mine = C.MINE_CLEARANCE + margin
        for m in mines:
            self._block_circle(m["x"], m["y"], r_mine)
        for (ox, oy) in obstacles:
            self._block_circle(ox, oy, r_obs)

    # field metres <-> grid cell
    def cell(self, x, y):
        i = int(x / self.res)
        j = int((y + C.FIELD_HALF_WIDTH) / self.res)
        return min(max(i, 0), self.nx - 1), min(max(j, 0), self.ny - 1)

    def centre(self, i, j):
        return (i + 0.5) * self.res, (j + 0.5) * self.res - C.FIELD_HALF_WIDTH

    def _block_circle(self, x, y, r):
        ii, jj = np.meshgrid(np.arange(self.nx), np.arange(self.ny), indexing="ij")
        cx = (ii + 0.5) * self.res
        cy = (jj + 0.5) * self.res - C.FIELD_HALF_WIDTH
        self.blocked |= (cx - x) ** 2 + (cy - y) ** 2 < r * r

    def free(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.blocked[i, j]

    def line_is_free(self, a, b):
        """Is the straight line between two field points free of blocks?"""
        (x0, y0), (x1, y1) = a, b
        steps = int(math.hypot(x1 - x0, y1 - y0) / (self.res / 3)) + 1
        for k in range(steps + 1):
            t = k / steps
            if not self.free(*self.cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))):
                return False
        return True


def astar(grid, start_cells, goal_i):
    """A*: always explore the square with the smallest (cost so far + guess
    of cost still to go). Goal = any square with i >= goal_i."""
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    open_heap, g, parent = [], {}, {}
    for s in start_cells:
        g[s] = 0.0
        parent[s] = None
        heapq.heappush(open_heap, (goal_i - s[0], s))
    while open_heap:
        _, cur = heapq.heappop(open_heap)
        if cur[0] >= goal_i:                         # reached the exit zone
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        for di, dj, cost in moves:
            nb = (cur[0] + di, cur[1] + dj)
            if not grid.free(*nb):
                continue
            if di and dj and not (grid.free(cur[0] + di, cur[1]) and
                                  grid.free(cur[0], cur[1] + dj)):
                continue                             # no cutting corners
            new_g = g[cur] + cost
            if new_g < g.get(nb, 1e18):
                g[nb] = new_g
                parent[nb] = cur
                h = max(goal_i - nb[0], 0)           # the "guess"
                heapq.heappush(open_heap, (new_g + h, nb))
    return None


def simplify(grid, pts):
    """Keep only the corners: jump ahead as far as a straight line is safe."""
    if len(pts) <= 2:
        return pts
    out, k = [pts[0]], 0
    while k < len(pts) - 1:
        nxt = len(pts) - 1
        while nxt > k + 1 and not grid.line_is_free(pts[k], pts[nxt]):
            nxt -= 1
        out.append(pts[nxt])
        k = nxt
    return out


def plan_safe_path(mines, obstacles=()):
    """Main function. Returns (waypoints in field metres, grid) or (None, grid).

    Tries the full safety margin first (1 m rule + EXTRA_MARGIN). If the mines
    leave no gap that wide, it retries with a smaller margin (down to the bare
    1 m rule) rather than giving up. `plan_safe_path.margin_used` tells which."""
    grid = None
    for margin in dict.fromkeys([C.EXTRA_MARGIN, min(C.EXTRA_MARGIN, 0.15), 0.0]):
        grid = Grid(mines, obstacles, extra_margin=margin)
        # Start: free cells in the start zone (x < 1 m), nearest to the centre first
        start_cells = [(0, j) for j in range(grid.ny) if grid.free(0, j)]
        start_cells.sort(key=lambda c: abs(grid.centre(*c)[1]))
        goal_i = int(C.MINE_ZONE_END / grid.res)
        cells = astar(grid, start_cells[:1] or start_cells, goal_i) if start_cells else None
        if cells is None and start_cells:
            cells = astar(grid, start_cells, goal_i)    # try every start cell
        if cells is not None:
            pts = [grid.centre(i, j) for (i, j) in cells]
            pts.append((C.FIELD_LENGTH - 0.5, pts[-1][1]))   # finish inside exit zone
            plan_safe_path.margin_used = margin
            return simplify(grid, pts), grid
    plan_safe_path.margin_used = None
    return None, grid


plan_safe_path.margin_used = None


# ----------------------------------------------------------------------
# Routing the DRONE around known poles / trees (no obstacle sensor on board)
# ----------------------------------------------------------------------
def _nearest_free(grid, cell, max_r=12):
    """Closest free cell to `cell` (ring search). Returns None if none nearby."""
    if grid.free(*cell):
        return cell
    best, best_d = None, 1e9
    for di in range(-max_r, max_r + 1):
        for dj in range(-max_r, max_r + 1):
            nb = (cell[0] + di, cell[1] + dj)
            d = di * di + dj * dj
            if d < best_d and grid.free(*nb):
                best, best_d = nb, d
    return best


def astar_point(grid, start, goal):
    """A* between two grid cells (8 moves, no corner cutting). The start cell is
    allowed to be 'blocked' so the drone can always leave a bad spot."""
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    open_heap, g, parent = [(0.0, start)], {start: 0.0}, {start: None}
    while open_heap:
        _, cur = heapq.heappop(open_heap)
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        for di, dj, cost in moves:
            nb = (cur[0] + di, cur[1] + dj)
            if not grid.free(*nb):
                continue
            if di and dj and not (grid.free(cur[0] + di, cur[1]) and
                                  grid.free(cur[0], cur[1] + dj)):
                continue
            new_g = g[cur] + cost
            if new_g < g.get(nb, 1e18):
                g[nb] = new_g
                parent[nb] = cur
                h = math.hypot(goal[0] - nb[0], goal[1] - nb[1])
                heapq.heappush(open_heap, (new_g + h, nb))
    return None


def _seg_dist(p, a, b):
    """Exact distance from point p to the segment a-b."""
    (px, py), (ax, ay), (bx, by) = p, a, b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _clear(a, b, obstacles, clearance):
    """Does the straight leg a-b keep `clearance` metres from every obstacle?"""
    return all(_seg_dist(o, a, b) >= clearance - 1e-9 for o in obstacles)


def _dogleg(grid, start, goal, obstacles, clearance):
    """Detour that HUGS the original line: stay on it, step out just before each
    pole, pass it, step back. (A* + straight-line shortcuts makes one long diagonal,
    which drags the camera away from the strip it was meant to photograph.)
    Returns waypoints (without `start`) or None if no simple dogleg is free."""
    sx, sy = start
    gx, gy = goal
    L = math.hypot(gx - sx, gy - sy)
    if L < 1e-6:
        return None
    dx, dy = (gx - sx) / L, (gy - sy) / L          # along the leg
    nx, ny = -dy, dx                               # sideways
    need = clearance
    blockers = []
    margin = 0.1                                   # a little more than the minimum
    need = need + 0.05                             # ramps too: a few cm to spare
    for (ox, oy) in obstacles:
        t = (ox - sx) * dx + (oy - sy) * dy        # how far along the leg
        s = (ox - sx) * nx + (oy - sy) * ny        # how far off the line (+ = n side)
        if -need < t < L + need and abs(s) < need:
            blockers.append((t, s, ox, oy))
    if not blockers:
        return [goal]
    blockers.sort()
    ymid = 0.5 * (sy + gy)
    # outer lanes step OUTWARD, inner lanes step TOWARD THE CENTRE: that keeps the
    # camera over the part of the field only this lane can see
    outward = 1.0 if ymid >= 0 else -1.0
    want = outward if abs(ymid) > 2.5 else -outward
    pts = []
    for (t, s, ox, oy) in blockers:
        best = None
        for side in (+1.0, -1.0):
            a = s + side * (need + margin)         # sideways position of the apex
            nominal_y = ymid + a * ny              # where that puts the drone across the field
            if abs(nominal_y) > C.FIELD_HALF_WIDTH + 0.1:
                continue                           # would leave the field
            bias = 0.0 if (ny * side) * want > 0 else 0.4
            cost = abs(a) + bias
            if best is None or cost < best[0]:
                best = (cost, a)
        if best is None:
            return None
        a = best[1]
        ok = False
        for R in (1.5, 2.5, 3.5, 5.0):
            p1 = (sx + (t - R) * dx, sy + (t - R) * dy)
            p2 = (sx + t * dx + a * nx, sy + t * dy + a * ny)
            p3 = (sx + (t + R) * dx, sy + (t + R) * dy)
            if t - R < 0:                           # not enough room before: start from the start
                p1 = (sx, sy)
            if t + R > L:
                p3 = (gx, gy)
            prev = pts[-1] if pts else (sx, sy)
            if (_clear(prev, p1, obstacles, need) and _clear(p1, p2, obstacles, need) and
                    _clear(p2, p3, obstacles, need)):
                pts += [p1, p2, p3]
                ok = True
                break
        if not ok:
            return None
    pts.append(goal)
    if not _clear(pts[-2], goal, obstacles, need):
        return None
    return pts


def route_around(start, goal, obstacles, clearance=None):
    """Waypoints (field metres, NOT including `start`, ending at `goal`) that
    take the drone from start to goal keeping `clearance` metres from every
    known obstacle. Straight line free -> just [goal].

    The drone flies over mines (it is only the person who must not), so mines
    are not considered here - only poles / trees."""
    clearance = C.DRONE_OBSTACLE_CLEARANCE if clearance is None else clearance
    if not obstacles:
        return [goal]
    # grid cells are tested by their centre, so inflate by half a cell diagonal:
    # then the REAL straight lines also keep >= `clearance` from the pole centre
    if _clear(start, goal, obstacles, clearance):
        return [goal]
    grid = Grid([], obstacles, obstacle_radius=clearance + 0.5 * math.sqrt(2) * C.GRID_RES)
    near = _dogleg(grid, start, goal, obstacles, clearance)
    if near:
        return near
    s_cell = grid.cell(*start)
    g_cell = _nearest_free(grid, grid.cell(*goal))
    if g_cell is None:
        return [goal]                         # goal swamped by obstacles: nothing sensible to do
    cells = astar_point(grid, s_cell, g_cell)
    if cells is None:
        return [goal]
    pts = [start] + [grid.centre(i, j) for (i, j) in cells[1:-1]] + [grid.centre(*g_cell)]
    out = simplify(grid, pts)[1:]
    if g_cell == grid.cell(*goal):            # goal itself was fine: end exactly on it
        out[-1] = goal
    return out
