"""
tools/offline_mission_test.py  -  fly the REAL mission code against a pretend drone.

  python3 tools/offline_mission_test.py              (about 1-2 minutes)
  python3 tools/offline_mission_test.py --seed 3     (a different random field)
  python3 tools/offline_mission_test.py --quick      (skip the "what if there were no obstacle map" control)

No ArduPilot, no hardware. It runs main.Mission (state machine, vision thread, mine map,
planner, obstacle routing, safety checks) with tools/fake_drone.FakeDrone and the fake
camera from sim_world / vision.SimCamera, then CHECKS THE RESULTS against the secret truth:

  1. the mission ended "complete" and the drone landed
  2. every true mine was found (and nothing extra), with the position error
  3. the drone never came closer than DRONE_OBSTACLE_CLEARANCE-0.1 m to any pole (true track)
  4. the safe path keeps >= 1.0 m from every TRUE mine (the guideline's exclusion zone)
  5. the nose stayed on the field heading the whole flight (HOLD_FIELD_YAW)
  6. CONTROL: with the obstacle list removed the drone DOES fly into the poles - proving the
     test can see a collision, so test 3 is not vacuous.
"""
import argparse
import math
import os
import sys
import tempfile
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
CODE = os.path.dirname(HERE)
sys.path.insert(0, CODE)
sys.path.insert(0, HERE)

import config as C            # noqa: E402
import main as M              # noqa: E402
from fake_drone import FakeDrone   # noqa: E402


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def fly(seed, known_obstacles, label):
    """One complete mission. Returns (mission, drone, truth)."""
    holder = {}

    def make_drone(*a, **k):
        holder["d"] = FakeDrone(*a, **k)
        return holder["d"]

    M.Drone = make_drone
    M.wait_for_start_button = lambda pin: None
    C.START_COUNTDOWN_S = 0
    C.KNOWN_OBSTACLES = list(known_obstacles or [])
    args = types.SimpleNamespace(sim=True, video=None, task="full", gesture=False,
                                 seed=seed, obstacle=None)
    # in --sim with an empty list the mission would adopt the simulated poles as known;
    # for the control run we want to really fly "blind", so pass a flag through USE_FRONT_LIDAR
    m = M.Mission(args)
    if known_obstacles is None:                    # control: no obstacle knowledge at all
        m.known_obstacles = []
        m.mines.obstacles = []
    print(f"\n=== {label}: flying the full mission ===")
    t0 = time.time()
    m.run()
    print(f"=== {label}: finished in {time.time() - t0:.0f} s real time "
          f"(drone moved {holder['d'].speedup:.0f}x faster than real) -> result: {m.result}")
    return m, holder["d"]


def field_track(m, d):
    return [m.ff.to_field(n, e) for (_, n, e, _, _) in d.track]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()

    os.chdir(tempfile.mkdtemp(prefix="robofest_test_"))    # logs go to a throw-away folder
    from sim_world import make_world
    true_mines, true_poles = make_world(seed=a.seed)

    fails = []

    def check(name, ok, detail=""):
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}  {detail}")
        if not ok:
            fails.append(name)

    # ------------------------------------------------------------------ run 1: normal
    m, d = fly(a.seed, true_poles, "RUN 1 (poles known)")
    track = field_track(m, d)
    print("\nRESULTS RUN 1")
    check("mission completed and drone landed", m.result == "complete" and not d.armed,
          f"({m.result})")

    # mines
    confirmed = m.mines.confirmed()
    truth = [(t[0], t[1]) for t in true_mines]
    used, errs = set(), []
    for c in confirmed:
        best = min(((math.hypot(c["x"] - tx, c["y"] - ty), i) for i, (tx, ty) in enumerate(truth)
                    if i not in used), default=(9, None))
        if best[0] < 0.5:
            used.add(best[1])
            errs.append(best[0])
    missed = len(truth) - len(used)
    false_alarms = len(confirmed) - len(used)
    check("every true mine found", missed == 0, f"found {len(used)}/{len(truth)}")
    check("no false alarms", false_alarms == 0, f"{false_alarms} extra")
    if errs:
        check("mean mine position error < 0.20 m", sum(errs) / len(errs) < 0.20,
              f"mean {sum(errs)/len(errs)*100:.0f} cm, worst {max(errs)*100:.0f} cm")

    # drone vs poles (true flown track, sampled every ~0.15 m)
    need = C.DRONE_OBSTACLE_CLEARANCE - 0.1
    airborne = [(x, y) for (x, y), (_, _, _, dn, _) in zip(track, d.track) if dn < -0.5]
    dmin = min(math.hypot(x - px, y - py) for (x, y) in airborne for (px, py) in true_poles)
    check(f"drone stayed >= {need:.1f} m from every pole", dmin >= need,
          f"closest approach {dmin:.2f} m over {len(airborne)} track points")

    # safe path vs TRUE mines
    path = []
    p = os.path.join(m.log_dir, "safe_path.csv")
    if os.path.exists(p):
        rows = [r.split(",") for r in open(p).read().split("\n")[1:] if r.strip()]
        path = [(float(x), float(y)) for x, y in rows]
    check("a safe path was produced", len(path) >= 2, f"{len(path)} waypoints")
    if path:
        worst = min(seg_dist((tx, ty), path[i], path[i + 1]) for (tx, ty) in truth
                    for i in range(len(path) - 1))
        check("safe path keeps >= 1.0 m from every TRUE mine", worst >= 1.0,
              f"closest {worst:.2f} m")
        pole_worst = min(seg_dist((px, py), path[i], path[i + 1]) for (px, py) in true_poles
                         for i in range(len(path) - 1))
        check("person's path keeps >= 1.0 m from every pole", pole_worst >= 1.0,
              f"closest {pole_worst:.2f} m")
        check("path starts in start zone and ends in exit zone",
              path[0][0] < 1.0 and path[-1][0] >= C.MINE_ZONE_END,
              f"start x={path[0][0]:.1f}, end x={path[-1][0]:.1f}")

    # yaw
    yaws = [t[4] for t in d.track if t[3] < -0.5]
    spread = max(abs((y - m.ff.yaw0 + math.pi) % (2 * math.pi) - math.pi) for y in yaws)
    check("nose held on the field heading", spread < math.radians(5),
          f"max deviation {math.degrees(spread):.1f} deg")
    pos_cmds = [c for c in d.commands if c[0] == "pos"]
    check("every position command carried the yaw", all(c[4] is not None for c in pos_cmds),
          f"{len(pos_cmds)} commands")

    # ------------------------------------------------------------------ run 2: control
    if not a.quick:
        C.KNOWN_OBSTACLES = []
        m2, d2 = fly(a.seed, None, "RUN 2 CONTROL (no obstacle knowledge)")
        tr2 = field_track(m2, d2)
        air2 = [(x, y) for (x, y), (_, _, _, dn, _) in zip(tr2, d2.track) if dn < -0.5]
        dmin2 = min(math.hypot(x - px, y - py) for (x, y) in air2 for (px, py) in true_poles)
        print("\nRESULTS RUN 2 (control)")
        check("CONTROL: without the obstacle list the drone DOES hit a pole "
              "(proves the test can detect collisions)", dmin2 < 0.5,
              f"closest approach {dmin2:.2f} m")

    print("\n" + ("ALL PASS" if not fails else f"{len(fails)} CHECK(S) FAILED: {fails}"))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
