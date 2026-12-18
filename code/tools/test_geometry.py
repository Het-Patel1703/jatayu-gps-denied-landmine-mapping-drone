"""
tools/test_geometry.py  -  prove the pixel -> field maths is right (no drone needed).

  python3 tools/test_geometry.py

Checks, against an INDEPENDENT camera model built from full 3-D rotation matrices:
  1. level camera: same answer as the simple formula
  2. tilted camera (roll/pitch up to 12 deg, any yaw): a ground point projected into
     the picture and back comes out within 1 cm
  3. the sign rules: nose-up moves the picture centre FORWARD, right-wing-down moves it LEFT
  4. FieldFrame: to_field(to_ned(x, y)) returns the same x, y
"""
import math
import os
import random
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C
import geometry as G


def rot_body_to_ned(roll, pitch, yaw):
    """Standard aerospace Z-Y-X rotation: body (fwd, right, down) -> NED."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def project(ground_ned, drone_ned, roll, pitch, yaw):
    """What pixel does a ground point land on? (independent of geometry.py)"""
    R = rot_body_to_ned(roll, pitch, yaw)
    v_body = R.T @ (np.array(ground_ned) - np.array(drone_ned))   # point in body frame
    fwd, right, down = v_body
    u = C.CAM_WIDTH / 2 + C.CAM_FX * right / down
    v = C.CAM_HEIGHT / 2 - C.CAM_FY * fwd / down
    return u, v


fails = 0


def check(name, ok, detail=""):
    global fails
    fails += 0 if ok else 1
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}")


print("geometry tests (CAM_FLIP_FORWARD=%s, CAM_FLIP_RIGHT=%s)" % (C.CAM_FLIP_FORWARD, C.CAM_FLIP_RIGHT))
saved = (C.CAM_FLIP_FORWARD, C.CAM_FLIP_RIGHT)
C.CAM_FLIP_FORWARD = C.CAM_FLIP_RIGHT = False     # the independent model has no flips

# 1. level camera == old simple formula
f, r = G.pixel_to_body(400, 100, 3.5)
check("level camera, simple formula",
      abs(f - (-(100 - 240) / C.CAM_FY * 3.5)) < 1e-9 and abs(r - ((400 - 320) / C.CAM_FX * 3.5)) < 1e-9,
      f"fwd={f:.3f} right={r:.3f}")

# 2. random tilts / yaws / heights round trip
random.seed(5)
worst = 0.0
for _ in range(2000):
    roll, pitch = (math.radians(random.uniform(-12, 12)) for _ in range(2))
    yaw = random.uniform(-math.pi, math.pi)
    vert_h = random.uniform(1.5, 4.5)
    drone = np.array([random.uniform(0, 30), random.uniform(-4, 4), -vert_h])   # NED, z negative = up
    gnd = np.array([drone[0] + random.uniform(-2, 2), drone[1] + random.uniform(-1.5, 1.5), 0.0])
    u, v = project(gnd, drone, roll, pitch, yaw)
    if not (0 <= u < C.CAM_WIDTH and 0 <= v < C.CAM_HEIGHT):
        continue
    # lidar range is measured along the tilted camera axis: vertical / (cos roll cos pitch)
    lidar_range = vert_h / (math.cos(roll) * math.cos(pitch))
    fwd, right = G.pixel_to_body(u, v, lidar_range, roll, pitch)
    n, e = G.body_to_ned(fwd, right, drone[0], drone[1], yaw)
    worst = max(worst, math.hypot(n - gnd[0], e - gnd[1]))
check("tilted camera round trip (2000 random cases, tilt <= 12 deg)", worst < 0.01,
      f"worst error {worst*100:.2f} cm")

# how bad would it be WITHOUT the correction? (the reason for this fix)
roll = pitch = math.radians(10)
drone = np.array([10.0, 0.0, -3.5])
gnd = np.array([10.5, 0.4, 0.0])
u, v = project(gnd, drone, roll, pitch, 0.0)
f0, r0 = G.pixel_to_body(u, v, 3.5 / (math.cos(roll) * math.cos(pitch)))           # no tilt info
f1, r1 = G.pixel_to_body(u, v, 3.5 / (math.cos(roll) * math.cos(pitch)), roll, pitch)
err0 = math.hypot(f0 - 0.5, r0 - 0.4)
err1 = math.hypot(f1 - 0.5, r1 - 0.4)
check("10 deg tilt: correction helps", err1 < 0.01 < err0,
      f"error without correction {err0:.2f} m -> with correction {err1*100:.1f} cm")

# 3. sign rules at the picture centre
fc, rc = G.pixel_to_body(320, 240, 3.0, 0.0, math.radians(10))
check("nose UP  -> picture centre is AHEAD of the drone", fc > 0.4 and abs(rc) < 1e-9, f"fwd={fc:.2f}")
fc, rc = G.pixel_to_body(320, 240, 3.0, math.radians(10), 0.0)
check("right wing DOWN -> picture centre is to the LEFT", rc < -0.4 and abs(fc) < 1e-9, f"right={rc:.2f}")

# 4. field frame round trip for any start heading
ff = G.FieldFrame(2.0, -3.0, math.radians(137))
ok = all(abs(ff.to_field(*ff.to_ned(x, y))[0] - x) < 1e-9 and abs(ff.to_field(*ff.to_ned(x, y))[1] - y) < 1e-9
         for x in (0, 7.5, 39) for y in (-5, 0, 3.3))
check("FieldFrame round trip (start heading 137 deg)", ok)
n, e = ff.to_ned(10, 0)
check("field +x is the way the nose pointed", abs(math.atan2(e - ff.e0, n - ff.n0) - math.radians(137)) < 1e-9)

C.CAM_FLIP_FORWARD, C.CAM_FLIP_RIGHT = saved
print("\nALL PASS" if not fails else f"\n{fails} TEST(S) FAILED")
sys.exit(1 if fails else 0)
