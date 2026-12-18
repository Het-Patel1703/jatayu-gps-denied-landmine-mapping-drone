"""
visual_odometry.py  -  estimate how the drone moved from how the ground moves in
the camera picture, and blend that with the flight controller's position.

Used for MAPPING only. It never steers the drone.

It needs the distance sensor (for scale) and the gyro heading, so it is a second
opinion on the sideways movement, not a fully independent position. Errors still
add up over a long flight.
"""
import cv2
import numpy as np

import config as C
import geometry as G

MIN_POINTS = 15         # ground features that must agree before the camera is trusted
MIN_HEIGHT = 0.5        # m: closer than this the picture is too blurred to use
MAX_GAP_S = 0.5         # s: longer between two pictures -> do not compare them
MAX_DISAGREE = 0.25     # m in one step: camera this far from the controller = bad step
CAMERA_WEIGHT = 0.5     # share of the camera in the blended position


class VisualOdometry:
    def __init__(self):
        self.prev = None          # (gray, t, height, roll, pitch, yaw, n, e)
        self.cam = None           # camera-only position (n, e)
        self.fused = None         # blended position (n, e)
        self.steps = 0
        self.used = 0             # steps where the camera was good enough

    def update(self, frame, t, height, roll, pitch, yaw, n, e):
        gray = cv2.cvtColor(cv2.resize(frame, None, fx=0.5, fy=0.5), cv2.COLOR_BGR2GRAY)
        now = (gray, t, height, roll, pitch, yaw, n, e)
        if self.prev is None:
            self.cam = np.array((n, e), float)
            self.fused = np.array((n, e), float)
            self.prev = now
            return
        fc = np.array((n - self.prev[6], e - self.prev[7]))
        seen = self._camera_step(self.prev, now)
        self.prev = now
        self.steps += 1
        if seen is None or np.hypot(*(seen - fc)) > MAX_DISAGREE:
            self.cam += fc
            self.fused += fc
            return
        self.used += 1
        self.cam += seen
        self.fused += CAMERA_WEIGHT * seen + (1.0 - CAMERA_WEIGHT) * fc

    @staticmethod
    def _camera_step(a, b):
        """Drone movement (north, east) between two pictures, or None."""
        g0, t0, h0, r0, p0, y0 = a[:6]
        g1, t1, h1, r1, p1, y1 = b[:6]
        if t1 - t0 > MAX_GAP_S or min(h0, h1) < MIN_HEIGHT:
            return None
        pts = cv2.goodFeaturesToTrack(g0, 150, 0.01, 8)
        if pts is None or len(pts) < MIN_POINTS:
            return None
        nxt, ok, _ = cv2.calcOpticalFlowPyrLK(g0, g1, pts, None, winSize=(21, 21), maxLevel=3)
        old, new = pts[ok[:, 0] == 1, 0, :], nxt[ok[:, 0] == 1, 0, :]
        if len(old) < MIN_POINTS:
            return None
        model, inliers = cv2.estimateAffinePartial2D(old, new, ransacReprojThreshold=1.5)
        if model is None or int(inliers.sum()) < MIN_POINTS:
            return None
        keep = inliers[:, 0] == 1
        moves = []
        for (u0, v0), (u1, v1) in zip(old[keep] * 2.0, new[keep] * 2.0):
            f0, s0 = G.pixel_to_body(u0, v0, h0, r0, p0)
            f1, s1 = G.pixel_to_body(u1, v1, h1, r1, p1)
            n0, e0 = G.body_to_ned(f0, s0, 0.0, 0.0, y0)
            n1, e1 = G.body_to_ned(f1, s1, 0.0, 0.0, y1)
            moves.append((n0 - n1, e0 - e1))      # the ground point did not move, the drone did
        return np.median(np.array(moves), axis=0)
