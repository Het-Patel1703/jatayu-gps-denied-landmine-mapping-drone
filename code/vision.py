"""
vision.py  -  finds coloured mine discs in camera pictures.

Pipeline (like sorting coloured sweets on a green carpet):
  1. blur        - remove tiny noise (grass blades)
  2. BGR -> HSV  - describe each pixel by colour NAME (hue), not by mix
  3. mask        - keep only pixels whose colour looks like a mine colour
  4. clean up    - erase specks, fill small holes
  5. contours    - draw an outline around every blob
  6. filters     - keep blobs with the right SIZE and ROUND shape
"""
import math
import time

import cv2
import numpy as np

import config as C
import geometry as G


class MineDetector:
    def __init__(self):
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def colour_mask(self, hsv, ranges):
        mask = None
        for lo, hi in ranges:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)   # remove specks
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)  # fill holes
        return mask

    def detect(self, frame_bgr, height):
        """Return a list of detections: dict(u, v, colour, radius_px, circ)."""
        if height < 0.5:                     # on the ground: nothing useful
            return []
        h_img, w_img = frame_bgr.shape[:2]
        blur = cv2.GaussianBlur(frame_bgr, (5, 5), 0)
        hsv = cv2.cvtColor(blur, cv2.COLOR_BGR2HSV)

        # Expected size of a mine in pixels at this height (pin-hole rule)
        r_min = C.MINE_RADIUS_MIN * C.CAM_FX / height
        r_max = C.MINE_RADIUS_MAX * C.CAM_FX / height
        area_min = 0.35 * math.pi * r_min ** 2      # allow ellipses / blur
        area_max = 1.8 * math.pi * r_max ** 2

        found = []
        for colour, ranges in C.MINE_COLOURS.items():
            mask = self.colour_mask(hsv, ranges)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < area_min or area > area_max:
                    continue
                x, y, w, h = cv2.boundingRect(cnt)
                if x <= 2 or y <= 2 or x + w >= w_img - 2 or y + h >= h_img - 2:
                    continue                     # cut by the picture edge
                perim = cv2.arcLength(cnt, True)
                circ = 4 * math.pi * area / (perim * perim + 1e-6)
                hull_area = cv2.contourArea(cv2.convexHull(cnt)) + 1e-6
                solidity = area / hull_area
                if circ < C.MIN_CIRCULARITY or solidity < C.MIN_SOLIDITY:
                    continue
                if len(cnt) >= 5:
                    (_, _), (a1, a2), _ = cv2.fitEllipse(cnt)
                    if max(a1, a2) / (min(a1, a2) + 1e-6) > C.MAX_ELLIPSE_RATIO:
                        continue
                mom = cv2.moments(cnt)
                u, v = mom["m10"] / mom["m00"], mom["m01"] / mom["m00"]
                found.append(dict(u=u, v=v, colour=colour,
                                  radius_px=math.sqrt(area / math.pi), circ=circ))
        return found

    @staticmethod
    def draw(frame, detections):
        out = frame.copy()
        for d in detections:
            c = (int(d["u"]), int(d["v"]))
            cv2.circle(out, c, int(d["radius_px"]) + 6, (255, 255, 255), 2)
            cv2.putText(out, d["colour"], (c[0] + 10, c[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        return out


# ----------------------------------------------------------------------
# Cameras: three kinds, all with the same .read() so the rest of the
# code does not care which one is used.
# ----------------------------------------------------------------------
class PiCamera:
    """The real Raspberry Pi Camera V2 (uses the Picamera2 library)."""

    def __init__(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        # raw=1640x1232 forces the sensor mode that sees the FULL field of
        # view (62 x 49 deg). Without it, 640x480 may use a CROPPED mode and
        # all your distance maths (CAM_FX) would be wrong.
        cfg = self.cam.create_video_configuration(
            main={"size": (C.CAM_WIDTH, C.CAM_HEIGHT), "format": "RGB888"},
            raw={"size": (1640, 1232)},
            controls={"FrameRate": C.CAM_FPS})
        if C.CAM_ROTATE_180:                     # applies to stills, frames and video
            from libcamera import Transform
            cfg["transform"] = Transform(hflip=1, vflip=1)
        self.cam.configure(cfg)
        self.cam.start()
        time.sleep(1)

    def read(self, drone=None):
        # "RGB888" in Picamera2 is stored as B,G,R - exactly what OpenCV wants
        return self.cam.capture_array()

    recording = False

    def start_recording(self, path):
        """Record the camera to an .mp4 (hardware encoder) while frames are still read."""
        from picamera2.encoders import H264Encoder
        from picamera2.outputs import FfmpegOutput
        self.cam.start_encoder(H264Encoder(bitrate=4_000_000), FfmpegOutput(path))
        self.recording = True

    def stop_recording(self):
        if self.recording:
            self.recording = False
            self.cam.stop_encoder()


class VideoCamera:
    """Reads a recorded video file (or a USB webcam with source=0)."""

    def __init__(self, source):
        self.cap = cv2.VideoCapture(source)

    def read(self, drone=None):
        ok, frame = self.cap.read()
        if not ok:
            return None
        return cv2.resize(frame, (C.CAM_WIDTH, C.CAM_HEIGHT))


class SimCamera:
    """Fake camera for the simulator: draws what a real camera would see,
    using a secret list of 'true' mine positions. Lets you test the whole
    mission on a laptop before risking the real drone."""

    COLOURS_BGR = {"red": (40, 40, 210), "orange": (30, 130, 240),
                   "yellow": (40, 220, 235), "blue": (200, 90, 30),
                   "purple": (160, 50, 130)}

    def __init__(self, true_mines_field, field_frame_getter, seed=1):
        self.true_mines = true_mines_field   # list of (x, y, radius, colour)
        self.get_frame = field_frame_getter
        rng = np.random.default_rng(seed)
        self.noise = rng.integers(0, 40, (C.CAM_HEIGHT, C.CAM_WIDTH, 1), dtype=np.uint8)

    def read(self, drone):
        time.sleep(1.0 / C.CAM_FPS)                     # wait for the "next frame" FIRST, then
                                                        # draw it from the position NOW (sleeping
                                                        # after drawing made the picture stale)
        img = np.zeros((C.CAM_HEIGHT, C.CAM_WIDTH, 3), np.uint8)
        img[:] = (40, 120, 60)                          # grass green (BGR)
        img = cv2.add(img, np.repeat(self.noise, 3, axis=2))
        ff = self.get_frame()
        h = max(drone.height(), 0.3)
        if ff is not None:
            for (x, y, r, colour) in self.true_mines:
                n, e = ff.to_ned(x, y)
                u, v = G.ned_to_pixel(n, e, drone.north, drone.east, drone.yaw, h)
                rp = r * C.CAM_FX / h
                if -rp < u < C.CAM_WIDTH + rp and -rp < v < C.CAM_HEIGHT + rp:
                    cv2.circle(img, (int(u), int(v)), int(rp),
                               self.COLOURS_BGR[colour], -1)
        return img
