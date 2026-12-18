"""
tools/test_detector.py  -  test mine detection WITHOUT flying.

  python tools/test_detector.py photo.jpg 3.5        (a photo taken from 3.5 m)
  python tools/test_detector.py video.mp4 3.5        (a recorded video)
  python tools/test_detector.py --synthetic          (a made-up test picture)

Writes the result picture(s) with circles around every detected mine.
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C
from vision import MineDetector


def synthetic_image(height=3.5, seed=3):
    """Grass-like background + 5 coloured discs + 2 distractions."""
    rng = np.random.default_rng(seed)
    img = np.zeros((C.CAM_HEIGHT, C.CAM_WIDTH, 3), np.uint8)
    img[:] = (45, 125, 70)
    img = cv2.add(img, rng.integers(0, 45, img.shape, dtype=np.uint8))
    for _ in range(400):   # grass blades
        x, y = rng.integers(0, C.CAM_WIDTH), rng.integers(0, C.CAM_HEIGHT)
        cv2.line(img, (int(x), int(y)), (int(x + rng.integers(-6, 6)), int(y + 12)),
                 (30, 150, 60), 1)
    discs = [((120, 120), (40, 40, 210)), ((330, 200), (30, 130, 240)),
             ((520, 110), (40, 220, 235)), ((200, 360), (200, 90, 30)),
             ((470, 350), (160, 50, 130))]
    for i, (c, col) in enumerate(discs):
        r = int(0.12 * C.CAM_FX / height)
        axes = (r, int(r * (0.7 if i == 3 else 1.0)))        # one elliptical
        cv2.ellipse(img, c, axes, 20, 0, 360, col, -1)
    cv2.rectangle(img, (40, 400), (140, 415), (40, 40, 210), -1)   # red stick
    cv2.circle(img, (600, 250), 4, (40, 220, 235), -1)             # tiny flower
    return cv2.GaussianBlur(img, (3, 3), 0)


det = MineDetector()
os.makedirs("test_output", exist_ok=True)
if sys.argv[1] == "--synthetic":
    h = 3.5
    frame = synthetic_image(h)
    found = det.detect(frame, h)
    cv2.imwrite("test_output/synthetic_input.jpg", frame)
    cv2.imwrite("test_output/synthetic_result.jpg", MineDetector.draw(frame, found))
    print(f"found {len(found)} mines:", [(d['colour'], int(d['u']), int(d['v'])) for d in found])
else:
    path, h = sys.argv[1], float(sys.argv[2])
    cap = cv2.VideoCapture(path)
    k = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame = cv2.resize(frame, (C.CAM_WIDTH, C.CAM_HEIGHT))
        found = det.detect(frame, h)
        if k % 10 == 0:
            cv2.imwrite(f"test_output/frame_{k:05d}.jpg", MineDetector.draw(frame, found))
        print(f"frame {k}: {len(found)} mines")
        k += 1
