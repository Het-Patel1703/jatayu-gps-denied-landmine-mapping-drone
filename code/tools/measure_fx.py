"""
tools/measure_fx.py  -  measure the camera's focal length in pixels (CAM_FX).

Take a photo pointing STRAIGHT DOWN at a measuring tape / stick of known length
from a known height (e.g. 1.00 m stick from 2.00 m). Then:

  python tools/measure_fx.py snap.jpg 1.00 2.00
     -> a window opens: click both ends of the stick, press any key.
  python tools/measure_fx.py --points 120 240 652 238 --width 640 1.00 2.00
     -> same maths without a window (you read the pixel positions yourself)

Rule (similar triangles):  FX = pixel_length * height / real_length
The result is scaled to a 640-pixel-wide picture, the size config.py uses.
"""
import math
import sys


def fx_from_points(p1, p2, img_width, real_len, height):
    px = math.dist(p1, p2) * 640.0 / img_width
    return px * height / real_len


if "--points" in sys.argv:
    i = sys.argv.index("--points")
    x1, y1, x2, y2 = map(float, sys.argv[i + 1:i + 5])
    width = float(sys.argv[sys.argv.index("--width") + 1])
    real_len, height = float(sys.argv[-2]), float(sys.argv[-1])
    fx = fx_from_points((x1, y1), (x2, y2), width, real_len, height)
else:
    import cv2
    path, real_len, height = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    img = cv2.imread(path)
    scale = 1000 / max(img.shape[:2])
    view = cv2.resize(img, None, fx=scale, fy=scale) if scale < 1 else img.copy()
    pts = []

    def click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 2:
            pts.append((x, y))
            cv2.circle(view, (x, y), 5, (0, 0, 255), -1)
            cv2.imshow("click both ends", view)

    cv2.imshow("click both ends", view)
    cv2.setMouseCallback("click both ends", click)
    cv2.waitKey(0)
    if len(pts) < 2:
        sys.exit("you must click two points")
    s = 1 / scale if scale < 1 else 1
    p1 = (pts[0][0] * s, pts[0][1] * s)
    p2 = (pts[1][0] * s, pts[1][1] * s)
    fx = fx_from_points(p1, p2, img.shape[1], real_len, height)

print(f"CAM_FX = {fx:.1f}   (put this in config.py; expected about 530 for the Camera V2)")
if not 450 < fx < 620:
    print("WARNING: far from 530 -> was the camera straight down? height right? cropped mode?")
