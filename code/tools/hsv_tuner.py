"""
tools/hsv_tuner.py  -  find the right HSV numbers for YOUR mines, on YOUR ground.
Run on a laptop (needs a screen):   python tools/hsv_tuner.py photo.jpg

Move the 6 sliders until ONLY the mine you care about is white in the
'mask' window. Write the numbers into config.MINE_COLOURS.
Do it for each colour, in the real light of the competition field.
"""
import sys

import cv2
import numpy as np

img = cv2.imread(sys.argv[1])
img = cv2.resize(img, (640, int(640 * img.shape[0] / img.shape[1])))
hsv = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2HSV)

cv2.namedWindow("sliders")
for name, maxv, start in [("H low", 179, 0), ("H high", 179, 179),
                          ("S low", 255, 100), ("S high", 255, 255),
                          ("V low", 255, 70), ("V high", 255, 255)]:
    cv2.createTrackbar(name, "sliders", start, maxv, lambda v: None)

print("Press q to quit. The current numbers are printed when you quit.")
while True:
    g = lambda n: cv2.getTrackbarPos(n, "sliders")
    lo = (g("H low"), g("S low"), g("V low"))
    hi = (g("H high"), g("S high"), g("V high"))
    mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
    cv2.imshow("photo", img)
    cv2.imshow("mask", mask)
    if cv2.waitKey(30) & 0xFF == ord("q"):
        break
print(f"\nCopy into config.py:   [({lo}, {hi})]")
cv2.destroyAllWindows()
