"""
tools/batch_detect.py  -  run the mine detector on a whole FOLDER of photos.

  python tools/batch_detect.py photos/ 3.5

For every photo: writes an annotated copy into photos_out/ and one line in
photos_out/summary.csv  (file, mines found, colours). Then YOU check the
pictures and fill in the 'true_mines' column to get your detection score:
   recall    = found real mines / all real mines      (did we miss any?)
   precision = found real mines / all detections      (any false alarms?)
"""
import csv
import glob
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C
from vision import MineDetector

folder, height = sys.argv[1].rstrip("/\\"), float(sys.argv[2])
out = folder + "_out"
os.makedirs(out, exist_ok=True)
files = sorted(f for ext in ("jpg", "jpeg", "png", "JPG", "PNG")
               for f in glob.glob(os.path.join(folder, f"*.{ext}")))
if not files:
    sys.exit(f"no pictures found in {folder}")

det = MineDetector()
total = 0
with open(os.path.join(out, "summary.csv"), "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(["file", "mines_found", "colours", "true_mines (fill in)"])
    for f in files:
        img = cv2.imread(f)
        img = cv2.resize(img, (C.CAM_WIDTH, C.CAM_HEIGHT))
        found = det.detect(img, height)
        total += len(found)
        cv2.imwrite(os.path.join(out, os.path.basename(f)), MineDetector.draw(img, found))
        w.writerow([os.path.basename(f), len(found),
                    " ".join(sorted(d["colour"] for d in found)), ""])
        print(f"{os.path.basename(f):30s} {len(found)} mines")
print(f"\n{len(files)} pictures, {total} detections -> see {out}/")
