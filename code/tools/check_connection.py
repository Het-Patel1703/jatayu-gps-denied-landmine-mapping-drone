"""
tools/check_connection.py  -  FIRST TEST after wiring the Pi to the FC.
Props OFF. Prints what the flight controller is telling the Pi.

  python3 tools/check_connection.py            (real drone)
  python3 tools/check_connection.py --sim      (simulator)

If you see 'waiting for heartbeat' forever:
  * TX of Pi -> RX of FC, RX of Pi -> TX of FC, GND -> GND
  * SERIALx_PROTOCOL = 2 and SERIALx_BAUD = 921 on the FC (then reboot FC)
  * on the Pi: sudo raspi-config -> Interface -> Serial Port:
       login shell = NO, serial hardware = YES   (then reboot Pi)
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C
from drone import Drone

d = Drone(C.SIM_CONNECTION if "--sim" in sys.argv else C.FC_CONNECTION, C.FC_BAUD)
d.start()
for _ in range(60):
    front = d.front_obstacle()
    print(f"mode={d.mode:9s} armed={d.armed!s:5s} "
          f"pos N={d.north:6.2f} E={d.east:6.2f} D={d.down:6.2f}  "
          f"yaw={math.degrees(d.yaw):6.1f}deg  "
          f"down_lidar={d.down_dist}  front_lidar={front}  "
          f"batt={d.battery_v}  ekf_flags={d.ekf_flags}")
    time.sleep(1)
