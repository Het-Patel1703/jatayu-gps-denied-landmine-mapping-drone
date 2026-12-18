"""
tools/preflight_check.py  -  GO / NO-GO check before every autonomous flight.
Run on the Pi with the battery plugged in and props OFF (or on, only if the
pilot is ready). It does NOT arm the drone.

  sudo python3 tools/preflight_check.py          (real drone)
  python3 tools/preflight_check.py --sim         (simulator)

Checks: FC link, battery voltage, EKF position, down lidar, obstacle plan,
Pi power (buck converter!) and temperature, camera picture, LED library,
mode, not armed. Prints a clear GO or NO-GO list.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as C
from drone import Drone
import pi_status

SIM = "--sim" in sys.argv
results = []


def check(name, ok, detail):
    results.append((name, ok, detail))
    print(f"  [{'OK ' if ok else 'BAD'}] {name:22s} {detail}")


print("=== PRE-FLIGHT CHECK ===")
try:
    d = Drone(C.SIM_CONNECTION if SIM else C.FC_CONNECTION, C.FC_BAUD)
    d.start()
    check("flight controller link", True, f"heartbeat from system {d.m.target_system}")
except Exception as e:
    check("flight controller link", False, f"no heartbeat ({e})")
    print("\nNO-GO: fix the Pi <-> FC wiring / SERIAL settings first.")
    sys.exit(1)

d.set_ekf_origin(C.EKF_ORIGIN_LAT, C.EKF_ORIGIN_LON, C.EKF_ORIGIN_ALT)
time.sleep(4)                                  # let fresh messages arrive

# Battery
v = d.battery_v
if v is None:
    check("battery voltage", False, "no reading (BATT_MONITOR set?)")
elif SIM:
    check("battery voltage", True, f"{v:.2f} V (simulator, 3S)")
else:
    check("battery voltage", v >= 15.6, f"{v:.2f} V (need >= 15.6 V = 3.9 V/cell to start)")

# EKF
ok = bool(d.ekf_flags & 8 or d.ekf_flags & 16)
check("EKF position estimate", ok, f"flags={d.ekf_flags} (needs bit 8 or 16)")

# Down lidar
if SIM:
    check("down lidar (MTF-01)", True, "skipped in simulator")
else:
    dd = d.down_dist
    check("down lidar (MTF-01)", dd is not None and time.time() - d.down_time < 1,
          f"{dd} m" if dd is not None else "no DISTANCE_SENSOR orientation 25")

# Obstacles (no forward sensor on this build)
if SIM:
    check("obstacle plan", True, "simulated poles are used as known obstacles")
elif C.USE_FRONT_LIDAR:
    f = d.front_obstacle()
    check("forward sensor", f is not None,
          f"{f:.2f} m" if f is not None else "no fresh orientation-0 reading")
else:
    n = len(C.KNOWN_OBSTACLES)
    print(f"  [INFO] no forward sensor: poles must be given as --obstacle X,Y "
          f"(config.KNOWN_OBSTACLES has {n})")

# Pi power: the buck converter must hold 5 V under flight load
thr = pi_status.get_throttled()
if thr is None:
    check("Pi power (buck conv.)", True, "not a Pi - skipped")
else:
    check("Pi power (buck conv.)", (thr & 0x7) == 0,
          "; ".join(pi_status.describe(thr)) + ("  <- fix the 5 V supply before flying" if thr & 0x7 else ""))
    t = pi_status.cpu_temp()
    if t is not None:
        check("Pi temperature", t < 75, f"{t:.0f} C")

# Attitude sanity (drone level on the ground)
tilt = math.degrees(max(abs(d.roll), abs(d.pitch)))
check("drone level", tilt < 8, f"tilt {tilt:.1f} deg")
check("heading", True, f"yaw {math.degrees(d.yaw):.1f} deg (field x will point this way)")

# Not armed, sensible mode
check("disarmed", not d.armed, "armed!" if d.armed else "yes")
check("flight mode", d.mode in ("STABILIZE", "ALT_HOLD", "LOITER", "GUIDED", "LAND"),
      d.mode)

# The flight controller's own pre-arm checks (this includes "RC not found": while a Pi
# program runs it sends a neutral RC signal, config.PI_RC_OVERRIDE, which clears that check)
if not SIM:
    import status_led
    known = bool(d.sys_present & status_led.PREARM_BIT)
    ready = bool(d.sys_health & status_led.PREARM_BIT)
    why = status_led.why_not_ready(d)
    check("flight-controller pre-arm checks", ready if known else True,
          ("pass" if ready else f"FAILING - {why or 'no PreArm message seen yet (try again in 30 s)'}") if known
          else "this firmware does not report them; arming will tell")

# Camera
if SIM:
    check("camera", True, "simulator uses the fake camera")
else:
    try:
        from vision import PiCamera
        cam = PiCamera()
        frame = cam.read()
        mean = float(frame.mean())
        check("camera", 15 < mean < 240, f"picture OK, brightness {mean:.0f}/255")
    except Exception as e:
        check("camera", False, f"{e.__class__.__name__}: {e}")

# LEDs (path visualisation marks) - need root to drive the strip
if SIM:
    check("LED strip", True, "skipped in simulator")
else:
    try:
        import leds
        import board
        import neopixel
        check("LED library", True, "imports OK" + ("" if os.geteuid() == 0 else
              "  (run with sudo: the strip needs root)"))
    except Exception as e:
        check("LED library", False, f"{e.__class__.__name__}: {e}")

d.stop()
bad = [r for r in results if not r[1]]
print("\n" + ("GO  - all checks passed" if not bad else
              "NO-GO - fix these first: " + ", ".join(r[0] for r in bad)))
sys.exit(0 if not bad else 2)
