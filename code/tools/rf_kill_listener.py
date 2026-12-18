"""
tools/rf_kill_listener.py  -  the radio emergency stop WITHOUT flying a mission.

  python3 tools/rf_kill_listener.py --bench   only listen and print (no flight controller):
                                              test the receiver wiring and the range.
  python3 tools/rf_kill_listener.py           listen AND disarm the drone when the button is
                                              pressed (use during manual flights: it owns the
                                              flight-controller link, so do not run main.py).

Run it with:  bash run.sh tools/rf_kill_listener.py --bench
Stop with Ctrl+C.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import config as C            # noqa: E402
from rf_kill import RfKillReceiver   # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--bench", action="store_true", help="no flight controller, just print what is heard")
args = p.parse_args()

drone = None
if not args.bench:
    from drone import Drone
    drone = Drone(C.FC_CONNECTION, C.FC_BAUD)
    drone.start()


def on_kill():
    print("!!! KILL !!!", flush=True)
    if drone is not None:
        print("disarmed" if drone.force_disarm() else "WARNING: still armed - tried 20 times", flush=True)


rx = RfKillReceiver(on_kill, C.RF_KEY)
rx.start(C.RF_KILL_PIN)
print("Listening. Press the ground-station button to test; Ctrl+C to stop.")
last = None
try:
    while True:
        age = rx.alive_age()
        state = "no signal yet" if age is None else (f"link OK ({age:.1f} s ago)" if age < 3 else f"LINK LOST ({age:.0f} s)")
        if state != last or age is None:
            print(f"[link] {state}   alive frames {rx.alives}, kill frames {rx.kills}", flush=True)
            last = state
        time.sleep(1.0)
except KeyboardInterrupt:
    rx.stop()
