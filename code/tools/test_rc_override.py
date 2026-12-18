"""
tools/test_rc_override.py  -  offline test of the Pi's RC override (no flight controller needed).
Run:  python tools/test_rc_override.py
"""
import os
import sys
import threading
import time
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config as C
import drone as D

fails = []


def check(name, ok, extra=""):
    print(("PASS  " if ok else "FAIL  ") + name + (f"   {extra}" if extra and not ok else ""))
    if not ok:
        fails.append(name)


class Mav:
    def __init__(self):
        self.rc = []
        self.hb = 0

    def rc_channels_override_send(self, *a):
        self.rc.append((time.time(), a))

    def heartbeat_send(self, *a):
        self.hb += 1

    def command_long_send(self, *a):
        pass


class M:
    target_system, target_component = 1, 1

    def __init__(self):
        self.mav = Mav()
        self.closed = False

    def wait_heartbeat(self, timeout=30):
        return object()

    def recv_match(self, blocking=True, timeout=1):
        time.sleep(0.05)
        return None

    def close(self):
        self.closed = True


def make():
    d = D.Drone.__new__(D.Drone)
    d.m = M()
    d.north = d.east = d.down = 0.0
    d._running = False
    d._lock = threading.Lock()
    d.last_hb = None
    d.sys_present = d.sys_enabled = d.sys_health = 0
    d.status_texts = []
    return d


# 1. enabled: start() sends the neutral RC signal at about 10 Hz
C.PI_RC_OVERRIDE = True
d = make()
d.request_message = lambda *a: None
_sleep = time.sleep
time.sleep = lambda s: _sleep(min(s, 0.05)) if s >= 1 else _sleep(s)     # do not wait 1 s inside start()
d.start(timeout=1)
_sleep(1.0)
msgs = d.m.mav.rc_channels_override_send and d.m.mav.rc
n = len(msgs)
check("override sent about 10 times a second", 7 <= n <= 14, f"{n} messages in 1 s")
a = msgs[0][1]
check("addressed to the flight controller", a[0] == 1 and a[1] == 1, str(a[:2]))
check("roll, pitch, yaw centred (1500)", (a[2], a[3], a[5]) == (1500, 1500, 1500), str(a))
check("throttle low and above the RC-failsafe value", a[4] == C.PI_RC_THROTTLE_PWM >= 980, str(a))
check("mode switch = position 1, channel 6 low (no takeover)", a[6] == C.PI_RC_MODE_PWM and a[7] == C.PI_RC_CH6_PWM, str(a))
check("channels 7 and 8 left alone (65535)", a[8] == 65535 and a[9] == 65535, str(a))
check("heartbeats still sent", d.m.mav.hb >= 1)

# 2. stops when the program closes the drone
d.close()
before = len(d.m.mav.rc)
_sleep(0.5)
check("override stops after close()", len(d.m.mav.rc) == before and d.m.closed)

# 3. disabled: nothing is sent
C.PI_RC_OVERRIDE = False
d = make()
d.request_message = lambda *a: None
d.start(timeout=1)
_sleep(0.5)
check("setting False: no override is sent (real RC receiver in use)", len(d.m.mav.rc) == 0, str(len(d.m.mav.rc)))
d.close()

time.sleep = _sleep
print()
print("ALL PASS" if not fails else f"{len(fails)} FAILED: {fails}")
sys.exit(1 if fails else 0)
