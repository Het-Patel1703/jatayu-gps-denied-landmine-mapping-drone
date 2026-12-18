"""
status_led.py  -  what the flight controller says -> the colour of the LEDs.

    no link / error / not ready ->  RED blinking
    ready to arm                ->  YELLOW steady
    armed                       ->  GREEN steady
    still starting up           ->  white breathing  (first STATUS_GRACE_S seconds)

"Ready to arm" comes from the flight controller's own SYS_STATUS message: the
PREARM_CHECK bit is set when ALL its pre-arm checks pass (the same test that
decides whether arming is allowed). If a flight controller never reports that bit,
we fall back to: position estimate OK and no recent error message.
Errors are the FC's own messages of severity "error" or worse (PreArm failures,
EKF/compass/sensor failures ...) from the last few seconds.
"""
import threading
import time

PREARM_BIT = 0x10000000          # MAV_SYS_STATUS_PREARM_CHECK
STATUS_GRACE_S = 20.0            # after the link first appears, "not ready" is shown as white breathing
LINK_LOST_S = 3.0                # no heartbeat for this long = no link
ERROR_WINDOW_S = 8.0             # an FC error message counts for this long
ERROR_SEVERITY = 3               # MAV_SEVERITY_ERROR and worse (0..3)

STATE_LED = {"no_link": "red_blink", "error": "red_blink", "not_ready": "red_blink",
             "starting": "white_breathe", "ready": "yellow", "armed": "green"}


def drone_state(d, now=None, first_seen=None):
    """One of: no_link, error, not_ready, starting, ready, armed."""
    now = time.time() if now is None else now
    if d.last_hb is None or now - d.last_hb > LINK_LOST_S:
        return "no_link"
    recent = [(t, s, x) for (t, s, x) in d.status_texts if now - t <= ERROR_WINDOW_S and s <= ERROR_SEVERITY]
    if recent:
        return "error"
    if d.armed:
        return "armed"
    known = bool(d.sys_present & PREARM_BIT)
    ekf_ok = bool(d.ekf_flags & (8 | 16))
    ready = bool(d.sys_health & PREARM_BIT) if known else ekf_ok
    if ready and ekf_ok:
        return "ready"
    if first_seen is not None and now - first_seen < STATUS_GRACE_S:
        return "starting"
    return "not_ready"


def why_not_ready(d, now=None):
    """A sentence for the terminal: the newest recent FC error, if any."""
    now = time.time() if now is None else now
    recent = [x for (t, s, x) in d.status_texts if now - t <= 30 and s <= ERROR_SEVERITY]
    return recent[-1] if recent else None


class StatusMonitor:
    """Background thread: keeps the LEDs showing the flight controller's state until
    stopped. `hold(mode, seconds)` temporarily shows something else (for example
    blue while the drone is listening)."""

    def __init__(self, drone, leds, log=print):
        self.drone, self.leds, self.log = drone, leds, log
        self.state = "starting"
        self._first = time.time()
        self._hold = (None, 0.0)
        self._running = False

    def start(self):
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()
        return self

    def stop(self):
        self._running = False

    def hold(self, mode, seconds):
        self._hold = (mode, time.time() + seconds)

    def release(self):
        self._hold = (None, 0.0)

    def _loop(self):
        last = None
        while self._running:
            now = time.time()
            self.state = drone_state(self.drone, now, self._first)
            if self.state == "no_link":
                self._first = now                   # restart the grace period when the link returns
            mode, until = self._hold
            if mode and now < until:
                self.leds.set(mode)
            else:
                self.leds.set(STATE_LED[self.state])
            if self.state != last:
                note = why_not_ready(self.drone, now) if self.state in ("error", "not_ready") else None
                self.log(f"[status] {self.state}" + (f" - the flight controller says: {note}" if note else ""))
                last = self.state
            time.sleep(0.4)
