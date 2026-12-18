"""
tools/fake_drone.py  -  a pretend flight controller that behaves like drone.Drone.

It lets us fly the REAL mission code (main.py) on a laptop without ArduPilot:
a point-mass drone that flies to the last position command at the commanded speed.
Used by tools/offline_mission_test.py. It records the true flight track so a test
can measure how close the drone really came to each pole.

`speedup` makes the pretend drone move that many times faster than real time so a
4-minute mission takes about a minute to test.
"""
import math
import threading
import time


class FakeDrone:
    def __init__(self, connection=None, baud=0, speedup=5.0, start=(5.0, -2.0, 0.6)):
        self.speedup = speedup
        self.north, self.east, self.down = start[0], start[1], 0.0
        self.yaw = start[2]
        self.roll = self.pitch = 0.0
        self.vn = self.ve = self.vd = 0.0
        self.front = {}
        self.down_dist = None
        self.down_time = 0.0
        self.battery_v = 16.0
        self.armed = False
        self.mode = "STABILIZE"
        self.ekf_flags = 8 | 16
        self.last_pos_time = time.time()
        self.hold_yaw = None
        self.last_hb = time.time()
        self.sys_present = self.sys_enabled = self.sys_health = 0x10000000   # pre-arm checks pass
        self.status_texts = []
        self.target = None                 # (n, e, down)
        self.speed = 1.5
        self.track = []                    # (t, n, e, down, yaw) every 20 ms
        self.commands = []                 # log of what the mission asked for
        self._lock = threading.Lock()
        self._running = True
        threading.Thread(target=self._physics, daemon=True).start()

    # ---- the "physics" -------------------------------------------------
    def _physics(self):
        dt = 0.02
        while self._running:
            with self._lock:
                if self.armed and self.target is not None and self.mode in ("GUIDED", "LAND"):
                    tn, te, td = self.target
                    dn, de = tn - self.north, te - self.east
                    dist = math.hypot(dn, de)
                    step = min(dist, self.speed * self.speedup * dt)
                    if dist > 1e-9:
                        self.north += dn / dist * step
                        self.east += de / dist * step
                    dz = td - self.down
                    self.down += max(-1.5 * self.speedup * dt, min(1.5 * self.speedup * dt, dz))
                    # yaw: hold the commanded heading, else turn toward the direction of travel
                    want = self.hold_yaw if self.hold_yaw is not None else \
                        (math.atan2(de, dn) if dist > 1.0 else self.yaw)
                    err = (want - self.yaw + math.pi) % (2 * math.pi) - math.pi
                    self.yaw += max(-1.0 * dt * self.speedup, min(1.0 * dt * self.speedup, err))
                    if self.mode == "LAND" and self.down >= -0.02:
                        self.armed = False
                self.last_pos_time = time.time()
                if getattr(self, "link_ok", True):
                    self.last_hb = time.time()            # a live link
                self.track.append((time.time(), self.north, self.east, self.down, self.yaw))
            time.sleep(dt)

    # ---- same interface as drone.Drone ----------------------------------
    def start(self):
        print("[fake drone] connected")

    def stop(self):
        self._running = False

    def close(self):
        self._running = False

    def request_message(self, msg_id, hz):
        pass

    def height(self):
        return max(-self.down, 0.0)

    def front_obstacle(self):
        return None

    def distance_to(self, n, e):
        return math.hypot(n - self.north, e - self.east)

    def set_ekf_origin(self, lat, lon, alt):
        pass

    def wait_position_ok(self, timeout=30):
        return True

    def set_param(self, name, value):
        self.commands.append(("param", name, value))

    def set_speed(self, mps):
        self.speed = mps

    def set_mode(self, name, timeout=10):
        self.mode = name
        self.commands.append(("mode", name))
        return True

    def arm(self, timeout=30):
        self.armed = True
        return True

    def takeoff(self, altitude, timeout=30, check=None):
        self.target = (self.north, self.east, -altitude)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if check:
                check()
            if -self.down >= altitude * 0.9:
                return True
            time.sleep(0.05)
        raise RuntimeError("takeoff timed out")

    def send_position(self, north, east, altitude):
        self.target = (north, east, -altitude)
        self.commands.append(("pos", north, east, altitude, self.hold_yaw))

    def hold_here(self):
        self.send_position(self.north, self.east, -self.down)

    def force_disarm(self, tries=20, wait_s=0.15):
        self.commands.append(("force_disarm",))
        self.armed = False
        return True

    def land(self):
        self.mode = "LAND"
        self.target = (self.north, self.east, 0.0)
        self.commands.append(("land",))

    def wait_disarmed(self, timeout=60):
        t0 = time.time()
        while time.time() - t0 < timeout and self.armed:
            time.sleep(0.1)
