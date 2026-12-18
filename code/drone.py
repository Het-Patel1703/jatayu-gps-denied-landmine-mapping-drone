"""
drone.py  -  talks to the flight controller (ArduPilot) using MAVLink.

Think of this file as the "TV remote" for the drone. The Raspberry Pi
presses buttons (arm, take off, go there, land) and the flight controller
does the hard balancing work.

Works the same with the real drone (/dev/serial0) and the simulator (SITL).
"""
import math
import threading
import time

from pymavlink import mavutil

import config as C

# ArduCopter flight-mode numbers (from the ArduPilot documentation)
COPTER_MODES = {
    "STABILIZE": 0, "ACRO": 1, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4,
    "LOITER": 5, "RTL": 6, "CIRCLE": 7, "LAND": 9, "POSHOLD": 16,
    "BRAKE": 17, "GUIDED_NOGPS": 20,
}
MODE_NAMES = {v: k for k, v in COPTER_MODES.items()}

# Only use x, y, z position from SET_POSITION_TARGET_LOCAL_NED
# (ignore velocity, acceleration, yaw and yaw-rate)  ->  0b110111111000
POSITION_ONLY_MASK = 3576
# x, y, z AND yaw (ignore velocity, acceleration, yaw-rate)  ->  0b100111111000
POSITION_YAW_MASK = 2552


class Drone:
    def __init__(self, connection, baud=921600):
        print(f"[drone] connecting to {connection} ...")
        self.m = mavutil.mavlink_connection(connection, baud=baud)

        # Latest values, updated all the time by the reader thread
        self.north = self.east = self.down = 0.0   # metres from EKF origin
        self.vn = self.ve = self.vd = 0.0          # m/s
        self.roll = self.pitch = self.yaw = 0.0    # radians
        self.front = {}                            # sensor id -> (metres, time)
        self.down_dist = None                      # metres, MTF-01 lidar
        self.down_time = 0.0
        self.battery_v = None
        self.armed = False
        self.mode = "UNKNOWN"
        self.ekf_flags = 0
        self.last_pos_time = 0.0
        self.hold_yaw = None                       # radians (NED); None = let the FC choose
        self.last_hb = None                        # time of the last flight-controller heartbeat
        self.sys_present = self.sys_enabled = self.sys_health = 0   # SYS_STATUS sensor bit masks
        self.status_texts = []                     # (time, severity, text) the FC said, newest last
        self.height_bias = 0.0                     # m: how far the FC's height is above the lidar's
        self._bias_time = None

        self._running = False
        self._lock = threading.Lock()

    # ------------------------------------------------------------------
    # Start-up
    # ------------------------------------------------------------------
    def start(self, timeout=30):
        print("[drone] waiting for heartbeat (the FC saying 'I am alive') ...")
        hb = self.m.wait_heartbeat(timeout=timeout)
        if hb is None:                   # pymavlink returns None on timeout - it does NOT raise
            raise RuntimeError("no heartbeat from the flight controller in 30 s "
                               "(check TX/RX wires, SERIALx_PROTOCOL=2, SERIALx_BAUD=921, "
                               "FC powered?)")
        print(f"[drone] heartbeat from system {self.m.target_system}")
        self._running = True
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._heartbeat_sender, daemon=True).start()
        if C.PI_RC_OVERRIDE:                       # the Pi stands in for the RC receiver (see config.py)
            threading.Thread(target=self._rc_override_sender, daemon=True).start()
        # Ask the FC to send us the messages we need. Faster = fresher position
        # for the camera maths (at 1.5 m/s, 100 ms old data = 15 cm of error).
        self.request_message(32, 20)    # LOCAL_POSITION_NED
        self.request_message(30, 25)    # ATTITUDE
        self.request_message(132, 20)   # DISTANCE_SENSOR
        self.request_message(1, 2)      # SYS_STATUS (battery)
        self.request_message(193, 2)    # EKF_STATUS_REPORT
        time.sleep(1)

    def _heartbeat_sender(self):
        """Tell the FC 'the companion computer is alive' once a second.
        If you set FS_GCS_ENABLE=5 on the FC, it LANDS by itself when these stop
        (Pi crashed / browned out / cable fell off) - the Pi has no other watchdog."""
        while self._running:
            try:
                self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                          mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            except Exception:
                pass
            time.sleep(1.0)

    def _rc_override_sender(self):
        """Send a neutral RC signal 10 times a second (RC_CHANNELS_OVERRIDE) so the flight
        controller sees an RC input and its 'RC not found' pre-arm check clears. Sticks centred,
        throttle low, mode switch in position 1, channel 6 (pilot takeover) low. 65535 = leave alone.
        It stops when the program stops: the FC then falls back to its own failsafes."""
        while self._running:
            try:
                self.m.mav.rc_channels_override_send(
                    self.m.target_system, self.m.target_component,
                    C.PI_RC_ROLL_PITCH_YAW_PWM, C.PI_RC_ROLL_PITCH_YAW_PWM, C.PI_RC_THROTTLE_PWM,
                    C.PI_RC_ROLL_PITCH_YAW_PWM, C.PI_RC_MODE_PWM, C.PI_RC_CH6_PWM, 65535, 65535)
            except Exception:
                pass
            time.sleep(0.1)

    def stop(self):
        self._running = False

    def close(self):
        """Stop and let go of the serial port (another program can then use it)."""
        self._running = False
        time.sleep(1.2)                  # the reader thread wakes up within a second
        try:
            self.m.close()
        except Exception:
            pass

    def request_message(self, msg_id, hz):
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)

    def _reader(self):
        """Runs forever in the background, reading every message."""
        while self._running:
            msg = self.m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = msg.get_type()
            now = time.time()
            with self._lock:
                if t == "LOCAL_POSITION_NED":
                    self.north, self.east, self.down = msg.x, msg.y, msg.z
                    self.vn, self.ve, self.vd = msg.vx, msg.vy, msg.vz
                    self.last_pos_time = now
                elif t == "ATTITUDE":
                    self.roll, self.pitch, self.yaw = msg.roll, msg.pitch, msg.yaw
                elif t == "DISTANCE_SENSOR":
                    d = msg.current_distance / 100.0
                    if msg.orientation == 0:        # forward (can be several)
                        self.front[msg.id] = (d, now)
                    elif msg.orientation == 25:     # downward
                        self.down_dist, self.down_time = d, now
                elif t == "SYS_STATUS":
                    if msg.voltage_battery not in (0, 65535):
                        self.battery_v = msg.voltage_battery / 1000.0
                    self.sys_present = msg.onboard_control_sensors_present
                    self.sys_enabled = msg.onboard_control_sensors_enabled
                    self.sys_health = msg.onboard_control_sensors_health
                elif t == "EKF_STATUS_REPORT":
                    self.ekf_flags = msg.flags
                elif t == "HEARTBEAT":
                    # ignore heartbeats from ground stations / sensors
                    if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                        continue
                    if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                        continue
                    self.last_hb = now
                    self.armed = bool(msg.base_mode &
                                      mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.mode = MODE_NAMES.get(msg.custom_mode, str(msg.custom_mode))
                elif t == "STATUSTEXT":
                    print(f"[FC says] {msg.text}")
                    self.status_texts.append((now, msg.severity, msg.text))
                    del self.status_texts[:-30]

    # ------------------------------------------------------------------
    # Handy read-only helpers
    # ------------------------------------------------------------------
    def height(self):
        """Height above the ground. Prefer the down lidar, else the EKF."""
        if self.down_dist is not None and time.time() - self.down_time < 0.5:
            return self.down_dist
        return -self.down

    def front_obstacle(self):
        """Closest obstacle ahead in metres (from ALL forward lidars),
        or None if no fresh reading."""
        now = time.time()
        fresh = [d for (d, t) in self.front.values() if now - t < 0.5 and d > 0.05]
        return min(fresh) if fresh else None

    def distance_to(self, n, e):
        return math.hypot(n - self.north, e - self.east)

    # ------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------
    def set_ekf_origin(self, lat, lon, alt):
        """Without GPS the EKF needs a 'zero point' before GUIDED works."""
        print("[drone] setting EKF origin")
        for _ in range(3):                         # harmless to repeat; FC may be still booting
            self.m.mav.set_gps_global_origin_send(
                self.m.target_system, int(lat * 1e7), int(lon * 1e7), int(alt * 1000))
            time.sleep(0.3)

    def wait_position_ok(self, timeout=30):
        """Wait until the EKF says it knows where we are (relative position)."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.ekf_flags & 8 or self.ekf_flags & 16:   # POS_HORIZ_REL / ABS
                print("[drone] EKF position OK")
                return True
            time.sleep(0.5)
        print("[drone] WARNING: EKF position not confirmed, trying anyway")
        return False

    def set_param(self, name, value):
        self.m.mav.param_set_send(
            self.m.target_system, self.m.target_component,
            name.encode(), float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        time.sleep(0.1)

    def set_speed(self, metres_per_second):
        """Change the horizontal speed used for GUIDED position moves."""
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0,
            1, metres_per_second, -1, 0, 0, 0, 0)
        time.sleep(0.1)

    def set_mode(self, name, timeout=10):
        mode_id = COPTER_MODES[name]
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.m.mav.command_long_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id, 0, 0, 0, 0, 0)
            time.sleep(0.5)
            if self.mode == name:
                print(f"[drone] mode is now {name}")
                return True
        raise RuntimeError(f"could not change mode to {name}")

    def arm(self, timeout=30):
        print("[drone] arming ...")
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.m.mav.command_long_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1, 0, 0, 0, 0, 0, 0)
            time.sleep(1.5)
            if self.armed:
                print("[drone] ARMED - motors spinning!")
                return True
        raise RuntimeError("could not arm - read the [FC says] PreArm messages")

    def takeoff(self, altitude, timeout=30, check=None):
        print(f"[drone] taking off to {altitude} m")
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, 0, 0, 0, altitude)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if check:
                check()                 # raises if the pilot took over / must abort
            lidar = self.down_dist * math.cos(self.roll) * math.cos(self.pitch) if (
                self.down_dist is not None and time.time() - self.down_time < 0.5) else 0.0
            if -self.down >= altitude * 0.9 or lidar >= altitude * 0.9:     # whichever sees it first
                print(f"[drone] reached {-self.down:.1f} m (distance sensor {lidar:.1f} m)")
                return True
            time.sleep(0.2)
        raise RuntimeError("takeoff timed out")

    def update_height_bias(self, now=None):
        """How far the flight controller's height is above the distance sensor's
        (smoothed, slew-limited, capped). Not updated when the sensor reading is
        old, out of range or the drone is tilted: the last value is kept then."""
        now = time.time() if now is None else now
        dt = 0.0 if self._bias_time is None else min(now - self._bias_time, 0.5)
        self._bias_time = now
        fresh = self.down_dist is not None and now - self.down_time < 0.5
        if not fresh or not 0.4 < self.down_dist < 6.0 or dt <= 0:
            return self.height_bias
        if abs(self.roll) > 0.25 or abs(self.pitch) > 0.25:
            return self.height_bias
        vertical = self.down_dist * math.cos(self.roll) * math.cos(self.pitch)
        raw = max(-C.HEIGHT_TRIM_MAX_M, min(C.HEIGHT_TRIM_MAX_M, -self.down - vertical))
        step = (raw - self.height_bias) * (1.0 - math.exp(-dt / C.HEIGHT_TRIM_TAU_S))
        limit = C.HEIGHT_TRIM_SLEW_MS * dt
        self.height_bias += max(-limit, min(limit, step))
        return self.height_bias

    def send_position(self, north, east, altitude, trim=True):
        """Tell GUIDED mode: 'fly to this point' (metres from EKF origin).
        If hold_yaw is set the nose is kept on that heading; otherwise ArduPilot
        decides (by default it turns to face each waypoint, which makes the nose -
        and the camera - swing around during a scan).
        With C.HEIGHT_TRIM the height is corrected so the DISTANCE SENSOR reads
        `altitude` (the flight controller's own height drifts by up to ~0.9 m)."""
        if trim and C.HEIGHT_TRIM and altitude > 0.5:
            altitude += self.update_height_bias()
        if self.hold_yaw is None:
            mask, yaw = POSITION_ONLY_MASK, 0.0
        else:
            mask, yaw = POSITION_YAW_MASK, self.hold_yaw
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
            north, east, -altitude,
            0, 0, 0, 0, 0, 0, yaw, 0)

    def hold_here(self):
        """Stop and hover where we are right now."""
        self.send_position(self.north, self.east, -self.down, trim=False)

    def force_disarm(self, tries=20, wait_s=0.15):
        """EMERGENCY: stop the motors NOW, even in flight (the drone will fall).
        ArduPilot's 'force disarm' (magic number 21196) works whatever the mode.
        Sent repeatedly until the heartbeat says disarmed."""
        for _ in range(tries):
            self.m.mav.command_long_send(
                self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                0, 21196, 0, 0, 0, 0, 0)
            time.sleep(wait_s)
            if not self.armed:
                return True
        return not self.armed

    def land(self):
        print("[drone] LANDING")
        try:
            self.set_mode("LAND")
        except RuntimeError:
            pass

    def wait_disarmed(self, timeout=60):
        t0 = time.time()
        while time.time() - t0 < timeout and self.armed:
            time.sleep(0.5)
        print("[drone] disarmed")
