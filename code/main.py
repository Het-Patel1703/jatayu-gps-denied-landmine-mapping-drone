"""
main.py  -  the MISSION: the "brain" that decides what to do next.

It is a STATE MACHINE (like a washing machine: FILL -> WASH -> RINSE -> SPIN).
   WAIT -> TAKEOFF -> SCAN -> PLAN -> GUIDE -> LAND
and from ANY state, if something goes wrong -> LAND (failsafe).

Run it:
  Simulator : python3 main.py --sim                 (SITL must be running)
  Real drone: sudo python3 main.py                  (props ON only when ready!)
              (or ./run.sh, which also makes pip-installed libraries visible to sudo)
Smaller tests (do them in this order!):
  --task hover       take off, hover 20 s, land       (Stability marks)
  --task square      fly a 4 m square, land
  --task obstacles   fly config.OBSTACLE_COURSE, routed around the KNOWN obstacles
  --task full        the whole PoC mission (default)

Obstacles (no forward sensor on this drone): tell it where the poles are,
  either in config.KNOWN_OBSTACLES or on the command line:
  python3 main.py --task obstacles --obstacle 12,1.5 --obstacle 25,-2
"""
import argparse
import csv
import glob
import math
import os
import signal
import threading
import time

import cv2
import numpy as np

import config as C
import geometry as G
import pi_status
from drone import Drone
from human import wait_for_start_button
from leds import Leds
from map_plot import save_map
from mine_map import MineMap
from planner import plan_safe_path, route_around
from rf_kill import RfKillReceiver
from status_led import StatusMonitor
from vision import MineDetector
from visual_odometry import VisualOdometry


class Abort(Exception):
    """Raised when we must stop the mission and land."""


class PilotTookOver(Exception):
    """The safety pilot changed mode or hit the kill switch: hands off!"""


def parse_xy(text):
    x, y = text.split(",")
    return float(x), float(y)


class Mission:
    def __init__(self, args):
        self.args = args
        self.t_start = None
        self.ff = None                         # FieldFrame, set at takeoff
        self.mines = MineMap()
        self.trail = []                        # flight path for the map
        self.scanning = False
        self.vt = None                         # vision thread
        self.vision_failed = None              # text if the vision thread crashed
        self.last_frame_t = time.time()
        self.pi_power_bad = False
        self.killed = False                    # radio kill switch pressed
        self.rf = None
        self.status = None                     # StatusMonitor (LED colours before arming)
        self.result = None                     # 'complete' / 'abort: ...' (read by the tests)
        # coverage map: how many pictures saw each 0.25 m cell COMPLETELY (rows = y, cols = x)
        self.cov = np.zeros((int(round(2 * C.FIELD_HALF_WIDTH / C.GRID_RES)),
                             int(round(C.FIELD_LENGTH / C.GRID_RES))), np.uint8)
        self._health_running = False
        self.speed = C.SCAN_SPEED_CMS / 100.0   # m/s for GUIDED moves
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.log_dir = os.path.join("logs", f"run_{stamp}")
        os.makedirs(os.path.join(self.log_dir, "frames"), exist_ok=True)
        self.det_file = open(os.path.join(self.log_dir, "detections.csv"), "w", newline="")
        self.det_csv = csv.writer(self.det_file)
        self.det_csv.writerow(["time", "x", "y", "colour", "u", "v", "height"])

        self.leds = Leds()
        self.drone = Drone(C.SIM_CONNECTION if args.sim else C.FC_CONNECTION,
                           C.FC_BAUD)

        # Camera + forward lidar: real ones, or simulated ones
        self.sim_lidar = None
        sim_poles = []
        if args.sim:
            from sim_world import make_world, SimFrontLidar
            from vision import SimCamera
            true_mines, poles = make_world(seed=args.seed)
            self.true_mines, self.true_poles = true_mines, poles
            sim_poles = poles
            self.camera = SimCamera(true_mines, lambda: self.ff)
            self.sim_lidar = SimFrontLidar(poles, lambda: self.ff)
        elif args.video:
            from vision import VideoCamera
            self.camera = VideoCamera(args.video)
        else:
            from vision import PiCamera
            self.camera = PiCamera()
        self.detector = MineDetector()

        # Known obstacles (poles / trees): config + command line. In the simulator,
        # if you gave none, the simulated poles are treated as "known" so the
        # routing can be tested.
        self.known_obstacles = [tuple(o) for o in C.KNOWN_OBSTACLES]
        self.known_obstacles += [parse_xy(t) for t in (args.obstacle or [])]
        if args.sim and not self.known_obstacles and not C.USE_FRONT_LIDAR:
            self.known_obstacles = list(sim_poles)
            print("[mission] simulator: treating the simulated poles as KNOWN obstacles")
        for (ox, oy) in self.known_obstacles:
            self.mines.add_obstacle(ox, oy)
        if self.known_obstacles:
            print(f"[mission] known obstacles (x, y): {self.known_obstacles}")
        elif not C.USE_FRONT_LIDAR:
            print("[mission] WARNING: no obstacle sensor and NO known obstacles -> "
                  "the drone will fly straight through any pole! "
                  "(config.KNOWN_OBSTACLES or --obstacle x,y)")

    # ------------------------------------------------------------------
    # Safety checks, called many times per second during flight
    # ------------------------------------------------------------------
    def start_rf_kill(self):
        """Listen for the ground-station emergency button (433 MHz)."""
        if self.args.sim or self.args.video or not C.RF_KILL_ENABLED:
            return
        try:
            self.rf = RfKillReceiver(self.on_kill, C.RF_KEY)
            self.rf.start(C.RF_KILL_PIN)
        except Exception as e:
            self.rf = None
            msg = f"radio kill switch NOT running ({e.__class__.__name__}: {e})"
            if C.RF_KILL_REQUIRED:
                raise RuntimeError(msg)
            print(f"[mission] WARNING: {msg}")

    def on_kill(self, source="RADIO KILL SWITCH"):
        """Called from the radio thread the moment a valid KILL frame arrives (or from the Enter key
        on the SSH terminal: tools/enter_disarm.py sends SIGUSR1 to this program)."""
        if self.killed:
            return
        self.killed = True
        print(f"[mission] !!! {source} - disarming the motors !!!")
        threading.Thread(target=self.drone.force_disarm, daemon=True).start()

    def check_safety(self):
        d = self.drone
        if self.killed:
            raise PilotTookOver("RADIO KILL SWITCH pressed - motors disarmed")
        # Pilot takeover is checked FIRST: an Abort sends LAND, which must never
        # overwrite a mode the pilot has just chosen.
        if self.t_start and not d.armed:
            raise PilotTookOver("drone disarmed (kill switch?)")
        if self.t_start and d.mode not in ("GUIDED",):
            raise PilotTookOver(f"mode changed to {d.mode} by the pilot")
        if self.t_start and time.time() - self.t_start > C.MISSION_TIMEOUT_S:
            raise Abort("mission timeout")
        limit = 0 if self.args.sim else C.BATTERY_LAND_VOLTS   # SITL battery is 3S
        if d.battery_v is not None and 5 < d.battery_v < limit:
            raise Abort(f"battery low {d.battery_v:.1f} V")
        if self.t_start and d.last_pos_time and \
                time.time() - d.last_pos_time > C.POSITION_STALE_S:
            raise Abort(f"no position data from the flight controller for "
                        f"{C.POSITION_STALE_S:.0f} s (cable? EKF lost?)")
        if self.pi_power_bad:
            raise Abort("Raspberry Pi under-voltage (check the buck converter / battery sag)")
        if self.scanning:
            if self.vision_failed:
                raise Abort(f"vision crashed: {self.vision_failed}")
            if not self.args.video and time.time() - self.last_frame_t > 3.0:
                raise Abort("no camera pictures for 3 s")

    def front_distance(self):
        if not C.USE_FRONT_LIDAR:
            return None
        if self.sim_lidar is not None:
            return self.sim_lidar.distance(self.drone)
        return self.drone.front_obstacle()

    def field_pos(self):
        return self.ff.to_field(self.drone.north, self.drone.east)

    # ------------------------------------------------------------------
    # Flying: go_to() = route around KNOWN obstacles, fly_to() = one straight leg
    # ------------------------------------------------------------------
    def go_to(self, x, y, alt, avoid=True):
        """Fly to field point (x, y), detouring around the known poles/trees."""
        pts = [(x, y)]
        if avoid and self.known_obstacles:
            pts = route_around(self.field_pos(), (x, y), self.known_obstacles)
            if len(pts) > 1 or pts[0] != (x, y):
                print("[mission]   detour around known obstacle: via "
                      + " -> ".join(f"({a:.1f}, {b:.1f})" for a, b in pts))
        for (wx, wy) in pts:
            self.fly_to(wx, wy, alt, avoid=avoid)

    def fly_to(self, x, y, alt, avoid=True, depth=0):
        n, e = self.ff.to_ned(x, y)
        self.drone.send_position(n, e, alt)
        self.drone.set_speed(self.speed)        # must come AFTER the position
        t0, last_send = time.time(), time.time()
        while True:
            self.check_safety()
            dist = self.drone.distance_to(n, e)
            alt_err = abs(-self.drone.down - alt)
            if dist < C.WAYPOINT_TOLERANCE and alt_err < 0.4:
                fx, fy = self.field_pos()
                print(f"[mission]   reached ({fx:.1f}, {fy:.1f}) "
                      f"in {time.time() - t0:.0f} s")
                return
            if time.time() - t0 > C.LEG_TIMEOUT_S:
                if dist < C.LEG_ACCEPT_RADIUS and alt_err < 0.8:
                    print(f"[mission]   leg timeout, but only {dist:.1f} m away - carrying on")
                    return
                raise Abort("leg timeout - drone not reaching waypoint")
            front = self.front_distance()          # None unless a forward sensor is fitted
            if (avoid and depth == 0 and front is not None
                    and front < C.OBSTACLE_STOP_DIST and dist > front):
                self.detour(x, y, alt, front)
                self.drone.send_position(n, e, alt)
            if time.time() - last_send > 1.0:          # repeat the order
                self.drone.send_position(n, e, alt)
                self.drone.set_speed(self.speed)
                last_send = time.time()
            time.sleep(0.1)

    def detour(self, tx, ty, alt, front):
        """(Only with a forward sensor.) Pole ahead! Stop, side-step, pass it,
        come back to the line."""
        self.drone.hold_here()
        self.leds.set("purple")
        x, y = self.field_pos()
        yaw_f = self.drone.yaw - self.ff.yaw0             # heading in field frame
        px, py = x + front * math.cos(yaw_f), y + front * math.sin(yaw_f)
        self.mines.add_obstacle(px, py)
        print(f"[mission] OBSTACLE at field ({px:.1f}, {py:.1f}) - detouring")
        time.sleep(1.0)                                   # let it stop

        L = math.hypot(tx - x, ty - y) or 1.0
        dx, dy = (tx - x) / L, (ty - y) / L               # direction of the leg
        sides = [(-dy, dx), (dy, -dx)]
        # choose the side that stays inside the field, prefer the centre
        def score(s):
            ny = y + C.DETOUR_SIDESTEP * s[1]
            return abs(ny) if abs(ny) < C.FIELD_HALF_WIDTH - 0.4 else 99
        sx, sy = min(sides, key=score)
        a = (x + C.DETOUR_SIDESTEP * sx, y + C.DETOUR_SIDESTEP * sy)
        fwd = min(front + C.DETOUR_FORWARD - 1.5, L)
        b = (a[0] + fwd * dx, a[1] + fwd * dy)
        c = (b[0] - C.DETOUR_SIDESTEP * sx, b[1] - C.DETOUR_SIDESTEP * sy)
        for wp in (a, b, c):
            self.fly_to(wp[0], wp[1], alt, avoid=True, depth=1)
        self.leds.set("green" if self.scanning else "green_chase")

    # ------------------------------------------------------------------
    # Vision thread: runs in parallel while the drone flies
    # ------------------------------------------------------------------
    def vision_loop(self):
        try:
            self._vision_loop()
        except Exception as e:                    # never die silently: the mission aborts
            self.vision_failed = f"{e.__class__.__name__}: {e}"
            print(f"[vision] CRASHED: {self.vision_failed}")

    def _vision_loop(self):
        last_save = 0.0
        while self.scanning:
            frame = self.camera.read(self.drone)
            if frame is None:
                time.sleep(0.05)
                continue
            self.last_frame_t = time.time()
            d = self.drone
            h, n, e, yaw = d.height(), d.north, d.east, d.yaw
            roll, pitch = d.roll, d.pitch
            if abs(roll) > C.MAX_TILT_RAD or abs(pitch) > C.MAX_TILT_RAD:
                continue                                    # too tilted: skip this picture
            dets = self.detector.detect(frame, h)
            self.mark_coverage(h, n, e, yaw, roll, pitch)
            for det in dets:
                fwd, right = G.pixel_to_body(det["u"], det["v"], h, roll, pitch)
                mn, me = G.body_to_ned(fwd, right, n, e, yaw)
                x, y = self.ff.to_field(mn, me)
                if not (0 <= x <= C.FIELD_LENGTH and abs(y) <= C.FIELD_HALF_WIDTH + 0.5):
                    continue
                self.det_csv.writerow([f"{time.time():.2f}", f"{x:.2f}", f"{y:.2f}",
                                       det["colour"], int(det["u"]), int(det["v"]),
                                       f"{h:.2f}"])
                if self.mines.add_sighting(x, y, det["colour"]):
                    print(f"[vision] MINE #{len(self.mines.confirmed())} "
                          f"{det['colour']} at ({x:.1f}, {y:.1f})")
                    self.leds.flash_red()
            if time.time() - last_save > C.SAVE_DEBUG_FRAME_EVERY_S:
                last_save = time.time()
                cv2.imwrite(os.path.join(self.log_dir, "frames",
                                         f"{int(last_save*10)}.jpg"),
                            MineDetector.draw(frame, dets))

    # ------------------------------------------------------------------
    # Coverage: did we really SEE every square metre of the minefield?
    # ------------------------------------------------------------------
    def mark_coverage(self, h, n, e, yaw, roll, pitch):
        """Remember the ground patch this picture covered COMPLETELY: a mine whose
        centre is inside this patch cannot be cut off by the picture edge."""
        if h < 1.0:
            return
        r = C.MINE_RADIUS_MAX * C.CAM_FX / h + 4          # pixels
        corners = [(r, r), (C.CAM_WIDTH - r, r), (C.CAM_WIDTH - r, C.CAM_HEIGHT - r),
                   (r, C.CAM_HEIGHT - r)]
        poly = []
        for (u, v) in corners:
            fwd, right = G.pixel_to_body(u, v, h, roll, pitch)
            mn, me = G.body_to_ned(fwd, right, n, e, yaw)
            x, y = self.ff.to_field(mn, me)
            poly.append((x / C.GRID_RES, (y + C.FIELD_HALF_WIDTH) / C.GRID_RES))
        mask = np.zeros_like(self.cov)
        cv2.fillPoly(mask, [np.round(np.array(poly)).astype(np.int32)], 1)
        self.cov = cv2.add(self.cov, mask)               # saturating add

    def coverage_holes(self):
        """Unseen patches of the minefield: list of dict(x0, x1, y0, y1, cells)."""
        zone = np.zeros(self.cov.shape, bool)
        zone[:, int(C.MINE_ZONE_START / C.GRID_RES):int(C.MINE_ZONE_END / C.GRID_RES)] = True
        holes = ((self.cov < C.COVER_MIN_FRAMES) & zone).astype(np.uint8)
        holes = cv2.morphologyEx(holes, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        count, _, stats, _ = cv2.connectedComponentsWithStats(holes, connectivity=8)
        out = []
        res = C.GRID_RES
        for k in range(1, count):
            x, y, w, hh, area = (int(v) for v in stats[k])
            if area >= C.COVER_MIN_CELLS:
                out.append(dict(x0=x * res, x1=(x + w) * res,
                                y0=y * res - C.FIELD_HALF_WIDTH,
                                y1=(y + hh) * res - C.FIELD_HALF_WIDTH, cells=area))
        return out

    def patch_holes(self):
        """After the lanes: fly extra passes over anything not seen properly."""
        t0 = time.time()
        strip = C.CAM_WIDTH / C.CAM_FX * C.SCAN_ALTITUDE - 2 * (C.MINE_RADIUS_MAX + 0.3)
        for rnd in range(C.COVER_PATCH_ROUNDS):
            holes = self.coverage_holes()
            if not holes:
                print("[mission] coverage check: every part of the minefield was seen")
                return
            print(f"[mission] coverage check: {len(holes)} unseen patch(es), "
                  f"{sum(h['cells'] for h in holes) * C.GRID_RES ** 2:.1f} m2 - flying extra passes")
            passes = []
            for h in sorted(holes, key=lambda h: -h["cells"]):
                k = max(1, math.ceil((h["y1"] - h["y0"]) / strip))
                for s in range(k):
                    yc = h["y0"] + (s + 0.5) * (h["y1"] - h["y0"]) / k
                    yc = max(-C.FIELD_HALF_WIDTH + 0.3, min(C.FIELD_HALF_WIDTH - 0.3, yc))
                    passes.append((max(C.SCAN_X_START, h["x0"] - 0.3),
                                   min(C.SCAN_X_END, h["x1"] + 0.3), yc))
            passes = passes[:C.COVER_MAX_PASSES]
            while passes:
                if time.time() - t0 > C.COVER_MAX_SECONDS:
                    print("[mission] coverage: time budget used up - continuing")
                    return
                cx, cy = self.field_pos()
                # nearest pass first, entering at its nearer end
                best = min(passes, key=lambda p: min(math.hypot(cx - p[0], cy - p[2]),
                                                     math.hypot(cx - p[1], cy - p[2])))
                passes.remove(best)
                xa, xb, yc = best
                if math.hypot(cx - xb, cy - yc) < math.hypot(cx - xa, cy - yc):
                    xa, xb = xb, xa
                print(f"[mission]   extra pass: x {xa:.1f} -> {xb:.1f} at y={yc:.1f}")
                self.go_to(xa, yc, C.SCAN_ALTITUDE)
                self.go_to(xb, yc, C.SCAN_ALTITUDE)
        left = self.coverage_holes()
        if left:
            print(f"[mission] WARNING: {len(left)} patch(es) still not fully seen "
                  f"({sum(h['cells'] for h in left) * C.GRID_RES ** 2:.1f} m2)")

    def save_coverage_picture(self):
        heat = cv2.applyColorMap(np.minimum(self.cov, 20).astype(np.uint8) * 12, cv2.COLORMAP_VIRIDIS)
        heat = cv2.resize(heat, None, fx=5, fy=5, interpolation=cv2.INTER_NEAREST)
        cv2.putText(heat, "scan coverage (dark = unseen)  x ->", (6, 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.imwrite(os.path.join(self.log_dir, "coverage.png"), heat)

    def trail_loop(self):
        while self.ff is not None and self.drone.armed:
            self.trail.append(self.field_pos())
            time.sleep(0.5)

    def health_loop(self):
        """Every 2 s: log Pi power/temperature/battery to pi_health.csv, and flag
        a lasting under-voltage (the Pi is about to reset -> land while we still can)."""
        path = os.path.join(self.log_dir, "pi_health.csv")
        bad_since = None
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "throttled", "undervolt_now", "cpu_temp_c", "battery_v"])
            t0 = time.time()
            while self._health_running:
                thr = pi_status.get_throttled()
                uv = pi_status.undervoltage_now(thr)
                w.writerow([f"{time.time() - t0:.1f}", "" if thr is None else hex(thr),
                            int(uv), pi_status.cpu_temp(), self.drone.battery_v])
                f.flush()
                if uv:
                    bad_since = bad_since or time.time()
                    if C.PI_UNDERVOLT_ABORT and time.time() - bad_since >= C.PI_UNDERVOLT_SECONDS:
                        self.pi_power_bad = True
                else:
                    bad_since = None
                time.sleep(2.0)

    # ------------------------------------------------------------------
    # The mission steps
    # ------------------------------------------------------------------
    def prepare(self):
        d = self.drone
        d.start()
        self.start_rf_kill()
        d.set_ekf_origin(C.EKF_ORIGIN_LAT, C.EKF_ORIGIN_LON, C.EKF_ORIGIN_ALT)
        if not d.wait_position_ok():
            raise RuntimeError("the flight controller has no position estimate - "
                               "optical flow / rangefinder / compass not working? "
                               "(run tools/preflight_check.py)")
        thr = pi_status.get_throttled()
        if thr is not None:
            if thr & 0x7:                                   # right-now bits
                raise RuntimeError("Raspberry Pi power problem right now: "
                                   + "; ".join(pi_status.describe(thr)))
            if thr:
                print("[mission] WARNING Pi power history: " + "; ".join(pi_status.describe(thr))
                      + "  (reboot the Pi to clear; check the buck converter)")
        if not self.args.sim and d.battery_v is None:
            print("[mission] WARNING: no battery voltage from the FC (BATT_MONITOR?) - "
                  "the low-battery landing is DISABLED. Set FC battery failsafe!")
        self.status = StatusMonitor(self.drone, self.leds).start()   # red blink / yellow / white

    def wait_for_human(self):
        if getattr(self.args, "auto", False):         # started by the voice launcher: already confirmed
            print("[human] started by voice command")
        elif getattr(self.args, "keyboard", False):     # bench / test flights with no button
            input("[human] press Enter to start (Ctrl+C to cancel) ... ")
        elif self.args.gesture:
            from gestures import wait_for_open_palm
            wait_for_open_palm()
        else:
            wait_for_start_button(C.BUTTON_PIN)
        if self.status is not None:
            self.status.stop()
            time.sleep(0.5)
        self.leds.set("amber_blink")
        print(f"[mission] STEP BACK! takeoff in {C.START_COUNTDOWN_S} s")
        time.sleep(C.START_COUNTDOWN_S)

    def takeoff(self, alt):
        d = self.drone
        if self.killed:
            raise PilotTookOver("RADIO KILL SWITCH pressed before take-off")
        if self.rf is not None and C.RF_KILL_REQUIRED:
            age = self.rf.alive_age()
            if age is None or age > C.RF_LINK_MAX_AGE_S:
                raise Abort("no signal from the ground-station kill switch - is it switched on and in range?")
        # Remember where 'field (0,0)' is and which way the field points
        self.ff = G.FieldFrame(d.north, d.east, d.yaw)
        if C.HOLD_FIELD_YAW:
            d.hold_yaw = d.yaw                      # keep the nose down the field all flight
        if hasattr(self.camera, "start_recording"):     # real camera: keep the footage
            try:
                self.camera.start_recording(os.path.join(self.log_dir, "video.mp4"))
                print("[mission] camera is recording")
            except Exception as e:                      # no video must never stop a flight
                print(f"[mission] WARNING: video not recording ({e})")
        d.set_param("WPNAV_SPEED", C.SCAN_SPEED_CMS)
        d.set_mode("GUIDED")
        d.arm()
        self.leds.set("green")                    # armed: full green
        self.t_start = time.time()
        threading.Thread(target=self.trail_loop, daemon=True).start()
        self._health_running = True
        threading.Thread(target=self.health_loop, daemon=True).start()
        d.takeoff(alt, check=self.check_safety)     # pilot can take over during the climb
        # Log 46: the climb overshot to 3.1 m (asked 2 m). Take over from the flight controller's own
        # climb at once and hold the height with the distance-sensor correction instead of waiting.
        t_hold = time.time()
        while time.time() - t_hold < C.TAKEOFF_HOLD_S:
            self.check_safety()
            d.send_position(d.north, d.east, alt)
            time.sleep(0.2)

    def scan(self):
        self.leds.set("green")                    # flying: full green
        self.scanning = True
        self.last_frame_t = time.time()
        self.vt = threading.Thread(target=self.vision_loop, daemon=True)
        self.vt.start()
        for k, lane_y in enumerate(C.SCAN_LANES_Y):
            xs = (C.SCAN_X_START, C.SCAN_X_END) if k % 2 == 0 else \
                 (C.SCAN_X_END, C.SCAN_X_START)
            print(f"[mission] scan lane {k+1}/{len(C.SCAN_LANES_Y)} at y={lane_y}")
            self.go_to(xs[0], lane_y, C.SCAN_ALTITUDE)
            self.go_to(xs[1], lane_y, C.SCAN_ALTITUDE)
        self.patch_holes()                       # make sure nothing was missed
        self.scanning = False
        self.vt.join(timeout=2)
        self.save_coverage_picture()
        print(f"[mission] scan done: {len(self.mines.confirmed())} mines confirmed "
              f"(+{len(self.mines.planning_mines()) - len(self.mines.confirmed())} probable)")

    def small_scan(self, alt, length, width):
        """Camera test on a small rectangle: forward, right, back, left."""
        corners = [(length, 0.0), (length, width), (0.0, width), (0.0, 0.0)]
        self.route(alt, [(x, y, f"corner_{c}") for (x, y), c in zip(corners, "ABCD")],
                   "Small scan test")

    def zigzag(self, alt, length, width, lanes=None):
        """Lanes like the final mission: forward, step right, back, step right, forward.
        Lands at the far right corner, where the last lane ends."""
        if lanes is None:                       # lanes ZIGZAG_LANE_SPACING_M apart: 2 m wide = 3 lanes
            lanes = max(2, int(round(width / C.ZIGZAG_LANE_SPACING_M)) + 1)
        points = []
        for i in range(lanes):
            y = width * i / (lanes - 1)
            start, end = (0.0, length) if i % 2 == 0 else (length, 0.0)
            if i:
                points.append((start, y, f"lane{i + 1}_start"))
            points.append((end, y, f"lane{i + 1}_end"))
        self.route(alt, points, "Zigzag test")

    def route(self, alt, points, title):
        """Fly to each (x, y, name). At every point the drone stops, turns its nose to
        the next leg and flies it forwards. Saves video, pictures, marks and a map."""
        self.takeoff(alt)
        self.speed = 0.4
        self.leds.set("green")                    # flying: full green
        self.scanning = True
        self.last_frame_t = time.time()
        self.vt = threading.Thread(target=self.vision_loop, daemon=True)
        self.vt.start()
        here = (0.0, 0.0)
        self.marks = []
        self.settle(*here, alt)
        self.odo = VisualOdometry()
        self.odo_track = []
        self.odo_on = True
        self.odo_thread = threading.Thread(target=self.odo_loop, daemon=True)
        self.odo_thread.start()
        time.sleep(0.3)
        self.mark("start")
        for x, y, name in points:
            self.turn_to(self.ff.yaw0 + math.atan2(y - here[1], x - here[0]), here, alt)
            self.go_to(x, y, alt)
            self.settle(x, y, alt)
            px, py = self.field_pos()
            print(f"[mission]   corner ({x:.1f}, {y:.1f}): stopped at ({px:.2f}, {py:.2f})")
            self.mark(name)
            here = (x, y)
        self.turn_to(self.ff.yaw0, here, alt)           # finish facing the way it started
        self.scanning = False
        self.vt.join(timeout=2)
        self.mines.consolidate()
        found = self.mines.planning_mines()
        self.mines.save_csv(os.path.join(self.log_dir, "mines.csv"))
        save_map(os.path.join(self.log_dir, "map.png"), self.mines.confirmed(),
                 self.mines.obstacles, None, self.trail, title=title)
        print(f"[mission] route done: {len(found)} coloured object(s) seen at least twice: "
              + ", ".join(f"{m['colour']} ({m['x']:.1f}, {m['y']:.1f})" for m in found))

    def mark(self, name, frame=None):
        """Remember this spot: a photo (yellow cross = straight below the drone),
        its field coordinates in marks.csv and a drawing of all marks so far.
        A problem here is reported but never stops the flight."""
        try:
            d = self.drone
            x, y = self.field_pos()
            h = d.height()
            lp = getattr(self, "land_pos", None) if name == "landing" else None
            if lp is not None:                      # use the last position BEFORE disarm
                x, y = self.ff.to_field(lp[0], lp[1])
                h = lp[2]
            if frame is None:
                frame = self.camera.read(d)
            odo = getattr(self, "odo", None)
            if lp is not None and lp[3] is not None:
                camera, fused = self.ff.to_field(*lp[3][0]), self.ff.to_field(*lp[3][1])
            elif odo is not None and odo.fused is not None:
                camera, fused = self.ff.to_field(*odo.cam), self.ff.to_field(*odo.fused)
            else:
                camera = fused = (x, y)
            self.marks.append((name, x, y, h, *camera, *fused))
            folder = os.path.join(self.log_dir, "marks")
            os.makedirs(folder, exist_ok=True)
            if frame is not None:
                pic = frame.copy()
                fwd = -1 if C.CAM_FLIP_FORWARD else 1
                right = -1 if C.CAM_FLIP_RIGHT else 1
                u = int(C.CAM_WIDTH / 2 + right * C.CAM_FX * math.tan(d.roll))
                v = int(C.CAM_HEIGHT / 2 + fwd * C.CAM_FY * math.tan(d.pitch) / math.cos(d.roll))
                cv2.drawMarker(pic, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 50, 3)
                cv2.putText(pic, f"{name}: fwd {x:.2f} right {y:.2f} height {h:.2f} m", (8, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                cv2.imwrite(os.path.join(folder, f"{len(self.marks)}_{name}.jpg"), pic)
            with open(os.path.join(self.log_dir, "marks.csv"), "w") as f:
                f.write("name,forward_m,right_m,height_m,camera_forward_m,camera_right_m,"
                        "fused_forward_m,fused_right_m\n"
                        + "".join(m[0] + "," + ",".join(f"{v:.2f}" for v in m[1:]) + "\n"
                                  for m in self.marks))
            self._draw_marks()
            print(f"[mission]   marked {name}: controller ({x:.2f}, {y:.2f}), camera "
                  f"({camera[0]:.2f}, {camera[1]:.2f}), blended ({fused[0]:.2f}, {fused[1]:.2f}), "
                  f"height {h:.2f} m")
        except Exception as e:
            print(f"[mission] WARNING: could not mark {name} ({e})")

    def _draw_marks(self):
        track = list(getattr(self, "odo_track", []))      # (cam x, cam y, fused x, fused y)
        cam = [(t[0], t[1]) for t in track]
        fused = [(t[2], t[3]) for t in track]
        pts = ([(m[1], m[2]) for m in self.marks] + [(m[6], m[7]) for m in self.marks]
               + list(self.trail) + cam + fused + [(0.0, 0.0)])
        lo_x, hi_x = min(p[0] for p in pts) - 0.5, max(p[0] for p in pts) + 0.5
        lo_y, hi_y = min(p[1] for p in pts) - 0.5, max(p[1] for p in pts) + 0.5
        k = 700 / max(hi_x - lo_x, hi_y - lo_y)

        def px(x, y):                                   # forward = up, right = right
            return int((y - lo_y) * k), int((hi_x - x) * k)

        img = np.full((int((hi_x - lo_x) * k), int((hi_y - lo_y) * k) + 170, 3), 255, np.uint8)
        lines = [(list(self.trail), (200, 120, 0), "controller"), (cam, (0, 150, 255), "camera"),
                 (fused, (0, 150, 0), "blended")]
        for k_line, (line, colour, label) in enumerate(lines):
            if len(line) > 1:
                cv2.polylines(img, [np.array([px(*p) for p in line], np.int32)], False, colour, 2)
            cv2.putText(img, label, (10, 20 + 20 * k_line), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 2)
        for i, m in enumerate(self.marks):
            name, x, y = m[0], m[6], m[7]                 # dots are the blended positions
            u, v = px(x, y)
            cv2.circle(img, (u, v), 7, (0, 0, 255), -1)
            cv2.putText(img, f"{i + 1} {name} ({x:.2f}, {y:.2f})", (u + 9, v - 8 + 20 * (name == "landing")),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        cv2.imwrite(os.path.join(self.log_dir, "marks_map.png"), img)

    def odo_loop(self):
        """Follow the ground in the camera picture, from the start point until disarm."""
        try:
            while self.odo_on:
                t0 = time.time()
                frame = self.camera.read(self.drone)
                d = self.drone
                if frame is not None:
                    self.odo.update(frame, time.time(), d.height(), d.roll, d.pitch,
                                    d.yaw, d.north, d.east)
                    self.odo_track.append((*self.ff.to_field(*self.odo.cam),
                                           *self.ff.to_field(*self.odo.fused)))
                time.sleep(max(0.0, 0.08 - (time.time() - t0)))
        except Exception as e:                  # mapping only: never affects the flight
            print(f"[mission] WARNING: camera tracking stopped ({e})")

    def stop_odometry(self):
        if not getattr(self, "odo_on", False):
            return
        self.odo_on = False
        self.odo_thread.join(timeout=2)
        with open(os.path.join(self.log_dir, "camera_track.csv"), "w") as f:
            f.write("camera_forward_m,camera_right_m,fused_forward_m,fused_right_m\n"
                    + "".join(",".join(f"{v:.2f}" for v in t) + "\n" for t in self.odo_track))
        print(f"[mission] camera tracking used {self.odo.used} of {self.odo.steps} picture steps")

    def settle(self, x, y, alt, tolerance=0.15, still_s=1.0, timeout=8.0):
        """Wait until the drone has really stopped on field point (x, y)."""
        n, e = self.ff.to_ned(x, y)
        t0, since = time.time(), None
        while time.time() - t0 < timeout:
            self.check_safety()
            self.drone.send_position(n, e, alt)
            still = (self.drone.distance_to(n, e) < tolerance
                     and math.hypot(self.drone.vn, self.drone.ve) < 0.15)
            since = (since or time.time()) if still else None
            if since and time.time() - since >= still_s:
                return
            time.sleep(0.1)

    def turn_to(self, target, here, alt, rate_deg=30.0, timeout=12.0):
        """Turn the nose slowly to heading `target` (radians) while holding position."""
        d = self.drone
        if d.hold_yaw is None:
            return
        n, e = self.ff.to_ned(*here)

        def wrap(a):
            return (a + math.pi) % (2 * math.pi) - math.pi

        t0 = time.time()
        while time.time() - t0 < timeout:
            self.check_safety()
            left = wrap(target - d.hold_yaw)
            step = math.radians(rate_deg) * 0.1
            d.hold_yaw = wrap(d.hold_yaw + max(-step, min(step, left)))
            d.send_position(n, e, alt)
            if abs(wrap(target - d.hold_yaw)) < 1e-6 and abs(wrap(target - d.yaw)) < math.radians(5):
                return
            time.sleep(0.1)

    def plan(self):
        self.mines.consolidate()                 # join duplicates
        mines = self.mines.confirmed()
        avoid = self.mines.planning_mines()      # confirmed + probable
        possible = [m for m in avoid if m not in mines]
        path, _ = plan_safe_path(avoid, self.mines.obstacles)
        self.mines.save_csv(os.path.join(self.log_dir, "mines.csv"))
        if path is None:
            print("[mission] NO SAFE PATH FOUND - landing")
            save_map(os.path.join(self.log_dir, "map.png"), mines,
                     self.mines.obstacles, None, self.trail, possible=possible)
            raise Abort("no safe path")
        if plan_safe_path.margin_used != C.EXTRA_MARGIN:
            print(f"[mission] WARNING: field is crowded - path planned with reduced "
                  f"safety margin {plan_safe_path.margin_used} m (instead of {C.EXTRA_MARGIN} m)")
        with open(os.path.join(self.log_dir, "safe_path.csv"), "w") as f:
            f.write("x,y\n" + "".join(f"{x:.2f},{y:.2f}\n" for x, y in path))
        save_map(os.path.join(self.log_dir, "map.png"), mines,
                 self.mines.obstacles, path, self.trail, possible=possible)
        print(f"[mission] safe path with {len(path)} waypoints saved")
        return path

    def guide(self, path):
        self.leds.set("green_chase")
        self.speed = C.GUIDE_SPEED_CMS / 100.0
        for i, (x, y) in enumerate(path):
            print(f"[mission] guiding: waypoint {i+1}/{len(path)} ({x:.1f}, {y:.1f})")
            self.go_to(x, y, C.GUIDE_ALTITUDE)
            time.sleep(1.0)            # small pause so the person can catch up

    def delete_old_videos(self):
        """Keep only this run's video, to save space. Runs AFTER the new video is closed,
        and only if it is a real recording (over 5 MB, about 10 s), so a failed start
        never costs the previous footage. Logs, photos and maps are kept."""
        new = os.path.abspath(os.path.join(self.log_dir, "video.mp4"))
        if not C.KEEP_ONLY_LATEST_VIDEO or not os.path.isfile(new) or os.path.getsize(new) < 5_000_000:
            return
        for old in glob.glob(os.path.join(os.path.dirname(self.log_dir), "run_*", "video.mp4")):
            if os.path.abspath(old) != new:
                os.remove(old)
                print(f"[mission] deleted old video {old}")

    def land(self):
        self.leds.set("green")                    # still armed until it touches down
        d = self.drone
        d.land()
        self.land_pos = None
        t0 = time.time()
        while d.armed and time.time() - t0 < 60:
            # Remember the spot while the motors still run: a few seconds after disarm the
            # flight controller restarts its position at (0, 0) (seen in log 46: landing read 0,0).
            odo = getattr(self, "odo", None)
            self.land_pos = (d.north, d.east, d.height(),
                             (odo.cam, odo.fused) if odo is not None and odo.fused is not None else None)
            time.sleep(0.1)
        d.wait_disarmed()
    def emergency_land(self):
        """Land - but only if we ever started the motors."""
        if self.t_start is not None or self.drone.armed:
            self.drone.land()

    # ------------------------------------------------------------------
    def run(self):
        task = self.args.task
        try:
            self.prepare()
            self.wait_for_human()
            if task == "hover":
                alt = getattr(self.args, "alt", 2.0)
                self.takeoff(alt)
                print(f"[mission] hovering 20 s at {alt} m")
                for _ in range(200):
                    self.check_safety()
                    time.sleep(0.1)
            elif task == "scan":                    # small camera test: two short lanes and back
                self.small_scan(getattr(self.args, "alt", 2.0),
                                getattr(self.args, "length", 4.0), getattr(self.args, "width", 2.0))
            elif task == "zigzag":                  # three lanes, like the final mission
                self.zigzag(getattr(self.args, "alt", 2.0),
                            getattr(self.args, "length", 2.0), getattr(self.args, "width", 2.0))
            elif task == "square":
                self.takeoff(2.0)
                for (x, y) in [(4, 0), (4, 4), (0, 4), (0, 0)]:
                    self.go_to(x, y, 2.0)
            elif task == "obstacles":
                self.takeoff(C.OBSTACLE_COURSE_ALT)
                self.leds.set("green")
                for (x, y) in C.OBSTACLE_COURSE:
                    self.go_to(x, y, C.OBSTACLE_COURSE_ALT)
            else:                                   # full mission
                self.takeoff(C.SCAN_ALTITUDE)
                self.scan()
                path = self.plan()
                self.go_to(path[0][0], path[0][1], C.GUIDE_ALTITUDE)
                self.guide(path)
            marking = getattr(self, "marks", None)
            view = self.camera.read(self.drone) if marking else None    # last clear look down
            self.land()
            if self.killed:
                raise PilotTookOver("RADIO KILL SWITCH pressed - motors disarmed")
            if marking:
                self.mark("landing", view)              # position after touchdown
                self.stop_odometry()
                self._draw_marks()
            print("[mission] COMPLETE")
            self.leds.set("rainbow")
            self.result = "complete"
        except PilotTookOver as e:
            # never fight the human: stop sending commands, do nothing else
            print(f"[mission] PILOT TOOK OVER: {e} - code stops here")
            if self.killed:
                self.leds.set("red_blink")
            self.result = f"pilot: {e}"
        except (Abort, RuntimeError) as e:
            print(f"[mission] ABORT: {e}")
            self.leds.set("red_blink")
            self.result = f"abort: {e}"
            self.emergency_land()
        except KeyboardInterrupt:
            print("[mission] Ctrl+C / terminated -> landing")
            self.result = "interrupted"
            self.emergency_land()
        finally:
            self.scanning = False
            self._health_running = False
            if self.vt is not None:
                self.vt.join(timeout=2)
            if self.status is not None:
                self.status.stop()
            self.stop_odometry()                    # before the camera is closed
            if self.rf is not None:
                self.rf.stop()
            if hasattr(getattr(self, "camera", None), "stop_recording"):
                try:
                    self.camera.stop_recording()
                    self.delete_old_videos()
                except Exception as e:
                    print(f"[mission] WARNING: could not close the video ({e})")
            self.det_file.close()
            if self.trail:
                with open(os.path.join(self.log_dir, "flight_trail.csv"), "w") as f:
                    f.write("x,y\n" + "".join(f"{x:.2f},{y:.2f}\n" for x, y in self.trail))
            if self.ff is not None and self.args.task == "full":
                save_map(os.path.join(self.log_dir, "map_final.png"),
                         self.mines.confirmed(), self.mines.obstacles,
                         None, self.trail, title="Final map")
            if self.args.sim:
                save_map(os.path.join(self.log_dir, "map_truth.png"),
                         [dict(x=m[0], y=m[1], colour=m[3]) for m in self.true_mines],
                         self.true_poles, None, None, title="TRUE mines (simulator)")
            time.sleep(1)
            self.leds.close()
            print(f"[mission] logs saved in {self.log_dir}")


_KILL_HOOK = []                                         # [the running Mission's on_kill], set in Mission.run


def _terminate(signum, frame):
    """SSH dropped (SIGHUP) or the service was stopped (SIGTERM): land, don't just vanish."""
    raise KeyboardInterrupt


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--sim", action="store_true", help="use the SITL simulator")
    p.add_argument("--video", help="use a recorded video instead of the camera")
    p.add_argument("--task", default="full",
                   choices=["hover", "scan", "zigzag", "square", "obstacles", "full"])
    p.add_argument("--length", type=float, help="scan/zigzag: metres forward (1 to 10; scan 4, zigzag 2)")
    p.add_argument("--width", type=float, default=2.0, help="scan/zigzag: metres to the right (1 to 10)")
    p.add_argument("--gesture", action="store_true", help="start with open palm")
    p.add_argument("--keyboard", action="store_true", help="start with Enter instead of the button")
    p.add_argument("--auto", action="store_true", help="already confirmed (voice launcher): start after the countdown")
    p.add_argument("--alt", type=float, default=2.0, help="height in metres for --task hover (0.8 to 3)")
    p.add_argument("--seed", type=int, default=7, help="simulator field layout")
    p.add_argument("--obstacle", action="append", metavar="X,Y",
                   help="known pole/tree at field x,y metres (repeat for each); "
                        "adds to config.KNOWN_OBSTACLES")
    if hasattr(signal, "SIGUSR1"):                      # Linux/Pi: tools/enter_disarm.py -> disarm at once
        signal.signal(signal.SIGUSR1, lambda s, f: _KILL_HOOK and _KILL_HOOK[0]())
    signal.signal(signal.SIGTERM, _terminate)
    signal.signal(signal.SIGHUP, _terminate)
    args = p.parse_args()
    if not 0.8 <= args.alt <= 3.0:
        p.error("--alt must be between 0.8 and 3 metres")
    args.length = args.length or (2.0 if args.task == "zigzag" else 4.0)
    if not (1 <= args.length <= C.VOICE_MAX_GRID_M and 1 <= args.width <= C.VOICE_MAX_GRID_M):
        p.error(f"--length and --width must be 1 to {C.VOICE_MAX_GRID_M} metres")
    mission = Mission(args)
    _KILL_HOOK[:] = [lambda: mission.on_kill("KEYBOARD DISARM (Enter on the SSH terminal)")]
    mission.run()
