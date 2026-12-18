"""
config.py  -  EVERY number you may want to change lives here.
Change values here, never deep inside the other files.
"""

# ---------------------------------------------------------------
# 1. CONNECTION TO THE FLIGHT CONTROLLER
# ---------------------------------------------------------------
# Real drone: Raspberry Pi UART (GPIO14/15) wired to a flight-controller UART
FC_CONNECTION = "/dev/serial0"
FC_BAUD = 921600                     # must match SERIALx_BAUD = 921 on the FC
# Simulator (ArduPilot SITL on the same computer): second SITL port
SIM_CONNECTION = "tcp:127.0.0.1:5762"

# A fake "EKF origin" (any lat/lon works, it only gives the EKF a zero point).
# Without GPS, ArduPilot refuses GUIDED position commands until this is set.
EKF_ORIGIN_LAT = 23.2156             # Gandhinagar-ish, does not matter
EKF_ORIGIN_LON = 72.6369
EKF_ORIGIN_ALT = 80.0

# ---------------------------------------------------------------
# 2. THE FIELD  (PoC field = 10 m wide x 40 m long)
# ---------------------------------------------------------------
# "Field frame": x = metres along the field (0 = where the drone sits in the
# start zone), y = metres to the RIGHT of the drone (looking down the field).
# Put the drone in the MIDDLE of the start zone, nose pointing down the field.
FIELD_LENGTH = 40.0
FIELD_HALF_WIDTH = 5.0               # field spans y = -5 .. +5
MINE_ZONE_START = 1.0                # mines are between x = 1 and x = 39
MINE_ZONE_END = 39.0

# ---------------------------------------------------------------
# 3. FLIGHT
# ---------------------------------------------------------------
SCAN_ALTITUDE = 3.5                  # metres above ground while searching
GUIDE_ALTITUDE = 2.0                 # metres while showing the safe path
SCAN_SPEED_CMS = 150                 # 1.5 m/s while scanning (WPNAV_SPEED)
GUIDE_SPEED_CMS = 60                 # 0.6 m/s while guiding the person
SCAN_LANES_Y = [-3.75, -1.25, 1.25, 3.75]   # 4 lanes -> ends back at start
SCAN_X_START = 1.5
SCAN_X_END = 38.5
# Coverage check: after the lanes the code checks every cell of the minefield was seen
# by >= COVER_MIN_FRAMES pictures (a mine there would have been fully in the picture).
# Unseen patches (e.g. where a pole detour pulled the camera away) get extra passes.
COVER_MIN_FRAMES = 4
COVER_MIN_CELLS = 8                  # ignore unseen specks smaller than 8 cells (0.5 m2)
COVER_PATCH_ROUNDS = 2               # check -> fly extra passes -> check again, at most twice
COVER_MAX_PASSES = 5                 # never more than this many extra passes per round
COVER_MAX_SECONDS = 60               # ... or this long in total (battery!)
WAYPOINT_TOLERANCE = 0.35            # metres: "close enough" to a waypoint
LEG_ACCEPT_RADIUS = 1.0              # leg timed out but this close -> carry on
HOLD_FIELD_YAW = True                # keep the nose pointing down the field the whole
                                     # flight (stops ArduPilot yawing toward each
                                     # waypoint, which blurs the camera map)
POSITION_STALE_S = 2.0               # no position data for this long -> land
LEG_TIMEOUT_S = 60                   # give up a single leg after this
MISSION_TIMEOUT_S = 10 * 60          # land no matter what after 10 minutes (the 8x8 zigzag takes about 6 to 7: 80 m at 0.4 m/s + 17 turns)
START_COUNTDOWN_S = 10               # seconds between button press and takeoff

# Task 2 demo ("--task obstacles"): the predefined path the judges give you,
# written as field (x, y) points in metres. Edit on competition day.
OBSTACLE_COURSE = [(10.0, 0.0), (20.0, 0.0), (30.0, 0.0), (38.5, 0.0)]
OBSTACLE_COURSE_ALT = 2.0

# ---------------------------------------------------------------
# 4. BATTERY (4S LiPo)
# ---------------------------------------------------------------
BATTERY_LAND_VOLTS = 14.0            # 3.5 V per cell -> land immediately

# ---------------------------------------------------------------
# 4b. RASPBERRY PI POWER  (Pi is fed from a buck converter off the LiPo)
# ---------------------------------------------------------------
PI_UNDERVOLT_ABORT = True            # land if the Pi reports under-voltage (<4.63 V)
                                     # for PI_UNDERVOLT_SECONDS in a row
PI_UNDERVOLT_SECONDS = 3

# ---------------------------------------------------------------
# 5. OBSTACLE AVOIDANCE  (NO forward sensor on this drone)
# ---------------------------------------------------------------
# We do NOT carry an obstacle sensor (no TF-Luna). So the drone cannot "see"
# a pole. Instead it avoids poles/trees whose position is KNOWN beforehand
# (PoC rule: "navigate a predefined path with 3-5 static obstacles").
#
# On competition day, walk the field, measure each pole/tree from the drone's
# start spot with a tape, and write them here as (x, y) in metres:
#     x = metres down the field from the drone, y = metres to the RIGHT
# or give them on the command line:  python3 main.py --obstacle 12,1.5 --obstacle 25,-2
# Every flight leg (scan lanes, the guided path, the --task obstacles course) is
# then automatically routed around them.  Empty list = no avoidance at all!
KNOWN_OBSTACLES = []                 # e.g. [(12.0, 1.5), (25.0, -2.0), (31.0, 0.5)]
DRONE_OBSTACLE_CLEARANCE = 1.0       # metres the DRONE keeps from a pole centre
OBSTACLE_SAFE_RADIUS = 1.2           # metres the PERSON's path keeps from a pole
                                     # (must be >= DRONE_OBSTACLE_CLEARANCE)

# Optional later upgrade: if you add a cheap forward range sensor (VL53L1X on the
# FC I2C pads, or TF-Luna), set this True. The code then ALSO stops and detours
# around a pole it did not know about. Leave False until the sensor is fitted.
USE_FRONT_LIDAR = False
OBSTACLE_STOP_DIST = 1.5             # metres: closer than this -> stop & detour
DETOUR_SIDESTEP = 1.6                # metres sideways around the pole
DETOUR_FORWARD = 3.0                 # metres forward while side-stepped

# ---------------------------------------------------------------
# 6. CAMERA  (Raspberry Pi Camera V2 = Sony IMX219)
# ---------------------------------------------------------------
CAM_WIDTH = 640
CAM_HEIGHT = 480
CAM_FX = 530.0                       # focal length in pixels (62.2 deg HFOV)
CAM_FY = 530.0
CAM_FPS = 15
# Camera points straight DOWN, top of the picture = the drone's nose (as the user
# set it back on 2026-12-18). NOTE: in the video of flight log 45 the ground moved UP
# the picture while the drone flew forward, which means the top of that picture was
# the TAIL. If map positions come out mirrored, set CAM_FLIP_FORWARD and
# CAM_FLIP_RIGHT to True (video stays as it is), or CAM_ROTATE_180 = True to
# turn the picture itself.
CAM_ROTATE_180 = True
CAM_FLIP_FORWARD = False
CAM_FLIP_RIGHT = False

# Height correction: the flight controller's own height drifted up to ~0.9 m away from
# the distance sensor in flight (log 45: asked 2.0 m, flew ~1.1 m). With this on, every
# position command adds the measured difference (slow, limited), so the DISTANCE SENSOR
# decides the real height. Takes effect from the first command after take-off.
TAKEOFF_HOLD_S = 2.0                 # after the climb: hold the height for this long (was a blind sleep)
HEIGHT_TRIM = True
HEIGHT_TRIM_MAX_M = 1.2              # never correct by more than this
HEIGHT_TRIM_SLEW_MS = 0.3            # correction may change by at most this many m/s
HEIGHT_TRIM_TAU_S = 1.0              # smoothing time
SAVE_DEBUG_FRAME_EVERY_S = 2.0       # save a picture every 2 s for checking
KEEP_ONLY_LATEST_VIDEO = True        # delete older flight videos after a new one is saved

# ---------------------------------------------------------------
# 7. MINE DETECTION
# ---------------------------------------------------------------
# Guideline text says "20-30 cm radius" in one place and "20-30 cm DIAMETER" in the
# size paragraph. We follow the explicit diameter paragraph. If the judges bring
# bigger discs (40-60 cm across), set MINE_RADIUS_MAX = 0.30 and re-test.
MINE_RADIUS_MIN = 0.10               # 20 cm diameter
MINE_RADIUS_MAX = 0.15               # 30 cm diameter
MIN_CIRCULARITY = 0.55               # 1.0 = perfect circle
MIN_SOLIDITY = 0.85
MAX_ELLIPSE_RATIO = 2.5              # long axis / short axis
MERGE_DISTANCE = 0.7                 # detections closer than this = same mine
CONFIRM_COUNT = 3                    # seen this many times -> confirmed mine
MAX_TILT_RAD = 0.17                  # skip pictures taken with the drone tilted more
                                     # than 10 deg (tilt below this is corrected for)

# HSV colour ranges (OpenCV: H 0-179, S 0-255, V 0-255).
# TUNE THESE ON THE REAL FIELD with tools/hsv_tuner.py !
# A colour can have several ranges (red wraps around 0/180).
MINE_COLOURS = {
    "red":    [((0, 110, 70), (9, 255, 255)), ((170, 110, 70), (179, 255, 255))],
    "orange": [((10, 120, 90), (21, 255, 255))],
    "yellow": [((22, 110, 110), (34, 255, 255))],
    "blue":   [((95, 110, 50), (128, 255, 255))],
    "purple": [((129, 70, 50), (169, 255, 255))],
    # "white":  [((0, 0, 200), (179, 40, 255))],   # enable only if needed
}

# ---------------------------------------------------------------
# 8. SAFE PATH PLANNING
# ---------------------------------------------------------------
GRID_RES = 0.25                      # metres per grid cell
MINE_CLEARANCE = 1.0                 # rule: 1 m exclusion zone from mine centre
EXTRA_MARGIN = 0.25                  # extra for map position error (planner retries
                                     # with 0.15 then 0.0 if no path exists)
PLAN_MIN_COUNT = 2                   # plan around mines seen >= 2 times (safer than
                                     # only the "confirmed" >= CONFIRM_COUNT ones)

# ---------------------------------------------------------------
# 9. HARDWARE PINS ON THE RASPBERRY PI (BCM numbering)
# ---------------------------------------------------------------
# ---------------------------------------------------------------
# The Pi stands in for the RC receiver (user choice 2026-12-18)
# ---------------------------------------------------------------
# With no RC receiver the flight controller says "PreArm: RC not found". While the Pi program
# runs, it sends a neutral RC signal (MAVLink RC_CHANNELS_OVERRIDE, 10 Hz), which clears that check.
# THE PRICE: while this is on, the pilot's transmitter cannot override the Pi (a real RC input is
# replaced by these values), so there is NO channel-6 takeover and no manual control.
# If the Pi program stops, the override stops after RC_OVERRIDE_TIME (3 s) and the flight controller's
# own failsafes act (FS_THR / FS_GCS settings). Set False to use a real RC receiver again.
PI_RC_OVERRIDE = True
PI_RC_ROLL_PITCH_YAW_PWM = 1500      # sticks centred
PI_RC_THROTTLE_PWM = 1001            # throttle low; must stay ABOVE FS_THR_VALUE (default 975) or the FC calls it an RC failsafe
PI_RC_MODE_PWM = 1100                # flight-mode switch (channel 5) in position 1 = Stabilize
PI_RC_CH6_PWM = 1000                 # channel 6 low: the "Loiter takeover" switch stays off
BUTTON_PIN = 17                      # button between GPIO17 and GND
# Radio emergency stop (433 MHz receiver DATA -> this pin, through a 1k + 2k divider!)
RF_KILL_ENABLED = False              # OFF (2026-12-18, user choice): the Pi does not use the 433 MHz receiver at all.
                                     # Set True again only after wiring the receiver (deploy/RF_KILL_SWITCH.md).
RF_KILL_PIN = 27                     # BCM 27 = physical pin 13
RF_KEY = 0xA7                        # secret byte: SAME number in the ESP32 sketch
RF_KILL_REQUIRED = False             # True = refuse to take off unless the link is heard
RF_LINK_MAX_AGE_S = 5.0              # ...within this many seconds before take-off
LED_PIN_NAME = "D12"                 # WS2812B data on GPIO12 (physical pin 32; needs sudo).
                                     # GPIO18 is now the microphone clock (I2S).
LED_COUNT = 8                        # the 8 LEDs on top of the drone

# Voice (INMP441 microphone on I2S GPIO18/19/20; see deploy/WIRING.md)
VOICE_WAKE_WORD = "jatayu"
VOICE_WAKE_ALIASES = {"jatayu", "jatayoo", "jataayu", "jatayo", "jatau", "jotayu", "yatayu",
                      "chatayu", "jetayu", "jetayou", "jataayoo", "jatayou", "jatu",
                      # heard on the Pi microphone 2026-12-18 ("the die you", "joe di you"), spaces removed:
                      "dieyou", "diyou", "joediyou", "jodiyou", "dayyou", "thediyou", "jayou",
                      "guyyou", "detailyou", "thedayyou", "theguyyou", "todayyou", "tayou"}
VOICE_WAKE_MATCH = 0.78              # or: at least this similar (0..1) to "jatayu"
# The standard mission = just say "Jatayu ... start" (nothing else needed)
MISSION_LENGTH_M = 8.0              # zigzag grid: metres forward
MISSION_WIDTH_M = 8.0               # zigzag grid: metres to the right (lanes ZIGZAG_LANE_SPACING_M apart)
VOICE_START_NEEDS_CONFIRM = False   # False: "start" goes straight to the 10 s countdown. True: also say "confirm"
VOICE_LISTEN_S = 6.0                 # after the wake word: time to say the command
VOICE_CONFIRM_S = 10.0               # after the command: time to say "confirm"
VOICE_GAIN = 1.0                     # the INMP441 is quiet; raise if "heard:" lines stay empty
VOICE_ALSA_DEVICE = "hw:CARD=sndrpigooglevoi,DEV=0"   # see deploy/WIRING.md
VOICE_CHANNEL = 1                    # 1 = right channel (measured 2026-12-18: the microphone is on the RIGHT, L/R pin not at GND); 0 = left
VOICE_MODEL_PATH = "/home/pi/robofest/models/vosk-model-small-en-us-0.15"
VOICE_MAX_GRID_M = 10                # "N by M" limit for test missions
ZIGZAG_LANE_SPACING_M = 1.0          # lanes of a zigzag grid are this far apart
VOICE_FLIGHT_ALT_M = 2.0             # test missions fly at this requested height
LED_BRIGHTNESS = 0.6
