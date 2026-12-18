# Full history and every change (chronological)

on the OLD laptop (not copied here: it may contain private details). Dates are 2026.

## Phase 0 — Wobble diagnosis and base configuration (Dec 15-16)
- Quad X on Zerodrag Nova F4 (ArduCopter 4.6.1) wobbled in a first test (indoors, smooth floor, people nearby:
  do not repeat). Evidence-first diagnosis over USB COM18 (LiPo disconnected, props off), no reflash.
- Motor mapping and board orientation verified and kept. Accelerometer/level calibration, ArduPilot
  Methodic Configurator steps, battery voltage/Land settings, addressable LED (8 LEDs) checks, RC channel 5
  (mode) and 6 (Loiter takeover, RC6_OPTION 56), trim, "Tight / halve roll" gain adjustments.
- Parameter and log backups: `backups/Drone-config-backup-2026-12-16/` (BEFORE-FIRMWARE-4.6.3, MyVehicleName,
  WITH-sensors, FLOW-FLIGHT, WITH-payload, BASELINE-before-payload-2026-12-17, NO-COMPASS-WITH-PI, flight-logs).

## Phase 1 — Raspberry Pi added (Dec 17)
- Team decided to add a Raspberry Pi 4B and re-mount before more PID tuning. Baseline (log 23 + params) saved.
  With payload (logs 24, 26) no new oscillation; hover throttle 0.13 -> 0.15; no rate-PID change.
- 4.6.1 firmware had no optical flow; owner supplied a manufacturer HEX: **ArduCopter 4.6.3 flashed**.
  Restore file kept. Compass calibrated, MTF-01 on SERIAL3 (TX/RX had been swapped), FLOW_ORIENT_YAW 18000,
  EKF3 source = optical flow, LOIT_SPEED 200. First Loiter flight (log 31) held 25 s. FLOW_FX/FYSCALER back to 0.
- Pi link: SERIAL1 921600; `drone_data.py` / `drone_logs.py` read-only scripts.
- Robofest v3 code copied to the Pi (`~/robofest/code`, v2 backup kept); Pi tests + UART loopback passed.
  Fixed a pilot-takeover bug (main.py, drone.py, fake_drone.py).
- Team chose to fly **without compass** (COMPASS_ENABLE 0, EK3_SRC1_YAW 0). Log 36: tail-heavy; PSC_ACCZ_P/I
  0.15/0.30 -> 0.166/0.332; verified in log 37.
- FS_GCS_ENABLE 0 -> 5 (FS_OPTIONS 16), approved.

## Phase 2 — Height estimate problem (Dec 17-18)
- Log 38 (first auto hover, --alt 1): real height overshot to ~3 m because EKF height read low. EK3_RNG_USE_HGT 70
  **failed** (EKF height ran to 500 m), reverted to -1. Diagnosis: EKF >1 m below baro in several logs (accel reads
  low in flight, likely vibration).
- **EK3_ALT_M_NSE 2.0 -> 1.0** (approved). Logs 39-41: gap 0.08-0.17 m typical, worst 0.9 m (was 3.8 m).
  Log 42 auto 1 m hover succeeded (peak 1.74 m, settled ~1.0 m).

## Phase 3 — Autonomous patterns and camera (Dec 18)
- `--task scan` (rectangle; logs 43, 44: error ~0.12 m avg, 0.34 m max). Then: stop at each corner, turn the nose,
  fly forward; video.mp4 recording (log 45, square good).
- Camera found mounted 180 deg: picture rotation added (`CAM_ROTATE_180`). Marked photos at start, corners, landing
  (`marks/`, `marks.csv`, `marks_map.png`). Visual odometry (`visual_odometry.py`) blends camera + controller for
  the **map only**. `--task zigzag` (3 lanes 2x2 m, lands far right corner). Only newest video kept.
- `HEIGHT_TRIM` in `drone.py` (distance sensor corrects height; capped +-1.2 m, slew 0.3 m/s), tested offline.
- Team asked to revert the camera rotation; evidence from log 45 video said the top faces the tail; later with
  real logs `CAM_ROTATE_180 True` agreed with the controller. Currently True.
- **Log 46** (first 2x2 zigzag): path/corners/heading excellent. Faults fixed in code: landing position read (0,0)
  because the EKF restarts after disarm (now remembered before disarm), takeoff overshoot (hold height 2 s with trim,
  takeoff "reached" also by lidar), baro drift. These fixes have **not flown**.

## Phase 4 — Voice, LEDs, kill switch (Dec 18)
- Voice launcher (`jatayu.py`, `voice.py`, `status_led.py`, `leds.py`): wake word "Jatayu"; commands: "start mission"
  / "start mission L by W" (zigzag, first number = length forward, second = width right, lanes 1 m) / "start test
  mission square L by W" / "start hover test"; "confirm"/"cancel". LED colours: red blinking = not ready/error/no link,
  yellow = ready, blue = listening, blue blink = waiting confirm, amber blink = countdown, green = armed/flying,
  rainbow = done. Never voice disarm. Wiring docs written (LEDs moved to GPIO12 because I2S needs GPIO18-20).
- Radio kill (`rf_kill.py`, ESP32-C3 sketch, 433 MHz, KEY 0xA7, CMD_KILL 0x4B, force disarm 21196) built. Team then
  decided the **Pi will not use the receiver** (RF_KILL_ENABLED False).
- ESP32-C3 ground station (COM13): sound trigger "Jatayu" (wake shape: 350-2200 ms, >=2 peaks) then "off"/"stop"
  (any loud sound >=120 ms within 5 s) = KILL; buzzer; test mode default (`A` arms voice kill, `D` test, `M` meter,
  `K` kill); BOOT button = real kill. It detects loud-sound shape, not words: synthetic speech test had false kills
  5-9 of 42 phrases; with the team's voice: wake and "off" detected.
- **Pi RC override** (team's choice): drone.py sends RC_CHANNELS_OVERRIDE 10 Hz so "RC not found" clears.
- Pi installs approved and done: rpi_ws281x, adafruit-circuitpython-neopixel, vosk 0.3.45, python3-lgpio,
  Vosk model `vosk-model-small-en-us-0.15` (alphacephei.com, ~41 MB), I2S overlay in `/boot/firmware/config.txt`
  (`dtparam=i2s=on`, `dtoverlay=googlevoicehat-soundcard`; backup `config.txt.bak_2026-12-18`), reboot.
- Mic fixes: signal on the RIGHT channel (`VOICE_CHANNEL 1`); card only 48 kHz so `ArecordAudio` records 48 kHz and
  averages to 16 kHz (this fixed the gibberish); wake/confirm sound-alikes added.
- **One-word start**: "Jatayu ... start" = 8x8 zigzag (`MISSION_LENGTH_M/WIDTH_M`, `VOICE_START_NEEDS_CONFIRM False`);
  "start the final mission" = whole-field mission. Boot service `jatayu.service` enabled; verified on one reboot.
- Last items: `leds.py` start-up retry (LEDs stayed dark at boot), `tools/enter_disarm.py` + SIGUSR1 in `main.py`
  (Enter = force disarm, `l` = land), `MISSION_TIMEOUT_S` 8 -> 10 min.

## Parameters changed this project (old -> new)
COMPASS_ENABLE 1->0, EK3_SRC1_YAW 1->0, FS_GCS_ENABLE 0->5 (FS_OPTIONS 16), PSC_ACCZ_P 0.15->0.166, PSC_ACCZ_I
0.30->0.332, EK3_ALT_M_NSE 2.0->1.0, EK3_RNG_USE_HGT 70->-1 (reverted), FLOW_FX/FYSCALER back to 0, LOIT_SPEED 200,
FLOW_ORIENT_YAW 18000, RC6_OPTION 56, EKF3 optical-flow source. Full snapshots: `data/*.param` and the backup folders.
No flight-controller parameter was changed after 2026-12-17 except as listed in `07_FIRMWARE_PARAMETERS_AND_FC.md`.
