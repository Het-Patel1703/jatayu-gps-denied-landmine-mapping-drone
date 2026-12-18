# Current state (end of session, 2026-12-18) and next steps

## What works (verified)
- Flight: AltHold, Loiter, auto hover (log 42: peak 1.74 m, settled ~1.0 m), `scan` rectangle (logs 43-45, tracking
  error ~0.12 m), 2x2 zigzag (log 46: corners within 0.1 m, yaw drift 2 deg over 78 s, no FC errors).
- Pi <-> FC link, camera video recording (video.mp4, keeps only the newest), marked photos + marks.csv + map.
- Pi RC override clears "PreArm: Radio failsafe/RC not found" (bench proof). Only "Battery below minimum" remains
  when the Pi/FC are on USB power.
- LEDs (8 on GPIO12): all modes verified by the team.
- Microphone on the Pi: works at 48 kHz on the right channel; Vosk model `vosk-model-small-en-us-0.15` installed.
- ESP32-C3 ground station firmware (mic + buzzer + test mode) on COM13: team's "Jatayu" and "off" were detected.
- Boot service `jatayu.service` enabled on the Pi: after reboot it connected to the FC, cleared failsafes and
  listened (verified once).
- Offline tests all pass (laptop and Pi): voice, kill-mission, rc-override, rf-kill, offline mission, zigzag/scan grids.

## What is NOT verified / known problems
1. **Wake word "Jatayu" is unreliable.** Vosk hears "the day you", "the guy you", "joe di you", "get i you",
   "dick dale"... Aliases (spaces removed) are in `config.py` `VOICE_WAKE_ALIASES`. Grid sizes ("2 by 2") were never
   heard cleanly; "confirm" was heard as "conform" (added). Ideas: restrict Vosk to a command grammar; use a wake
   word that is a real English word; or run recognition on a quieter, closer microphone.
2. **LEDs did not start at boot** (service log: `no LED hardware (RuntimeError)`) although the same code works
   later by hand. Fix written: `leds.py` now retries the hardware start every 3 s (`_try_init`). **Not yet
   verified after a reboot** — check `journalctl -u jatayu -b | grep leds`.
3. **Enter-to-disarm over SSH**: `tools/enter_disarm.py` (Enter = force disarm, `l`+Enter = land, `q` = quit) and
   `main.py` handles SIGUSR1. `tools/test_signal_disarm.py` PASSED on the Pi. The last copy to the Pi was
   interrupted before the other Pi tests finished: **re-copy `leds.py main.py tools/enter_disarm.py
   tools/test_signal_disarm.py` and rerun the Pi tests**.
4. Never flown: HEIGHT_TRIM (distance-sensor height correction), TAKEOFF_HOLD_S, the landing-position fix
   (EKF restarts after disarm), the 8 x 8 grid, voice start, camera-fusion map. Height problem: takeoff overshoot
   (log 46: EKF 2.77 m / lidar 3.35 m for a 2 m request) and EKF height 0.5 m above the lidar in cruise.
5. 8x8 zigzag: ~6-7 min; `MISSION_TIMEOUT_S` raised 8 -> 10 min; battery endurance unproven. Fly 4x4 first
   (`MISSION_LENGTH_M`/`MISSION_WIDTH_M` in `config.py`).
6. Camera rotation: the team believes the camera needs no rotation; my measurement of log 45's video showed
   the picture's top faces the tail (forward flight moves the ground **up** the picture). The Pi currently has
   `CAM_ROTATE_180 True`, with which the visual-odometry track agreed with the controller within ~0.3 m. Camera
   measured ~0.2 m more sideways travel than the FC: measure the real landing spot and lane spacing with a tape.
7. EKF3 aiding flaps ("stopped aiding / fusing optical flow") on the bench at rest; LEDs alternate white/red.
   Expected to settle in flight conditions; unconfirmed with a battery.
8. Channel-6 takeover test in flight: deferred; now irrelevant while PI_RC_OVERRIDE is on.
9. FS_GCS_ENABLE=5 heartbeat-loss landing: bench test pending.
10. Pi power: undervoltage at boot; check the buck converter / wiring.
11. Camera calibration (CAM_FX, colour thresholds) not done. Camera-to-frame-centre offset not measured.
12. 433 MHz receiver bench test (`bash run.sh tools/rf_kill_listener.py --bench`) not run; lgpio fallback in
    `rf_kill.py` untested on hardware (pigpio daemon unavailable on Debian 13).
13. A file `config.py` was reported as changed on disk by the editor late in the session (not by me): diff the
    laptop `code/config.py` against the Pi's `~/robofest/code/config.py` before trusting either.

## Suggested next steps
1. Set up the new PC (`04_SETUP_NEW_PC.md`), run offline tests.
2. Power the Pi, SSH in (IP changes with the hotspot), diff and re-sync code, rerun Pi tests, reboot, check LEDs
   start at boot.
3. Bench with a charged battery, **props off**: preflight (`tools/preflight_check.py`) should be GO with LEDs yellow.
4. Improve the wake word / grammar; test "start" with `--dry-run` (`bash run.sh -u jatayu.py --fake --no-leds --dry-run`).
5. Outdoor test flights, in this order: 4x4 zigzag with `tools/enter_disarm.py` open in an SSH terminal; verify
   HEIGHT_TRIM; then 8x8. Fetch the FC log + Pi run after each flight and compare before changing anything.
6. Later: camera calibration, camera-fusion map accuracy, battery endurance, FS_GCS test, field coordinates.
