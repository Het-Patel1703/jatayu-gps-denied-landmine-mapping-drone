# Robofest 6.0 PoC – drone mission code (v3)

The code that goes with "The Zero-to-Flying Software Guide" (PDF). Read the guide first.

## Quick start

Laptop simulator (WSL2 Ubuntu, with ArduPilot SITL running in another window):

    pip install pymavlink opencv-python-headless numpy matplotlib
    python3 main.py --sim --task hover      # press Enter for the "button"
    python3 main.py --sim --task full

Raspberry Pi on the drone (props OFF until you are ready to fly):

    python3 tools/check_connection.py       # Pi <-> flight controller link
    ./run.sh tools/preflight_check.py       # GO / NO-GO
    ./run.sh main.py --task hover           # 1st real flight test
    ./run.sh main.py --task square
    ./run.sh main.py --task obstacles --obstacle 12,1.5
    ./run.sh main.py --obstacle 12,1.5 --obstacle 25,-2   # the full PoC mission

Use `./run.sh`, not `sudo python3`: plain sudo cannot see pip packages installed as user pi.

**No obstacle sensor on this build.** The poles are NOT seen by the drone. Measure each
pole on the field (x = metres from the start line along the field, y = metres from the
centre line, right positive) and pass `--obstacle X,Y` for each, or put them in
`config.KNOWN_OBSTACLES`. In `--sim` the simulated poles are used automatically.
If a VL53L1X / TF-Luna is added later, set `USE_FRONT_LIDAR = True`.

Competition-day autostart (no SSH during the run): `sudo bash deploy/install_service.sh on`,
`... off` for bench work. The mission then waits for the START button.

Tests that need no drone:

    python3 tools/test_planner.py
    python3 tools/test_detector.py --synthetic
    python3 tools/test_geometry.py          # camera/tilt maths
    python3 tools/offline_mission_test.py --seed 7 --quick   # whole mission, no SITL
    python3 tools/hsv_tuner.py photo.jpg    # tune mine colours (needs a screen)

More helper tools (each file explains itself at the top):

    python3 tools/preflight_check.py        # GO / NO-GO before every flight
    python3 tools/uart_loopback.py          # test the Pi serial port with a jumper wire
    python tools/batch_detect.py photos/ 3.5     # detector on a folder of photos
    python tools/measure_fx.py snap.jpg 1.00 2.00 # measure the camera focal length
    python tools/plot_detections.py logs/run_x   # how the mine map was built
    python tools/lane_planner.py 10 3.5          # lanes for any field width/altitude

## What changed in v3 (audit against the Robofest PoC guidelines)

- Known-obstacle routing (`--obstacle`) replaces the lidar-only avoidance (1 m clearance, lane-hugging detours).
- Camera maths now corrects roll/pitch (a 10 deg tilt used to shift a mine by about 0.9 m).
- Nose is held on the field heading (ArduPilot otherwise yaws toward every waypoint).
- Scan coverage map + automatic extra passes over any unseen patch (`coverage.png` in the log folder).
- Preflight no longer says "link OK" when the flight controller never answered.
- Pi power watch (under-voltage from the buck converter aborts and lands), `pi_health.csv` log.
- A Pi heartbeat is sent to the FC; set `FS_GCS_ENABLE=5` so the FC lands if the Pi dies.
- SSH drop / SIGTERM lands the drone instead of killing the mission silently.
- Vision thread crash or camera freeze aborts and lands.
- Probable (not yet confirmed) mines are respected by the planner; mine-radius note in config.py.

Change numbers only in `config.py`. Every run saves its map and logs in `logs/run_.../`.

## Files

| File | Job |
|---|---|
| config.py | all settings |
| main.py | mission state machine (wait, takeoff, scan, plan, guide, land) |
| drone.py | MAVLink link to ArduPilot (pymavlink) |
| vision.py | OpenCV mine detector + cameras (Pi, video file, simulator) |
| geometry.py | pixel -> metres -> field coordinates |
| mine_map.py | merges repeated sightings into confirmed mines |
| planner.py | A* safe path with 1 m clearance |
| map_plot.py | saves the map PNG |
| leds.py / human.py / gestures.py | LED strip, start button, optional hand gesture |
| sim_world.py | pretend field (mines + poles) for SITL tests |
| tools/ | connection check, camera snap, HSV tuner, detector and planner tests |

v3 was checked OFFLINE only (point-mass fake drone + simulated camera, 8 field layouts:
20/20 mines each, poles and mines kept >= 1 m away). It has NOT been flown or run in SITL.
Real-world results depend on tuning: colours, camera focal length (`measure_fx.py`),
camera flip flags, optical-flow drift and the Pi power supply.
