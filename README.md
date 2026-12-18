# Jatayu — GPS-Denied Autonomous Landmine-Mapping Drone

<p align="center">
  <a href="media/videos/jatayu-indoor.mp4"><img src="media/previews/indoor.gif" width="440" alt="Jatayu flying indoors in front of a lab bench"></a>
</p>

<p align="center"><a href="media/videos/jatayu-indoor.mp4">Indoor flight · 6 s</a> &nbsp; · &nbsp; <a href="media/videos/jatayu-night.mp4">Night flight · 3 s</a> &nbsp; · &nbsp; <a href="docs/flight-log-index.md">Flight log index</a></p>

**ArduPilot quadcopter + Raspberry Pi 4 companion computer + optical-flow navigation + offline voice control.**
Built for **Robofest-Gujarat 6.0** (aerial proof of concept): fly a mine field **without GPS**, find coloured
"landmine" targets with a camera, avoid poles, map what it saw, and land.

[Flight results](#results) · [Test videos](flight-data/videos) · [System architecture](#system-architecture) · [Offline quick start](#quick-start-no-hardware-needed) · [Known limitations](#known-limitations)

The competition uses coloured markers as stand-ins for mines. Flight logs document navigation performance. They do not establish real-world mine detection capability.

> **Status: work in progress, flown in real tests.** The flight path, corners and heading are verified in real
> flights (see [Results](#results)). Several newer features (voice start, 8 x 8 grid, distance-sensor height
> correction) are written and tested offline but **not flown yet** — see [docs/status-and-roadmap.md](docs/status-and-roadmap.md).
> **Safety:** this repository controls a flying machine with spinning propellers. Read
> [docs/safety-and-decisions.md](docs/safety-and-decisions.md) before running anything that arms motors.

## Gallery

| In flight · overhead view | On the bench · electronics |
|:---:|:---:|
| [![Jatayu seen from above](media/photos/jatayu-overhead.jpg)](media/photos/jatayu-overhead.jpg) | [![Flight controller and companion computer](media/photos/jatayu-electronics.jpg)](media/photos/jatayu-electronics.jpg) |

The two external camera clips above are silent excerpts. For onboard footage matched to specific flights, see the [video index](docs/flight-log-index.md).

![Jatayu drone, side view: Raspberry Pi 4 on the front, 4S LiPo on the rear, red three-blade props](media/photos/jatayu-drone-side-view.jpg)

*Jatayu on the bench: Raspberry Pi 4B and camera at the front, battery at the rear, ArduPilot flight controller in the middle.*

| Daytime field flight test | Night courtyard flight test |
|---|---|
| [![Daytime flight test](media/previews/flight-test-field-daytime.gif)](media/videos/flight-test-field-daytime.mp4) | [![Night flight test](media/previews/flight-test-night-courtyard.gif)](media/videos/flight-test-night-courtyard.mp4) |
| Click for the full video (about 76 s) | Click for the full video (about 73 s) |

These are flight tests of the autonomous / voice-command start setup. Downward-camera footage recorded on the drone itself
is in [light-data/videos](flight-data/videos), and the marked photos and maps from each run are in [light-data/pi-runs](flight-data/pi-runs).

## What it does

- **GPS-free navigation:** position from an optical-flow + lidar sensor (MicoAir MTF-01) fused by ArduPilot's EKF3;
  heading from the gyro (compass deliberately disabled).
- **Autonomous missions** (GUIDED mode, MAVLink via `pymavlink`): hover, rectangle scan, **zigzag grid** of any size up
  to 10 x 10 m (lanes 1 m apart), stop-at-corner / turn / fly-forward, automatic landing.
- **Mine detection and mapping:** downward Pi camera, colour/shape detection, camera visual odometry blended with the
  flight controller for the map, marked photos at the start, every corner and the landing, `marks.csv` and a map.
- **Offline voice control:** say *"Jatayu ... start"* — wake word + command, recognised on the Pi with a small Vosk model,
  **no Wi-Fi, Bluetooth or internet needed**. Start the standard 8 x 8 m zigzag, or e.g. *"start mission 4 by 4"*.
- **Status LEDs:** 8 x WS2812B ring/strip shows the state (red blinking = not ready, yellow = ready, blue = listening,
  amber = countdown, green = armed/flying, rainbow = done).
- **Emergency stop options:** ESP32-C3 ground station with a 433 MHz transmitter, microphone and buzzer; keyboard
  disarm over SSH (`tools/enter_disarm.py`).
- **Pi RC override** so the flight controller's radio-failsafe pre-arm check clears with no transmitter connected.
- **Safety by design:** refuses to start unless the flight controller reports ready; battery land at 14.0 V (4S);
  mission timeout; pilot-takeover and kill-switch logic tested on a pretend drone.

## System architecture

```mermaid
flowchart LR
  subgraph Drone
    FC["Zerodrag Nova F4<br/>ArduCopter 4.6.3<br/>EKF3 + optical flow"] <-- "MAVLink2 921600 baud" --> PI["Raspberry Pi 4B<br/>mission code (Python)"]
    FLOW["MTF-01<br/>optical flow + lidar"] --> FC
    CAM["Pi camera"] --> PI
    MIC["INMP441 I2S mic"] --> PI
    PI --> LED["8 x WS2812B LEDs"]
  end
  GS["ESP32-C3 ground station<br/>mic + buzzer + 433 MHz TX"] -. "optional radio kill" .-> PI
  YOU(("You: 'Jatayu ... start'")) --> MIC
```

## Results

Real flights, flight-controller estimates (logs in [`flight-data/logs`](flight-data/logs), notes in
[docs/flight-log-index.md](docs/flight-log-index.md), camera footage in [`flight-data/videos`](flight-data/videos)):

| Test | Result |
|---|---|
| Auto hover, 1 m (log 42) | peaked 1.74 m, settled about 1.0 m, landed by itself |
| Rectangle scan (logs 43-44) | path error about 0.12 m on average, 0.34 m at worst |
| 2 x 2 m zigzag (log 46) | corners within about 0.1 m, heading drift about 2 degrees over 78 s, no flight-controller errors |
| Height (open problem) | takeoff overshoot (about 2.8 m EKF / 3.4 m lidar for 2 m asked) and baro/EKF height drift; a distance-sensor height correction is written but **not flown yet** |

These come from the flight controller's own estimates; the real ground track was not independently measured.

## Hardware

| Part | Details |
|---|---|
| Flight controller | Zerodrag Nova F4, ArduCopter 4.6.3 optical-flow build |
| Companion | Raspberry Pi 4B (Debian 13, Python 3.13) over UART, MAVLink2 at 921600 |
| Navigation sensor | MicoAir MTF-01 optical flow + rangefinder (SERIAL3) |
| Camera | Pi camera, downward (picture rotated 180 degrees in software) |
| Voice | INMP441 I2S microphone on the Pi (GPIO18/19/20) |
| LEDs | 8 x WS2812B on Pi GPIO12 |
| Ground station | ESP32-C3 + INMP441 + buzzer + FS1000A 433 MHz transmitter |

Full details: [docs/hardware-and-architecture.md](docs/hardware-and-architecture.md). Wiring:

![Raspberry Pi wiring](docs/images/wiring_diagram.svg)

![ESP32-C3 ground station wiring](docs/images/esp32_ground_station.svg)

More wiring, power and radio notes: [`code/deploy/WIRING.md`](code/deploy/WIRING.md),
[`code/deploy/RF_KILL_SWITCH.md`](code/deploy/RF_KILL_SWITCH.md), [`code/deploy/RC_OVERRIDE.md`](code/deploy/RC_OVERRIDE.md).

## Repository layout

| Path | Contents |
|---|---|
| [`code/`](code) | Mission code that runs on the Pi: `main.py` (missions), `drone.py` (MAVLink), `config.py` (all tunables), `jatayu.py` + `voice.py` (voice launcher), `leds.py`, `vision.py`, `visual_odometry.py`, tests in `tools/`, ESP32 sketch in `hardware/`, systemd units in `deploy/` |
| [`docs/`](docs) | Hardware, Raspberry Pi setup, flight-controller parameters, safety decisions, development log, roadmap, flight-log index |
| [`media/`](media) | Photo and flight-test videos with GIF previews |
| [`flight-data/`](flight-data) | Flight-controller logs (`.bin`), Pi mission runs (photos, `marks.csv`, maps), camera videos |
| [`parameters/`](parameters) | ArduPilot parameter files from each phase of the build |

## Quick start (no hardware needed)

```bash
cd code
pip install pymavlink numpy opencv-python-headless matplotlib pyserial
python tools/test_voice.py
python tools/test_kill_mission.py
python tools/test_rc_override.py
python tools/offline_mission_test.py --quick
```

Everything prints `ALL PASS`. The tests fly the real mission code on a pretend drone (`tools/fake_drone.py`).
For the Raspberry Pi and flight-controller setup, see [docs/raspberry-pi-setup.md](docs/raspberry-pi-setup.md).
Voice start on the Pi: `bash run.sh jatayu.py`; boot service: `sudo bash deploy/install_voice_service.sh on`.

## Known limitations

- No remote stop with the current setup (Pi RC override, radio kill disabled): stay clear and have a way to cut power.
- The wake word "Jatayu" is not a dictionary word; the small speech model often mishears it.
- Battery endurance of the 8 x 8 m grid (about 6-7 minutes) is unproven.
- Camera-to-frame offset and camera calibration are not done.

## Tech and keywords

ArduPilot / ArduCopter, MAVLink, pymavlink, Raspberry Pi 4, companion computer, optical flow, visual odometry, EKF3,
GPS-denied navigation, autonomous drone, quadcopter, UAV, OpenCV, computer vision, landmine detection, mine mapping,
path planning, voice control, Vosk offline speech recognition, WS2812B LEDs, ESP32-C3, I2S microphone, 433 MHz radio,
embedded Python, systemd.

## Author

Built by **Het-Patel1703** for Robofest-Gujarat 6.0.

## Licence

MIT — see [LICENSE](LICENSE). ArduPilot, pymavlink, OpenCV, Vosk and the other libraries keep their own licences.
