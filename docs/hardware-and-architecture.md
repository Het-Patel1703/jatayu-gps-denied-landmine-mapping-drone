# Project overview and hardware

## Goal
Robofest-Gujarat 6.0 aerial PoC: a quadcopter that flies a field (10 x 40 m) autonomously over GUIDED
mode, finds "mines" (coloured round targets) with the Pi camera, avoids poles, maps what it saw, and lands.
Test missions so far: hover, `scan` (rectangle), `zigzag` (lanes) — all with video + marked photos + map.

## Hardware
| Part | Details |
|---|---|
| Flight controller | **Zerodrag Nova F4**, ArduCopter **4.6.3** (62465dec) optical-flow build (flashed 2026-12-17 from a HEX the team supplied). Previous firmware 4.6.1 restore file: `backups/.../BEFORE-FIRMWARE-4.6.3/RESTORE-NovaF4-4.6.1.apj`. |
| Frame | Quad X, **verified ArduPilot Quad X motor mapping** (M1 front-right, M2 rear-left, M3 front-left, M4 rear-right; props out of the frame direction as verified). Do not change motor mapping or board orientation without new physical evidence. |
| Battery | 4S LiPo; sits at the **rear**, Pi/camera at the **front** (tail-heavy: rear motors ~50 us higher; owner says the battery cannot move). Land at 14.0 V. |
| Companion | **Raspberry Pi 4B**, hostname `jatayuf1`, user `pi`, Debian 13 (trixie), Python 3.13.5. Powered from the drone (undervoltage seen at boot). |
| Flow + range | **MicoAir MTF-01** optical flow + lidar on FC SERIAL3 (the GPS connector, UART5), MAVLink. `FLOW_ORIENT_YAW 18000`. |
| Compass | HMC5883 external compass **disabled** by the team (COMPASS_ENABLE 0, EK3_SRC1_YAW 0). |
| RC receiver | iBUS on SERIAL2 (protocol 16, RC_PROTOCOLS 1). Channel 5 = flight mode (FLTMODE_CH 5), **channel 6 high = Loiter takeover** (RC6_OPTION 56). The Pi override (below) replaces these values while a Pi program runs. |
| Pi <-> FC | FC SERIAL1 (T1/R1) MAVLink2 **921600** to Pi `/dev/serial0`. USB to laptop: **COM18**, 115200. |
| Camera | Pi camera, ribbon cable toward the **nose**. Raw picture's top faces the tail; software rotates 180 deg (`CAM_ROTATE_180 True`). Used for mine detection and visual odometry (mapping only, never steers). Camera offset from frame centre not measured. |
| LEDs | **8 x WS2812B** on the top of the drone, data on **Pi GPIO12** (pin 32, PWM; needs root; 330 ohm series resistor optional, level shifter if it flickers). Verified correct by the team on 2026-12-18. |
| Microphone | **INMP441** I2S on the Pi: SCK GPIO18, WS GPIO19, SD GPIO20, VDD 3V3, GND. Signal appears on the **RIGHT** channel (L/R pin not at GND). Card runs only at **48 kHz**. |
| Ground station | **ESP32-C3** on laptop **COM13** (native USB, FQBN `esp32:esp32:esp32c3:CDCOnBoot=cdc`): INMP441 on GPIO6/7/10, buzzer GPIO3, FS1000A 433 MHz transmitter DATA GPIO5, onboard LED GPIO8 (active low), BOOT GPIO9 and GPIO4-to-GND as kill inputs. Standalone: the Pi ignores the radio. |
| 433 MHz receiver | XY-MK-5V, two DATA pins joined; **not wired to the Pi** (RF_KILL_ENABLED False). If ever used: DATA via 1 kohm + 2 kohm divider to GPIO27, or receiver on 3.3 V. |
| Wiring docs | `code/deploy/WIRING.md`, `code/deploy/wiring_diagram.svg`, `code/deploy/esp32_ground_station.svg`, `code/deploy/RF_KILL_SWITCH.md`, `code/deploy/RC_OVERRIDE.md`. |

## Software layout (`code/`)
- `main.py` mission runner (tasks: hover, scan, zigzag, square, obstacles, full). Options: `--task`, `--length`,
  `--width` (1-10 m), `--alt`, `--keyboard` (Enter to start), `--auto` (started by voice), `--sim`.
- `drone.py` MAVLink wrapper (position commands, RC override sender, HEIGHT_TRIM, force disarm).
- `config.py` **every tunable number lives here**.
- `jatayu.py` voice launcher (boot service), `voice.py` speech parsing + Vosk + arecord source,
  `status_led.py` + `leds.py` LED states, `rf_kill.py` radio kill receiver (disabled), `vision.py` camera +
  detection, `visual_odometry.py` camera motion estimate, `geometry.py`, `mines.py`, `planner.py`, etc.
- `tools/` tests and utilities: `preflight_check.py`, `test_voice.py`, `test_kill_mission.py`,
  `test_rc_override.py`, `test_signal_disarm.py`, `offline_mission_test.py`, `fake_drone.py` (pretend drone),
  `enter_disarm.py` (Enter key = disarm over SSH), `rf_kill_listener.py`.
- `hardware/esp32_kill_transmitter/` Arduino sketch (`.ino`, `sound_trigger.h`).
- `deploy/` systemd units (`jatayu.service`, `robofest.service`), install scripts, wiring docs.
- `run.sh` runs a script as root with the user's pip packages (needed for the LEDs).
