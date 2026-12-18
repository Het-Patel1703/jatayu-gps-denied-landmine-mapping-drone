# Radio emergency stop (433 MHz) - wiring and test

Button at the ground station -> ESP32-C3 -> FS1000A transmitter ~~~ XY-MK-5V receiver -> Raspberry Pi -> force disarm.
**A disarm in the air means the drone falls.** It is for saving people or property.

## Ground station (ESP32-C3)
| Part | Goes to |
|---|---|
| FS1000A `DATA` | ESP32-C3 `GPIO5` |
| FS1000A `VCC` | `5V` pin of the board (3.3 V also works, shorter range) |
| FS1000A `GND` | `GND` |
| Button, one leg | `GPIO4` |
| Button, other leg | `GND` |
| Antenna | 17.3 cm of plain wire soldered on the FS1000A `ANT` pad, straight up |

Check the little letters printed on the module (the picture shows `ATAD` = DATA upside down).
Flash `hardware/esp32_kill_transmitter/esp32_kill_transmitter.ino` (board "ESP32C3 Dev Module").
The board's LED blinks once a second (link message) and stays on while the KILL message is sent.
Open the Serial Monitor at 115200 to see "KILL button pressed".

## Drone (Raspberry Pi)
| Receiver XY-MK-5V pin | Goes to |
|---|---|
| `VCC` | Pi `5V` (physical pin 4) |
| `GND` | Pi `GND` (physical pin 6) |
| `DATA` (either of the two) | **1 kOhm resistor** -> Pi `GPIO27` (physical pin 13), and a **2 kOhm resistor from GPIO27 to GND** |
| Antenna | 17.3 cm of plain wire, straight, away from motors and the FC |

**The receiver outputs about 5 V; the Pi's GPIO pins tolerate 3.3 V only. Never connect DATA straight
to the Pi.** The 1k + 2k pair divides it to about 3.3 V.

Install the helper once (needs internet on the Pi):
```
sudo apt install -y pigpio python3-pigpio
sudo systemctl enable --now pigpiod
```
The pins used so far: GPIO14/15 (flight controller), GPIO17 (start button), GPIO18 (LED strip, config),
GPIO27 (this receiver). The I2S microphone later needs GPIO18/19/20, so the LEDs will move.

## Test, in this order (props OFF)
1. Ground station powered, nothing else: LED blinks every second.
2. On the Pi, no flight controller needed:
   `bash run.sh tools/rf_kill_listener.py --bench`
   It should say `link OK` within 2 s. Press the button: `KILL frame received`.
   Walk away with the transmitter to find the range. Note where `LINK LOST` appears.
3. Battery connected, **props off**, arm with the transmitter (RC) and run
   `bash run.sh tools/rf_kill_listener.py` (no `--bench`), press the button: the motors must stop and it prints `disarmed`.
4. Only after 2 and 3 work, set `RF_KILL_REQUIRED = True` in `config.py`: then the mission refuses to take off unless the
   transmitter was heard in the last 5 seconds.

`main.py` starts the same receiver by itself. During a flight the button disarms immediately and the program stops commanding.
The secret byte `RF_KEY` in `config.py` must equal `KEY` in the sketch (both `0xA7` now).
Test the protocol and mission logic on any computer: `python tools/test_rf_kill.py` and `python tools/test_kill_mission.py`.
