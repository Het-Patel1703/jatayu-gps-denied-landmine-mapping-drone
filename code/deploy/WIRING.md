# Jatayu F1 - wiring and set-up for the voice, LEDs and radio kill switch

Picture: `wiring_diagram.svg` (open it in a browser). **Power everything off while wiring.**
The Pi header pins are listed by physical pin number (1 is the 3V3 corner, 2 is next to it).

## Pin plan (no pin is used twice)

| Pi pin | Name | Goes to | Notes |
|---|---|---|---|
| 1 | 3V3 | INMP441 `VDD` | **3.3 V only**, never 5 V |
| 12 | GPIO18 | INMP441 `SCK` | I2S bit clock |
| 35 | GPIO19 | INMP441 `WS` | I2S word select |
| 38 | GPIO20 | INMP441 `SD` | I2S data from the microphone |
| 9 | GND | INMP441 `GND` and `L/R` | `L/R` to GND = left channel |
| 32 | GPIO12 | 330 ohm resistor, then LED `DIN` | LEDs moved here from GPIO18 (`LED_PIN_NAME = "D12"`) |
| 2 | 5V | LED `5V` | 8 LEDs at 60 % brightness draw under 0.5 A |
| 14 | GND | LED `GND` | |
| 8 | GPIO14 TXD | flight controller `RX` | already wired |
| 10 | GPIO15 RXD | flight controller `TX` | already wired |
| 6 | GND | flight controller `GND` | already wired |
| 11 | GPIO17 | start button | already wired; the other leg goes to pin 20 (GND) |
| 13, 4, 25 | GPIO27, 5V, GND | **nothing: the radio receiver is NOT connected** | the Pi ignores the receiver (`RF_KILL_ENABLED = False`); leave these pins free |

LED strip tips: put a 100 to 470 uF capacitor across the strip's 5V and GND, keep the data wire short, and
connect the Pi GND and the strip GND together (they are, through pin 14). If the LEDs flicker or show wrong colours,
a 74AHCT125 level shifter (3.3 V to 5 V) on the data line fixes it.

Ground station (stays on the ground, powered by USB): ESP32-C3 `GPIO5` to FS1000A `DATA`, ESP32 5V to FS1000A `VCC`,
GND to GND, 17.3 cm wire on `ANT`, emergency button between `GPIO4` and GND. More details: `RF_KILL_SWITCH.md`.

Microphone placement: it will hear the props very loudly in flight. Mount it away from the motors with the hole facing
out. Voice commands are meant for the ground; the radio button is the emergency stop.

## Set-up on the Pi (when it is online again)

1. Microphone. Add to `/boot/firmware/config.txt`, then reboot:
   ```
   dtparam=i2s=on
   dtoverlay=googlevoicehat-soundcard
   dtparam=audio=off
   ```
   Check: `arecord -l` shows a card named `sndrpigooglevoi`. Record 5 s and listen to it:
   `arecord -D plughw:CARD=sndrpigooglevoi,DEV=0 -c1 -r 16000 -f S16_LE -d 5 test.wav`
   If it is too quiet or too loud, change `VOICE_GAIN` in `config.py`.
2. Software: `sudo apt install -y alsa-utils python3-numpy`, `pip3 install --user vosk`
3. Speech model (a download, I will ask you first): `vosk-model-small-en-us-0.15`, about 40 MB, from alphacephei.com,
   unzip to `/home/pi/robofest/models/`.
4. Radio receiver: not used for now (`RF_KILL_ENABLED = False`), so no pigpio is needed.
5. Copy the code, then run `bash run.sh tools/test_voice.py` (must print `ALL PASS`).
6. Start the voice launcher and leave it running: `bash run.sh jatayu.py`

## What the LEDs mean

| LED | Meaning |
|---|---|
| white breathing | starting up, the flight controller is still getting ready |
| **red blinking** | not ready: flight-controller error, no link, or a problem. The terminal prints the flight controller's message |
| **yellow** | ready to arm, waiting for a command |
| **blue** | heard "Jatayu", listening for the command |
| blue blinking | understood, waiting for "confirm" |
| green flash | command accepted |
| red quick flash | command refused or not understood |
| amber blinking | 10 s countdown before take-off, step back |
| **green** | armed and flying |
| rainbow | mission finished |
| red blinking after a mission | the mission was stopped (error or radio kill switch) |

## What you can say

"Jatayu" ... then one of:

- "start the mission": the final mission (whole field)
- "start mission 4 by 2": zigzag over a grid, **first number = length (forward), second = width (to the right)**, lanes
  1 m apart, so 2 wide = 3 lanes, 4 wide = 5 lanes
- "start test mission square 2 by 2": fly the rectangle forward, right, back, left, home, nose first, stopping at every corner
- "start hover test": take off, hover 20 s, land
- then "confirm" (or "cancel"). Nothing starts without "confirm", and nothing starts unless the LEDs are yellow.

Sizes 1 to 10 m. Disarm is **not** a voice command: only the radio button does that.
