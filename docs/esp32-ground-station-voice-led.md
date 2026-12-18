# ESP32-C3 ground station, voice and LED notes

## ESP32-C3 ground station (laptop COM13)
- Sketch: `code/hardware/esp32_kill_transmitter/esp32_kill_transmitter.ino` + `sound_trigger.h`.
- Build/upload with Arduino CLI (1.5.1): FQBN `esp32:esp32:esp32c3:CDCOnBoot=cdc` (esp32 core 3.2.0 installed).
  Example: `arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc <sketch folder>` then
  `arduino-cli upload -p COM13 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc <sketch folder>`.
  Serial monitor 115200 baud. Port numbers change per PC: check `arduino-cli board list` (VID 303A PID 1001).
- Wiring (see `code/deploy/esp32_ground_station.svg`): INMP441 VDD 3V3, GND, L/R GND, SCK GPIO6, WS GPIO7, SD GPIO10;
  buzzer + GPIO3 / - GND; FS1000A DATA GPIO5, VCC 5V pin, GND; 17.3 cm wire antenna on ANT; BOOT button = GPIO9;
  GPIO4-to-GND touch = kill; onboard LED GPIO8 (active low).
- Behaviour: say "Jatayu" (wake sound 350-2200 ms with >=2 peaks) -> LED glows 4 s + beep (wake window 5 s) -> a short loud
  "off"/"stop" (>=120 ms) = KILL. **Test mode by default after every reset**: it beeps/prints `>>> HEARD "JATAYU"` /
  `>>> HEARD "OFF / STOP"` / `>>> DISARM signal would be sent now (TEST MODE...)` but sends nothing. Serial letters:
  `A` arm voice kill, `D` test mode, `M` mic level bar, `K` send kill now. **BOOT always sends a real kill.**
- It detects loud-sound SHAPE, not words (ordinary loud talk can trigger it). `MIN_LEVEL` 2500, `RATIO` 5, `FLOOR_MAX` 300 in
  `sound_trigger.h`; the team's speech reads 5000-30000, a quiet room 6-17.
- The Pi does NOT listen to this radio (RF_KILL_ENABLED False), so a KILL from it currently affects nothing on the drone.

## Pi voice stack
- `jatayu.py` (launcher) + `voice.py` (parse, dialog, Vosk, `ArecordAudio` 48 kHz -> 16 kHz, right channel) +
  `status_led.py`/`leds.py`. Config in `config.py`: `VOICE_*`, `MISSION_LENGTH_M/WIDTH_M` (8, 8),
  `VOICE_START_NEEDS_CONFIRM` (False), `VOICE_WAKE_ALIASES`, `LED_PIN_NAME "D12"`, `LED_COUNT 8`, `LED_BRIGHTNESS 0.6`.
- Mic diagnostics: record `arecord -D hw:CARD=sndrpigooglevoi,DEV=0 -c 2 -f S32_LE -r 48000 -d 5 /tmp/x.raw`; the mic is on the
  right channel (left RMS 0). A clip peaked at 32768 at close range (gain 1.0), so do not raise `VOICE_GAIN`.
- The model does not know "Jatayu"; heard as "the day you", "the guy you", "joe di you", "get i you" ... (aliases joined
  without spaces). Unsolved: reliable wake word (see `03_CURRENT_STATE_AND_NEXT_STEPS.md`).
- LEDs failed to start at boot (RuntimeError) while working later: `leds.py` now retries every 3 s; verify after reboot.
