/*
  Ground-station EMERGENCY STOP button  (ESP32-C3 + FS1000A 433 MHz transmitter)

  Click the button  -> the drone's Raspberry Pi receives the radio message and disarms
                       the motors at once (the drone will fall - use it only to save
                       people or property).
  Idle              -> sends a short "ALIVE" message once a second, so the drone can check
                       the link works before take-off.

  Wiring (ESP32-C3 board)            see deploy/RF_KILL_SWITCH.md
    FS1000A  DATA -> GPIO5
    FS1000A  VCC  -> 5V pin  (3.3V also works, shorter range)
    FS1000A  GND  -> GND
    Button        -> GPIO4 and GND   (internal pull-up is used)
    Antenna       -> 17.3 cm of plain wire on the FS1000A ANT pad, straight up

  The message format is described in rf_kill.py (same folder tree): Manchester coded,
  1 kbit/s, preamble + sync + KEY + CMD + counter + CRC-8. KEY must equal config.RF_KEY.
*/
/*
  Ground-station EMERGENCY STOP  (ESP32-C3 + FS1000A 433 MHz transmitter + INMP441 microphone)

  Three ways to send KILL (the drone's Raspberry Pi then disarms the motors at once; the drone
  will fall - use it only to save people or property):
    1. say "Jatayu" (LED glows steadily = listening, 5 s)  then "off" or "stop"
    2. press the BOOT button on the board (GPIO9), or touch a wire from GPIO4 to GND
    3. send the letter K over the USB serial port (for a laptop program)
  Idle: a short LED blink and an "ALIVE" radio message once a second, so the drone can check the
  link works before take-off.

  The sound trigger does NOT understand words, only the shape of loud sounds (see sound_trigger.h).
  Ordinary talk next to the microphone can trigger it. Tune MIN_LEVEL there on the bench, and
  never rely on it alone.

  Wiring (ESP32-C3 board)            see deploy/WIRING.md
    FS1000A  DATA -> GPIO5          FS1000A VCC -> 5V pin    FS1000A GND -> GND
    INMP441  SCK -> GPIO6   WS -> GPIO7   SD -> GPIO10   VDD -> 3V3   GND and L/R -> GND
    Buzzer   + -> GPIO3, other leg -> GND  (small active or passive buzzer, under about 20 mA)
    Antenna  -> 17.3 cm of plain wire on the FS1000A ANT pad, straight up

  TEST MODE (default after every reset): the voice only beeps and prints in the serial monitor
  (115200 baud); the radio KILL is NOT sent. Type A to arm the voice kill, D for test mode,
  M for a live microphone level meter, K to kill now.
  Buzzer: 2 beeps at power-on, 1 beep = heard "Jatayu", siren = "off/stop" (and while KILL is sent).

  The radio message format is described in rf_kill.py: Manchester coded, 1 kbit/s,
  preamble + sync + KEY + CMD + counter + CRC-8. KEY must equal config.RF_KEY.
*/
#include <Arduino.h>
#include "driver/i2s_std.h"
#include "sound_trigger.h"

constexpr int PIN_TX = 5;
constexpr int PIN_BUTTON = 4;            // touch a wire to GND
constexpr int PIN_BOOT = 9;              // the BOOT button on the board
constexpr int PIN_LED = 8;               // many ESP32-C3 boards have an LED here (lit when LOW)
constexpr int PIN_BUZZER = 3;            // buzzer + leg (other leg to GND)
constexpr int PIN_I2S_BCLK = 6, PIN_I2S_WS = 7, PIN_I2S_DIN = 10;
constexpr uint8_t KEY = 0xA7;            // = config.RF_KEY on the Raspberry Pi
constexpr uint8_t CMD_KILL = 0x4B;
constexpr uint8_t CMD_ALIVE = 0x21;
constexpr uint32_t HALF_US = 500;        // half of one 1 ms bit
constexpr int PREAMBLE_BITS = 24;
constexpr uint32_t KILL_SECONDS_MS = 2000;   // keep sending KILL this long after a click

constexpr uint8_t crc8(const uint8_t* d, size_t n) {
  uint8_t crc = 0;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}
// Compile-time check against the Python version (tools/test_rf_kill.py): the CRC of
// KEY=A7 CMD=4B SEQ=01 must be 0x95. If this fails the two sides would not understand each other.
constexpr uint8_t TEST_BODY[3] = {0xA7, 0x4B, 0x01};
static_assert(crc8(TEST_BODY, 3) == 0x95, "CRC-8 differs from rf_kill.py");

static uint8_t half[400];
static int halfCount;

static void addBit(int bit) {            // Manchester: 1 = LOW,HIGH   0 = HIGH,LOW
  half[halfCount++] = bit ? 0 : 1;
  half[halfCount++] = bit ? 1 : 0;
}
static void addByte(uint8_t v) {
  for (int i = 7; i >= 0; i--) addBit((v >> i) & 1);
}

static void sendFrame(uint8_t cmd, uint8_t seq) {
  halfCount = 0;
  for (int i = 0; i < PREAMBLE_BITS; i++) addBit(1);
  addByte(0x2D);
  addByte(0xD4);
  uint8_t body[3] = {KEY, cmd, seq};
  for (int i = 0; i < 3; i++) addByte(body[i]);
  addByte(crc8(body, 3));
  addBit(1);
  addBit(1);
  digitalWrite(PIN_TX, LOW);
  uint32_t t = micros();
  for (int i = 0; i < halfCount; i++) {
    digitalWrite(PIN_TX, half[i]);
    t += HALF_US;
    while ((int32_t)(micros() - t) < 0) {}
  }
  digitalWrite(PIN_TX, LOW);             // idle = transmitter silent
}

static uint8_t seq = 0;
static uint32_t killUntil = 0;
static uint32_t lastAlive = 0;
static bool wasPressed = false;
static i2s_chan_handle_t rxChan = nullptr;
static snd::Trigger trig;
static int32_t raw[snd::FRAME];
static int16_t pcm[snd::FRAME];
static size_t rawFill = 0;               // bytes of the current frame already read
static bool micOk = false;
static uint32_t listenUntil = 0;         // LED glows steadily until then

static bool voiceArmed = false;          // false = TEST MODE: the voice only beeps and prints, no radio KILL
static bool meterOn = false;             // serial 'M': print the microphone level
static uint32_t buzzUntil = 0, dryUntil = 0;

static void led(bool on) { digitalWrite(PIN_LED, on ? LOW : HIGH); }
static void buzz(int hz, uint32_t ms) { tone(PIN_BUZZER, hz); buzzUntil = millis() + ms; }
static void buzzService(uint32_t now) {
  if (dryUntil && (int32_t)(dryUntil - now) > 0) {         // test-mode "would disarm": rising-falling siren
    tone(PIN_BUZZER, ((now / 120) & 1) ? 2600 : 1800);
    buzzUntil = 0;
  } else if (dryUntil) {
    dryUntil = 0;
    noTone(PIN_BUZZER);
  } else if (buzzUntil && (int32_t)(buzzUntil - now) <= 0) {
    buzzUntil = 0;
    noTone(PIN_BUZZER);
  }
}

static void micBegin() {
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  cc.dma_desc_num = 8;                   // 8 x 20 ms of sound can wait while a radio frame is sent
  cc.dma_frame_num = snd::FRAME;
  if (i2s_new_channel(&cc, nullptr, &rxChan) != ESP_OK) return;
  i2s_std_config_t sc = {};
  sc.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000);
  sc.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO);
  sc.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;           // L/R pin to GND = left channel
  sc.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  sc.gpio_cfg.bclk = (gpio_num_t)PIN_I2S_BCLK;
  sc.gpio_cfg.ws = (gpio_num_t)PIN_I2S_WS;
  sc.gpio_cfg.dout = I2S_GPIO_UNUSED;
  sc.gpio_cfg.din = (gpio_num_t)PIN_I2S_DIN;
  if (i2s_channel_init_std_mode(rxChan, &sc) != ESP_OK) return;
  if (i2s_channel_enable(rxChan) != ESP_OK) return;
  micOk = true;
}

// Reads whatever sound is waiting. Returns true when one full 20 ms frame is in pcm[].
static bool readFrame() {
  if (!micOk) return false;
  size_t got = 0;
  uint8_t* p = (uint8_t*)raw;
  i2s_channel_read(rxChan, p + rawFill, sizeof(raw) - rawFill, &got, 0);
  rawFill += got;
  if (rawFill < sizeof(raw)) return false;
  rawFill = 0;
  for (int i = 0; i < snd::FRAME; i++) pcm[i] = (int16_t)(raw[i] >> 16);   // INMP441: 24 bit, left-justified
  return true;
}

static void startKill(const char* why) {
  Serial.printf("KILL (%s) - sending\n", why);
  killUntil = millis() + KILL_SECONDS_MS;
  listenUntil = 0;
  trig.clearWindow();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TX, OUTPUT);
  digitalWrite(PIN_TX, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  led(false);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  tone(PIN_BUZZER, 2200); delay(80); noTone(PIN_BUZZER); delay(80);     // two beeps = switched on
  tone(PIN_BUZZER, 2200); delay(80); noTone(PIN_BUZZER);
  micBegin();
  Serial.printf("Emergency-stop transmitter ready. Microphone %s.\n", micOk ? "started" : "NOT started");
  Serial.println("TEST MODE: the voice only beeps and prints; it does NOT send the radio KILL. BOOT button and K always do.");
  Serial.println("Type in the serial monitor:  A = arm voice kill   D = back to test mode   M = show mic level   K = kill now   ? = help");
  Serial.println("Say 'Jatayu' (one beep) then 'off' or 'stop' (siren). Measuring background noise for 1.5 s ...");
}

void loop() {
  uint32_t now = millis();
  buzzService(now);

  // --- buttons and serial -------------------------------------------------------------
  bool pressed = digitalRead(PIN_BUTTON) == LOW || digitalRead(PIN_BOOT) == LOW;
  if (pressed) {
    delay(15);                                             // debounce
    pressed = digitalRead(PIN_BUTTON) == LOW || digitalRead(PIN_BOOT) == LOW;
  }
  if (pressed) {
    if (!wasPressed) startKill("button");
    killUntil = now + KILL_SECONDS_MS;                     // held = keeps sending
  }
  wasPressed = pressed;
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'K' || c == 'k') startKill("serial");
    else if (c == 'A' || c == 'a') { voiceArmed = true; Serial.println("VOICE KILL ARMED: 'Jatayu' then 'off' now sends the real radio KILL."); buzz(1500, 400); }
    else if (c == 'D' || c == 'd') { voiceArmed = false; Serial.println("TEST MODE: voice only beeps and prints."); }
    else if (c == 'M' || c == 'm') { meterOn = !meterOn; Serial.printf("level meter %s\n", meterOn ? "ON" : "OFF"); }
    else if (c == '?') Serial.println("A = arm voice kill, D = test mode, M = mic level meter, K = kill now");
  }

  // --- sound ----------------------------------------------------------------------------
  bool killing = (int32_t)(killUntil - now) > 0;
  int frames = 0;
  while (readFrame() && frames++ < 20) {                   // always drain, so sound never piles up
    if (killing) continue;
    bool wasReady = trig.ready;
    snd::Result r = trig.frame(pcm);
    if (!wasReady && trig.ready) {
      Serial.printf("Background level %.0f. Sound trigger %s (needs a sound louder than %.0f).\n", trig.floorLevel,
                    trig.voiceOk() ? "ON" : "OFF (too noisy here; BOOT button still works)",
                    fmaxf(trig.floorLevel * snd::RATIO, snd::MIN_LEVEL));
    }
    if (meterOn && trig.ready && (trig.t % 5) == 0) {
      int bars = (int)(trig.prev / 100.0f); if (bars > 40) bars = 40;
      char bar[42]; for (int i = 0; i < bars; i++) bar[i] = '#'; bar[bars] = 0;
      Serial.printf("level %5.0f (needs %5.0f) %s\n", trig.prev, fmaxf(trig.floorLevel * snd::RATIO, snd::MIN_LEVEL), bar);
    }
    if (r == snd::WAKE) {
      Serial.printf(">>> HEARD \"JATAYU\" (wake): sound %d ms, %d peaks, level %.0f -> listening 5 s, say off / stop\n",
                    trig.lastDurMs, trig.lastSyll, trig.lastPeak);
      listenUntil = now + snd::WINDOW_MS;
      buzz(2400, 150);
    } else if (r == snd::KILL) {
      Serial.printf(">>> HEARD \"OFF / STOP\": sound %d ms, level %.0f\n", trig.lastDurMs, trig.lastPeak);
      if (voiceArmed) {
        startKill("voice");
        killing = true;
      } else {
        Serial.println(">>> DISARM signal would be sent now (TEST MODE: nothing was transmitted. Type A to arm.)");
        dryUntil = now + 1500;
        listenUntil = 0;
      }
    } else if (trig.lastWasIgnored) {
      Serial.printf("ignored sound: %d ms, %d peaks, level %.0f\n", trig.lastDurMs, trig.lastSyll, trig.lastPeak);
      trig.lastWasIgnored = false;
    }
  }
  if (listenUntil && (int32_t)(listenUntil - now) <= 0) { listenUntil = 0; Serial.println("listening window ended"); }

  // --- radio + LED --------------------------------------------------------------------
  if (killing) {
    static bool flip = false;
    flip = !flip;
    led(flip);                                             // fast blinking while KILL is sent
    tone(PIN_BUZZER, flip ? 2600 : 1800);                  // distress siren while KILL is sent
    buzzUntil = millis() + 200;
    sendFrame(CMD_KILL, seq++);
    delay(25);
  } else {
    led(listenUntil != 0);                                 // steady glow = listening for "off"
    if (now - lastAlive >= 1000) {
      lastAlive = now;
      sendFrame(CMD_ALIVE, seq++);
      led(listenUntil == 0);                               // short blink = link message sent
      delay(20);
      led(listenUntil != 0);
    }
  }
}