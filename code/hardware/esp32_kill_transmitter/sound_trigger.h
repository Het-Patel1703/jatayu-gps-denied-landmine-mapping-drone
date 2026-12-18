// sound_trigger.h  -  "Jatayu ... off" detector for the ground-station ESP32-C3.
//
// IMPORTANT: this does NOT recognise words. It looks at the SHAPE of loud sounds:
//   WAKE  = one loud sound lasting WAKE_MIN_MS..WAKE_MAX_MS with at least 2 loudness peaks
//           ("Ja-ta-yu" has that shape; so do many other words)
//   KILL  = then, within WINDOW_MS, any loud sound lasting at least KILL_MIN_MS ("off", "stop")
// "Loud" means well above the background noise AND above MIN_LEVEL, so you have to speak up
// close to the microphone. Same logic as the Python prototype that was tested on synthesised speech.
#pragma once
#include <math.h>
#include <stdint.h>

namespace snd {
constexpr int FRAME = 320;                 // samples per frame: 20 ms at 16 kHz
constexpr int FRAME_MS = 20;
constexpr float RATIO = 5.0f;              // loud = this many times the background level ...
constexpr float MIN_LEVEL = 2500.0f;       // ... and at least this (16-bit units). Measured: your speech at the mic reads 5000-30000, quiet room 6-17. RAISE if talk triggers it.
constexpr float FLOOR_MAX = 300.0f;        // background louder than this: sound trigger switched off
constexpr int HANG = 7;                    // frames of quiet that end a sound (140 ms)
constexpr int WAKE_MIN_MS = 350, WAKE_MAX_MS = 2200, WAKE_SYLL = 2;   // measured: "Jatayu" said slowly lasts 1.2-1.5 s
constexpr int DEAD_MS = 250;               // ignore sound right after the wake word
constexpr int WINDOW_MS = 5000;            // time to say "off" after the wake word
constexpr int KILL_MIN_MS = 120;
constexpr int WARMUP_FRAMES = 50;           // first second after power-on is ignored (microphone settling)
constexpr int CALIB_FRAMES = 75;           // 1.5 s of background measured at start-up

enum Result { NONE = 0, WAKE = 1, KILL = 2 };

struct Trigger {
  float dc = 0, floorLevel = 0, prev = 0;
  float calib[CALIB_FRAMES];
  int ncal = 0;
  bool ready = false;
  uint32_t t = 0, windowUntil = 0, deadUntil = 0;
  bool inSeg = false, high = false;
  uint32_t t0 = 0, last = 0;
  float peak = 0;
  int syll = 0, quiet = 0;
  // for the serial log
  int lastDurMs = 0, lastSyll = 0;
  float lastPeak = 0;
  bool lastWasIgnored = false;

  bool voiceOk() const { return ready && floorLevel <= FLOOR_MAX; }
  bool inWindow() const { return windowUntil != 0 && t < windowUntil; }
  void clearWindow() { windowUntil = 0; }

  float level(const int16_t* x) {
    float m = 0;
    for (int i = 0; i < FRAME; i++) m += x[i];
    m /= FRAME;
    if (t == 0) dc = m;                                   // start from the first frame, not from 0
    dc += (m - dc) * 0.05f;
    float s = 0;
    for (int i = 0; i < FRAME; i++) { float d = x[i] - dc; s += d * d; }
    return sqrtf(s / FRAME);
  }

  Result frame(const int16_t* x) {
    float L = level(x);
    t++;
    if (!ready) {
      if (t <= WARMUP_FRAMES) return NONE;
      calib[ncal++] = L;
      if (ncal >= CALIB_FRAMES) {
        for (int i = 1; i < ncal; i++) {                 // insertion sort -> median
          float v = calib[i]; int j = i - 1;
          while (j >= 0 && calib[j] > v) { calib[j + 1] = calib[j]; j--; }
          calib[j + 1] = v;
        }
        floorLevel = calib[ncal / 10];                    // quiet end: a click or voice during start-up must not count
        ready = true;
      }
      return NONE;
    }
    float thrOn = fmaxf(floorLevel * RATIO, MIN_LEVEL), thrOff = thrOn * 0.5f;
    if (!inSeg && L < thrOn) floorLevel += (L - floorLevel) * (L < floorLevel ? 0.1f : 0.002f);
    float env = (L + prev) * 0.5f;
    prev = L;
    if (!voiceOk()) { inSeg = false; return NONE; }
    bool win = inWindow();
    if (!inSeg) {
      if (L > thrOn && t >= deadUntil) { inSeg = true; t0 = last = t; peak = L; syll = 1; high = true; quiet = 0; }
      return NONE;
    }
    if (L > peak) peak = L;
    if (!high && env > 0.7f * peak) { high = true; syll++; }
    else if (high && env < 0.45f * peak) high = false;
    if (L >= thrOff) { last = t; quiet = 0; } else quiet++;
    int dur = (int)(last - t0 + 1) * FRAME_MS;
    lastDurMs = dur; lastSyll = syll; lastPeak = peak;
    if (win && dur >= KILL_MIN_MS) {                      // "off": act at once, do not wait for the word to end
      inSeg = false; windowUntil = 0; deadUntil = t + 100;
      return KILL;
    }
    if (quiet >= HANG) {
      inSeg = false;
      if (!win && dur >= WAKE_MIN_MS && dur <= WAKE_MAX_MS && syll >= WAKE_SYLL) {
        windowUntil = t + WINDOW_MS / FRAME_MS;
        deadUntil = t + DEAD_MS / FRAME_MS;
        lastWasIgnored = false;
        return WAKE;
      }
      lastWasIgnored = true;
    }
    return NONE;
  }
};
}  // namespace snd
