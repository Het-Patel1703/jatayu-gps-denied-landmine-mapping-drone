"""
leds.py  -  WS2812B ("NeoPixel") LED strip/ring = the drone's "face".

Colour language (tell the judges!):
  white breathing  = starting up / the flight controller is still getting ready
  RED BLINKING     = NOT ready: flight-controller error, no link, or a problem in flight
  YELLOW steady    = ready to arm, waiting for a command
  BLUE steady      = heard "Jatayu": listening for a command
  blue blinking    = heard a command: say "confirm" (or "cancel")
  green flash      = command accepted
  red quick flash  = command rejected / not understood / not ready
  amber blinking   = countdown before takeoff, STEP BACK
  GREEN steady     = armed and flying (also while scanning)
  green chase      = follow me, this is the safe path
  purple           = obstacle detour
  red flash        = a mine was just confirmed
  rainbow          = mission complete

On a laptop (no LEDs) it just prints, so the same code runs everywhere.
Needs: sudo pip3 install rpi_ws281x adafruit-circuitpython-neopixel
and must run as root (sudo) because it uses the Pi's PWM hardware.
"""
import os
import threading
import time

import config as C

COLOURS = {"off": (0, 0, 0), "white": (120, 120, 120), "amber": (255, 120, 0),
           "blue": (0, 60, 255), "red": (255, 0, 0), "green": (0, 255, 40), "yellow": (255, 190, 0),
           "purple": (160, 0, 255)}


class Leds:
    def __init__(self):
        self.pixels = None
        self._on_pi = os.path.exists("/proc/device-tree/model")
        self._next_try = 0.0
        self._tries = 0
        self._try_init()
        self.mode = "off"
        self.flash_until = 0.0
        self.flash_colour = "red"
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _try_init(self):
        """Start the LED driver. At boot it can fail the first few seconds (log 2026-12-18: the service
        started before the LED driver was usable), so on a Pi the loop keeps trying every 3 s."""
        self._tries += 1
        try:
            import board
            import neopixel
            pin = getattr(board, C.LED_PIN_NAME)
            self.pixels = neopixel.NeoPixel(pin, C.LED_COUNT,
                                            brightness=C.LED_BRIGHTNESS,
                                            auto_write=False)
            if self._tries > 1:
                print(f"[leds] LED hardware started on try {self._tries}")
        except Exception as e:                     # not on a Pi, or no sudo, or too early in the boot
            self.pixels = None
            if self._tries == 1:
                print(f"[leds] no LED hardware yet ({e.__class__.__name__}: {e})"
                      + (" - will keep trying" if self._on_pi else " - printing instead"))
        self._next_try = time.time() + 3.0

    def set(self, mode):
        if mode != self.mode:
            print(f"[leds] {mode}")
        self.mode = mode

    def flash(self, colour, seconds=0.8):
        """A short quick blink in colour that overrides the mode, then the mode resumes."""
        print(f"[leds] FLASH {colour}")
        self.flash_colour = colour
        self.flash_until = time.time() + seconds

    def flash_red(self, seconds=0.6):
        self.flash("red", seconds)

    def _fill(self, rgb):
        if self.pixels is not None:
            self.pixels.fill(rgb)
            self.pixels.show()

    def _loop(self):
        k = 0
        while self._running:
            k += 1
            t = time.time()
            if self.pixels is None and self._on_pi and t >= self._next_try and self._tries < 200:
                self._try_init()
            if t < self.flash_until:
                self._fill(COLOURS[self.flash_colour] if k % 2 else COLOURS["off"])
            elif self.mode == "red_blink":
                self._fill(COLOURS["red"] if k % 6 < 3 else COLOURS["off"])
            elif self.mode == "blue_blink":
                self._fill(COLOURS["blue"] if k % 6 < 3 else COLOURS["off"])
            elif self.mode == "amber_blink":
                self._fill(COLOURS["amber"] if k % 4 < 2 else COLOURS["off"])
            elif self.mode == "white_breathe":
                level = abs((k % 20) - 10) / 10
                self._fill(tuple(int(c * level) for c in COLOURS["white"]))
            elif self.mode == "rainbow" and self.pixels is not None:
                for i in range(C.LED_COUNT):
                    h = (i * 256 // C.LED_COUNT + k * 8) % 256
                    self.pixels[i] = _wheel(h)
                self.pixels.show()
            elif self.mode == "green_chase" and self.pixels is not None:
                for i in range(C.LED_COUNT):          # "running" lights = follow
                    on = (i - k) % 4 == 0
                    self.pixels[i] = COLOURS["green"] if on else (0, 40, 0)
                self.pixels.show()
            else:
                self._fill(COLOURS.get(self.mode, COLOURS["off"]))
            time.sleep(0.1)

    def close(self):
        self._running = False
        time.sleep(0.2)
        self._fill(COLOURS["off"])
        if self.pixels is not None:                # let go of the pin so another program can use it
            try:
                self.pixels.deinit()
            except Exception:
                pass


def _wheel(pos):
    if pos < 85:
        return (255 - pos * 3, pos * 3, 0)
    if pos < 170:
        pos -= 85
        return (0, 255 - pos * 3, pos * 3)
    pos -= 170
    return (pos * 3, 0, 255 - pos * 3)
