"""
rf_kill.py  -  the radio EMERGENCY STOP.

Ground station: ESP32-C3 + button + FS1000A 433 MHz transmitter
                (hardware/esp32_kill_transmitter/esp32_kill_transmitter.ino)
Drone:          XY-MK-5V 433 MHz receiver -> one Raspberry Pi GPIO (through a voltage
                divider) -> this file -> drone.force_disarm()

433 MHz modules are "dumb": they pass on every bit of noise and have no addresses.
So the message is protected like this:
  * Manchester coding (the signal is never "stuck" high or low, so the receiver's
    automatic gain does not drift),
  * a long preamble so the receiver settles, then a 2-byte sync word,
  * a secret KEY byte (config.RF_KEY, same number in the ESP32 sketch),
  * a CRC-8 over key+command+counter,
  * the transmitter repeats the frame ~10 times a second, for 2 s after a click.
A frame that is damaged or not ours is thrown away. Random noise never passes
(tested: see tools/test_rf_kill.py).

Frame on the air (1 kbit/s, bit = 1 ms, each bit sent as two 0.5 ms halves):
    24 x '1'   preamble
    0x2D 0xD4  sync
    KEY  CMD  SEQ  CRC8        (CRC-8, polynomial 0x07, over KEY CMD SEQ)
    '1' '1'    trailer, then the line goes LOW (idle)
Manchester: bit 1 = LOW then HIGH, bit 0 = HIGH then LOW.
CMD 0x4B = KILL (disarm now), CMD 0x21 = ALIVE (sent once a second so the drone
knows the link works).
"""
import threading
import time

CMD_KILL = 0x4B
CMD_ALIVE = 0x21
SYNC = (0x2D, 0xD4)
PREAMBLE_BITS = 24
BIT_US = 1000


def crc8(data, poly=0x07):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def frame_bytes(cmd, seq, key):
    body = [key & 0xFF, cmd & 0xFF, seq & 0xFF]
    return list(SYNC) + body + [crc8(body)]


def frame_halfbits(cmd, seq, key):
    """The transmitter's half-bit levels (0/1), preamble to trailer."""
    bits = [1] * PREAMBLE_BITS
    for byte in frame_bytes(cmd, seq, key):
        bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
    bits += [1, 1]
    half = []
    for b in bits:
        half += [0, 1] if b else [1, 0]
    return half


def frame_edges(cmd, seq, key, start_us=0, half_us=BIT_US // 2, idle_level=0):
    """(tick_us, new_level) for every edge of one frame, as a receiver would see them,
    including the final drop to idle."""
    edges, t, level = [], start_us, idle_level
    for h in frame_halfbits(cmd, seq, key):
        if h != level:
            edges.append((t, h))
            level = h
        t += half_us
    if level != idle_level:
        edges.append((t, idle_level))
    return edges, t


class RfDecoder:
    """Turns receiver edges (tick in microseconds, new level) into frames."""

    def __init__(self, on_frame, key, half_us=BIT_US // 2):
        self.on_frame = on_frame
        self.key = key & 0xFF
        self.half = half_us
        self._lock = threading.Lock()
        self._chunk = []           # half-bit levels of the current burst
        self._last_tick = None

    # -- input -----------------------------------------------------------
    def feed(self, tick, level):
        with self._lock:
            if self._last_tick is not None:
                dt = (tick - self._last_tick) & 0xFFFFFFFF      # pigpio ticks wrap at 2^32
                n = dt / self.half
                prev_level = 1 - level
                if 0.5 <= n < 1.5:
                    self._chunk.append(prev_level)
                elif 1.5 <= n < 2.5:
                    self._chunk += [prev_level, prev_level]
                else:
                    self._flush()          # idle gap or noise: the burst is over
                if len(self._chunk) > 400:
                    self._chunk = []
            self._last_tick = tick

    def poll(self, now_tick):
        """Call every few ms: closes a burst after silence (the last edge of a frame
        is followed by nothing, so nothing else would end it)."""
        with self._lock:
            if self._chunk and self._last_tick is not None:
                if ((now_tick - self._last_tick) & 0xFFFFFFFF) > 4 * self.half:
                    self._flush()

    # -- decoding ----------------------------------------------------------
    def _flush(self):
        chunk, self._chunk = self._chunk, []
        if len(chunk) >= 2 * (16 + 32):
            frame = self._decode(chunk)
            if frame:
                self.on_frame(*frame)

    def _decode(self, chunk):
        for phase in (0, 1):
            bits = []
            for i in range(phase, len(chunk) - 1, 2):
                pair = (chunk[i], chunk[i + 1])
                bits.append(1 if pair == (0, 1) else 0 if pair == (1, 0) else None)
            sync = [(SYNC[0] >> i) & 1 for i in range(7, -1, -1)] + \
                   [(SYNC[1] >> i) & 1 for i in range(7, -1, -1)]
            for s in range(len(bits) - 16 - 32 + 1):
                if bits[s:s + 16] != sync:
                    continue
                body = bits[s + 16:s + 16 + 32]
                if None in body:
                    continue
                data = [sum(body[8 * k + j] << (7 - j) for j in range(8)) for k in range(4)]
                key, cmd, seq, crc = data
                if crc == crc8(data[:3]) and key == self.key and cmd in (CMD_KILL, CMD_ALIVE):
                    return cmd, seq
        return None


class RfKillReceiver:
    """Listens on one GPIO (via pigpio) and calls on_kill() the moment a valid KILL
    frame arrives. Also remembers when the last ALIVE frame was heard."""

    def __init__(self, on_kill, key, log=print, now=time.monotonic):
        self.on_kill = on_kill
        self.log = log
        self.now = now
        self.decoder = RfDecoder(self._frame, key)
        self.kills = 0
        self.alives = 0
        self.last_alive = None
        self.last_kill = None
        self._pi = None
        self._cb = None
        self._running = False
        self._tick_now = None

    def _frame(self, cmd, seq):
        t = self.now()
        if cmd == CMD_KILL:
            self.kills += 1
            self.last_kill = t
            self.log(f"[rf] KILL frame received (counter {seq})")
            self.on_kill()
        else:
            self.alives += 1
            self.last_alive = t

    def alive_age(self):
        """Seconds since the last ALIVE or KILL frame, or None if never heard."""
        heard = [t for t in (self.last_alive, self.last_kill) if t is not None]
        return None if not heard else self.now() - max(heard)

    # -- real hardware ----------------------------------------------------------
    def start(self, pin, glitch_us=150):
        """Listen on `pin`. Uses the pigpio daemon if it runs; otherwise lgpio (the Raspberry Pi OS
        'trixie' release no longer ships the pigpio daemon)."""
        pi = None
        try:
            import pigpio                   # not on the laptop: raises ImportError there
            pi = pigpio.pi()
            if not pi.connected:
                pi = None
        except Exception:
            pi = None
        if pi is not None:
            pi.set_mode(pin, pigpio.INPUT)
            pi.set_pull_up_down(pin, pigpio.PUD_OFF)
            pi.set_glitch_filter(pin, glitch_us)      # ignore pulses shorter than this (noise)
            self._pi = pi
            self._tick_now = pi.get_current_tick
            self._cb = pi.callback(pin, pigpio.EITHER_EDGE, lambda g, level, tick: self._edge(level, tick))
            backend = "pigpio"
        else:
            import lgpio                    # raises ImportError if neither is installed
            h = lgpio.gpiochip_open(0)
            lgpio.gpio_claim_alert(h, pin, lgpio.BOTH_EDGES)
            try:
                lgpio.gpio_set_debounce_micros(h, pin, glitch_us)
            except Exception:
                pass
            self._lg, self._lg_h = lgpio, h
            self._last_edge = (0, time.monotonic())

            def on_edge(chip, gpio, level, ts_ns):
                tick = (int(ts_ns) // 1000) & 0xFFFFFFFF
                self._last_edge = (tick, time.monotonic())
                self._edge(level, tick)

            self._cb = lgpio.callback(h, pin, lgpio.BOTH_EDGES, on_edge)

            def tick_now():                 # time of the last edge + the time since we saw it
                tick, seen = self._last_edge
                return (tick + int((time.monotonic() - seen) * 1e6)) & 0xFFFFFFFF
            self._tick_now = tick_now
            backend = "lgpio"
        self._running = True
        threading.Thread(target=self._poller, daemon=True).start()
        self.log(f"[rf] kill-switch receiver listening on GPIO{pin} ({backend})")
    def _edge(self, level, tick):
        if level in (0, 1):
            self.decoder.feed(tick, level)

    def _poller(self):
        while self._running:
            self.decoder.poll(self._tick_now())
            time.sleep(0.004)

    def stop(self):
        self._running = False
        if self._cb is not None:
            self._cb.cancel()
        if self._pi is not None:
            self._pi.stop()
        if getattr(self, "_lg", None) is not None:
            try:
                self._lg.gpiochip_close(self._lg_h)
            except Exception:
                pass
