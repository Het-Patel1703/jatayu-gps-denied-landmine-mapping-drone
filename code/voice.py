"""
voice.py  -  "Jatayu, start the mission".

Parts (all testable on a laptop without a microphone):
  parse_command(words)   words -> a Command (what the person wants)
  find_wake(words)       where the wake word "Jatayu" is (sound-alikes allowed)
  VoiceDialog            wake word -> command -> "confirm" -> start, with time-outs
  ArecordAudio/WavAudio  where the sound comes from (INMP441 microphone / a .wav file)
  VoskListener           offline speech-to-text that feeds the dialog

What you can say (after "Jatayu"):
  "start the mission"                          the final mission (whole field)
  "start test mission square 2 by 2"           fly the sides of a rectangle, length 2 m x width 2 m
  "start mission 4 by 2"                       zigzag over a grid: FIRST number = length (forward),
                                               SECOND = width (to the right); lanes 1 m apart
  "start hover test"                           take off, hover 20 s, land
  "confirm" / "yes"                            (after the LED blinks blue) go ahead
  "cancel" / "no"                              forget it
Nothing starts without "confirm". Numbers 1 to 10 ("two by two", "4 by 4", "2x2").
"""
import difflib
import json
import re
import threading
import time
from dataclasses import dataclass

import config as C

NUMBER_WORDS = {"zero": 0, "one": 1, "two": 2, "three": 3, "four": 4, "five": 5, "six": 6,
                "seven": 7, "eight": 8, "nine": 9, "ten": 10}
HOMOPHONES = {"won": 1, "to": 2, "too": 2, "for": 4, "fore": 4, "ate": 8}      # only next to a "by"
SEPARATORS = {"by", "buy", "bye", "x", "times", "cross", "into"}
START_WORDS = {"start", "begin", "run", "launch", "fly", "go", "starts", "starting"}
CONFIRM_WORDS = {"confirm", "confirmed", "yes", "yeah", "affirmative", "proceed",
                 "conform", "conformed", "conforms", "form", "firm"}   # how Vosk heard "confirm" on the Pi mic
CANCEL_WORDS = {"cancel", "no", "negative", "abort", "nevermind"}


@dataclass
class Command:
    kind: str            # ultimate / full / square / zigzag / hover / cancel / confirm
    length: float = 0.0
    width: float = 0.0
    text: str = ""

    def describe(self):
        if self.kind == "ultimate":
            return f"THE MISSION: zigzag over the {self.length:g} m x {self.width:g} m grid, camera recording"
        if self.kind == "full":
            return "the final mission (whole field)"
        if self.kind == "square":
            return f"test mission: rectangle {self.length:g} m long x {self.width:g} m wide"
        if self.kind == "zigzag":
            return f"zigzag over a grid {self.length:g} m long x {self.width:g} m wide"
        if self.kind == "hover":
            return "hover test (take off, hover 20 s, land)"
        return self.kind


def normalize(text):
    text = text.lower().replace("-", " ")
    text = re.sub(r"(\d+)\s*[x×]\s*(\d+)", r"\1 by \2", text)           # 2x2 -> 2 by 2
    return re.findall(r"[a-z]+|\d+", text)


def _number(tok, strict):
    if tok.isdigit():
        return int(tok)
    if tok in NUMBER_WORDS:
        return NUMBER_WORDS[tok]
    if not strict and tok in HOMOPHONES:
        return HOMOPHONES[tok]
    return None


def find_numbers(words):
    """(first, second) from '<n> by <m>' or '<n> <m>', or None."""
    for i in range(len(words) - 1):
        a = _number(words[i], strict=False)
        if a is None:
            continue
        if words[i + 1] in SEPARATORS and i + 2 < len(words):
            b = _number(words[i + 2], strict=False)
            if b is not None:
                return a, b
        b = _number(words[i + 1], strict=True)
        if b is not None and _number(words[i], strict=True) is not None:
            return a, b
    return None


def parse_command(words):
    """List of words (after the wake word) -> Command or None."""
    words = list(words)
    if not words:
        return None
    w = set(words)
    if w & CANCEL_WORDS:
        return Command("cancel", text=" ".join(words))
    nums = find_numbers(words)
    started = bool(w & START_WORDS) or "test" in w
    if "hover" in w and started:
        return Command("hover", text=" ".join(words))
    if ("square" in w or "rectangle" in w) and started:
        a, b = nums if nums else (2, 2)
        return _sized("square", a, b, words)
    if nums and started and (w & {"mission", "zigzag", "grid", "scan", "pattern", "test"}):
        return _sized("zigzag", nums[0], nums[1], words)
    if "final" in w and "mission" in w and started and not nums:
        return Command("full", text=" ".join(words))           # the whole-field competition mission
    if started and not nums and not (w & {"hover", "square", "rectangle", "test"}):
        # one word is enough: "start" = the standard mission (config MISSION_LENGTH_M x MISSION_WIDTH_M zigzag)
        return Command("ultimate", float(C.MISSION_LENGTH_M), float(C.MISSION_WIDTH_M), " ".join(words))
    if w & CONFIRM_WORDS:
        return Command("confirm", text=" ".join(words))
    return None


def _sized(kind, a, b, words):
    top = C.VOICE_MAX_GRID_M
    if not (1 <= a <= top and 1 <= b <= top):
        return Command("too_big", a, b, " ".join(words))
    return Command(kind, float(a), float(b), " ".join(words))


def find_wake(words):
    """Index just after the wake word in `words`, or None. Sound-alikes are accepted:
    speech recognisers do not know the word "Jatayu"."""
    wake = C.VOICE_WAKE_WORD
    for i in range(len(words)):
        best, best_n = 0.0, 0
        for n in (1, 2, 3):                       # the word may come out split: "jata you"
            if i + n > len(words):
                continue
            joined = "".join(words[i:i + n])
            score = 1.0 if joined in C.VOICE_WAKE_ALIASES else \
                difflib.SequenceMatcher(None, joined, wake).ratio()
            if score > best:
                best, best_n = score, n
        if best >= C.VOICE_WAKE_MATCH:
            return i + best_n
    return None


class VoiceDialog:
    """wake word -> (command) -> confirm. Callbacks: on_wake(), on_heard(cmd), on_confirmed(cmd),
    on_reject(reason), on_idle()."""

    IDLE, LISTENING, CONFIRM = "idle", "listening", "confirm"

    def __init__(self, on_wake, on_heard, on_confirmed, on_reject, on_idle,
                 clock=time.monotonic, listen_s=None, confirm_s=None):
        self.on_wake, self.on_heard, self.on_confirmed = on_wake, on_heard, on_confirmed
        self.on_reject, self.on_idle = on_reject, on_idle
        self.clock = clock
        self.listen_s = listen_s or C.VOICE_LISTEN_S
        self.confirm_s = confirm_s or C.VOICE_CONFIRM_S
        self.state = self.IDLE
        self.pending = None
        self.deadline = 0.0

    def cancel(self):
        self._idle()

    def _idle(self):
        self.state, self.pending = self.IDLE, None
        self.on_idle()

    def tick(self):
        if self.state != self.IDLE and self.clock() > self.deadline:
            self.on_reject("timed out" if self.state == self.CONFIRM else "heard nothing")
            self._idle()

    def feed(self, text, final):
        self.tick()
        words = normalize(text)
        if not words:
            return
        if self.state == self.IDLE:
            idx = find_wake(words)
            if idx is None:
                return
            self.state, self.deadline = self.LISTENING, self.clock() + self.listen_s
            self.on_wake()
            if final and words[idx:]:
                self._command(words[idx:])
        elif self.state == self.LISTENING:
            if final:
                idx = find_wake(words)
                rest = words[idx:] if idx is not None else words
                if rest:                                  # just "jatayu" again: keep waiting
                    self._command(rest)
        elif final:                                           # waiting for confirmation
            idx = find_wake(words)
            w = set(words[idx:] if idx is not None else words)
            if w & CANCEL_WORDS:
                self.on_reject("cancelled")
                self._idle()
            elif w & CONFIRM_WORDS:
                cmd = self.pending
                self._idle()
                self.on_confirmed(cmd)

    def _command(self, words):
        cmd = parse_command(words)
        if cmd is None:
            self.on_reject("did not understand: " + " ".join(words))
            self._idle()
        elif cmd.kind == "cancel":
            self.on_reject("cancelled")
            self._idle()
        elif cmd.kind == "confirm":
            self.on_reject("nothing to confirm")
            self._idle()
        elif cmd.kind == "too_big":
            self.on_reject(f"{cmd.length:g} by {cmd.width:g} is outside 1 to {C.VOICE_MAX_GRID_M} m")
            self._idle()
        elif cmd.kind == "ultimate" and not C.VOICE_START_NEEDS_CONFIRM:
            self.on_heard(cmd)                                # shows it / refuses if not ready (then cancels)
            if self.state != self.IDLE:
                self._idle()
                self.on_confirmed(cmd)                        # one command is enough: straight to the countdown
        else:
            self.pending, self.state = cmd, self.CONFIRM
            self.deadline = self.clock() + self.confirm_s
            self.on_heard(cmd)


# ----------------------------------------------------------------------------- sound sources
def stereo32_to_mono16(data, channel, gain, decimate=1):
    """Raw stereo 32-bit little-endian sound -> one channel as 16-bit mono (times `gain`).
    The INMP441 sends 24-bit sound in the top of each 32-bit slot, so shifting right by 16 keeps the top 16 bits.
    Which channel carries the microphone depends on the L/R pin (GND = left, 3.3 V = right).
    `decimate` = 3 turns 48 kHz into 16 kHz by averaging each group of 3 samples."""
    import numpy as np
    n = len(data) // 8 * 8
    x = np.frombuffer(data[:n], np.int32).reshape(-1, 2)[:, channel].astype(np.float32) / 65536.0 * gain
    if decimate > 1:
        m = len(x) // decimate * decimate
        x = x[:m].reshape(-1, decimate).mean(axis=1)
    return np.clip(x, -32768, 32767).astype(np.int16).tobytes()


class ArecordAudio:
    """Microphone through ALSA's `arecord` (the INMP441 on the Pi). The sound card only runs at 48 kHz
    (asking it for 16 kHz gives 48 kHz data anyway, which Vosk hears as 3x speed gibberish), so this
    records at 48 kHz and yields 16 kHz mono 16-bit chunks from C.VOICE_CHANNEL, times C.VOICE_GAIN."""

    def __init__(self, device=None, rate=48000, chunk_s=0.1, out_rate=16000):
        import subprocess
        self.decimate = max(1, rate // out_rate)
        cmd = ["arecord", "-q", "-c", "2", "-r", str(rate), "-f", "S32_LE", "-t", "raw"]
        if device:
            cmd += ["-D", device]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        self.nbytes = int(rate * chunk_s) * 8

    def __iter__(self):
        while True:
            data = self.proc.stdout.read(self.nbytes)
            if not data:
                return
            yield stereo32_to_mono16(data, C.VOICE_CHANNEL, C.VOICE_GAIN, self.decimate)

    def close(self):
        self.proc.kill()

class WavAudio:
    """A 16 kHz mono .wav file as if it were the microphone (tests)."""

    def __init__(self, path, chunk_s=0.1, tail_s=1.5):
        import wave
        w = wave.open(path, "rb")
        assert w.getframerate() == 16000 and w.getnchannels() == 1 and w.getsampwidth() == 2, \
            "need 16 kHz mono 16-bit"
        self.data = w.readframes(w.getnframes())
        self.n = int(16000 * chunk_s) * 2
        self.tail = b"\x00" * int(16000 * tail_s) * 2

    def __iter__(self):
        data = self.data + self.tail
        for i in range(0, len(data), self.n):
            yield data[i:i + self.n]


class VoskListener:
    """Offline speech-to-text (Vosk). Feeds partial and final text to the dialog."""

    def __init__(self, model_path, audio, dialog, log=print):
        from vosk import Model, KaldiRecognizer, SetLogLevel
        SetLogLevel(-1)
        self.rec = KaldiRecognizer(Model(model_path), 16000)
        self.audio, self.dialog, self.log = audio, dialog, log
        self.stop_flag = threading.Event()

    def run(self):
        last_partial = ""
        for chunk in self.audio:
            if self.stop_flag.is_set():
                break
            if self.rec.AcceptWaveform(chunk):
                text = json.loads(self.rec.Result()).get("text", "")
                if text:
                    self.log(f"[voice] heard: {text}")
                    self.dialog.feed(text, True)
                last_partial = ""
            else:
                part = json.loads(self.rec.PartialResult()).get("partial", "")
                if part and part != last_partial:
                    last_partial = part
                    self.dialog.feed(part, False)
            self.dialog.tick()
        text = json.loads(self.rec.FinalResult()).get("text", "")
        if text:
            self.log(f"[voice] heard: {text}")
            self.dialog.feed(text, True)

    def stop(self):
        self.stop_flag.set()
