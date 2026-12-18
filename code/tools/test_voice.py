"""
tools/test_voice.py  -  offline tests for voice.py, status_led.py and jatayu.py (no microphone needed).
Run:  python tools/test_voice.py
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config as C
import status_led
import voice
from voice import Command, VoiceDialog, find_wake, normalize, parse_command

fails = []


def check(name, ok, extra=""):
    print(("PASS  " if ok else "FAIL  ") + name + (f"   {extra}" if extra and not ok else ""))
    if not ok:
        fails.append(name)


def cmd(text):
    return parse_command(normalize(text))


# ---------------------------------------------------------------- parsing
for text, kind, a, b in [
    ("start the mission", "ultimate", 8, 8),
    ("start mission", "ultimate", 8, 8),
    ("start", "ultimate", 8, 8),                           # one word is enough
    ("start the final mission", "full", 0, 0),
    ("start test mission of square 2 by 2", "square", 2, 2),
    ("start test mission square four by four", "square", 4, 4),
    ("start the mission 4 by 2", "zigzag", 4, 2),
    ("start mission 2x2", "zigzag", 2, 2),
    ("begin mission three by two", "zigzag", 3, 2),
    ("start mission to by to", "zigzag", 2, 2),            # recogniser writes "to"
    ("start mission for by for", "zigzag", 4, 4),
    ("run zigzag 6 by 3", "zigzag", 6, 3),
    ("start test mission 10 by 10", "zigzag", 10, 10),
    ("start hover test", "hover", 0, 0),
    ("start the test mission square", "square", 2, 2),     # no numbers: 2 by 2 default
    ("start mission 2 by 5", "zigzag", 2, 5),              # first = length, second = width
]:
    c = cmd(text)
    check(f"parse '{text}'", c is not None and c.kind == kind and c.length == a and c.width == b,
          f"-> {c}")
c = cmd("start mission 4 by 2")
check("first digit = length, second = width", c.length == 4 and c.width == 2)
for text in ["start mission 20 by 2", "start mission 0 by 3", "start mission 2 by 11"]:
    c = cmd(text)
    check(f"too big/small rejected '{text}'", c is not None and c.kind == "too_big", f"-> {c}")
for text in ["what time is it", "hello there", "land now", "disarm", "the weather is nice"]:
    check(f"nonsense ignored '{text}'", cmd(text) is None)
check("cancel", cmd("cancel").kind == "cancel")
check("confirm", cmd("yes confirm").kind == "confirm")

# ---------------------------------------------------------------- wake word
for text, ok in [("jatayu start mission", True), ("jata you start mission", True), ("jatayo", True),
                 ("hey chatayu", True), ("jetayu start", True), ("yatayu", True),
                 ("hello world", False), ("start mission two by two", False), ("tatum", False),
                 ("jatayu", True), ("j a t a y u", False)]:
    check(f"wake '{text}' -> {ok}", (find_wake(normalize(text)) is not None) == ok)
idx = find_wake(normalize("jata you start mission"))
check("wake split in two words leaves the command", normalize("jata you start mission")[idx:] == ["start", "mission"])

# ---------------------------------------------------------------- dialog
events = []
now = [0.0]


def make():
    events.clear()
    now[0] = 0.0
    return VoiceDialog(lambda: events.append("wake"), lambda c: events.append(("heard", c.kind, c.length, c.width)),
                       lambda c: events.append(("confirmed", c.kind, c.length, c.width)),
                       lambda r: events.append(("reject", r)), lambda: events.append("idle"),
                       clock=lambda: now[0])


d = make()
d.feed("jatayu", False)
d.feed("jatayu", True)
check("wake word alone -> wake, then listening", events == ["wake"] and d.state == "listening", str(events))
d.feed("start mission four by two", True)
check("command after wake -> heard", ("heard", "zigzag", 4.0, 2.0) in events and d.state == "confirm", str(events))
d.feed("confirm", True)
check("confirm -> confirmed once", events.count(("confirmed", "zigzag", 4.0, 2.0)) == 1 and d.state == "idle", str(events))

d = make()
d.feed("jatayu start the mission", True)
check("wake + command in one sentence", ("heard", "ultimate", 8.0, 8.0) in events, str(events))
check("start alone confirms at once (idle afterwards)", ("confirmed", "ultimate", 8.0, 8.0) in events and d.state == "idle", str(events))
d = make()
d.feed("jatayu start mission 4 by 4", True)
d.feed("cancel", True)
check("cancel after heard", d.state == "idle" and ("reject", "cancelled") in events, str(events))

d = make()
d.feed("start mission 2 by 2", True)
check("no wake word -> ignored", events == [] and d.state == "idle")
d.feed("confirm", True)
check("confirm without anything -> ignored", events == [])

d = make()
d.feed("jatayu", True)
now[0] = 7.0
d.tick()
check("nothing said after wake -> times out", d.state == "idle" and any(e[0] == "reject" for e in events if isinstance(e, tuple)), str(events))

d = make()
d.feed("jatayu start mission 2 by 2", True)
now[0] = 11.0
d.feed("confirm", True)
check("confirm too late -> not accepted", not any(isinstance(e, tuple) and e[0] == "confirmed" for e in events), str(events))

d = make()
d.feed("jatayu what is the time", True)
check("unknown command -> rejected, back to idle", d.state == "idle" and any(e[0] == "reject" for e in events if isinstance(e, tuple)), str(events))

d = make()
d.feed("jatayu start mission 30 by 2", True)
check("too big -> rejected", d.state == "idle" and not any(e[0] == "heard" for e in events if isinstance(e, tuple)), str(events))

d = make()
d.feed("jatayu start mission 2 by 2", True)
d.feed("jatayu confirm", True)
check("wake word again before confirm still confirms", any(isinstance(e, tuple) and e[0] == "confirmed" for e in events), str(events))

# partial results must never confirm
d = make()
d.feed("jatayu start mission 2 by 2", True)
d.feed("confirm", False)
check("partial 'confirm' does not confirm", d.state == "confirm" and not any(isinstance(e, tuple) and e[0] == "confirmed" for e in events))


# ---------------------------------------------------------------- microphone channel selection
import numpy as np
frames = np.zeros((100, 2), np.int32)
frames[:, 1] = (np.arange(100, dtype=np.int64) * 65536 * 30).astype(np.int32)      # signal only on the RIGHT channel
pcm_r = np.frombuffer(voice.stereo32_to_mono16(frames.tobytes(), 1, 1.0), np.int16)
pcm_l = np.frombuffer(voice.stereo32_to_mono16(frames.tobytes(), 0, 1.0), np.int16)
check("right channel selected: signal comes through", pcm_r[50] == 1500 and pcm_r.max() > 2900, str(pcm_r[:5]))
check("left channel selected: silence", not pcm_l.any())
check("gain is applied and clipped", np.frombuffer(voice.stereo32_to_mono16(frames.tobytes(), 1, 100.0), np.int16).max() == 32767)

# ---------------------------------------------------------------- status -> LED state
class D:
    def __init__(self):
        self.last_hb = time.time()
        self.sys_present = self.sys_enabled = self.sys_health = 0
        self.status_texts = []
        self.armed = False
        self.ekf_flags = 8 | 16


T = 1000.0
d_ = D()
d_.last_hb = T
check("no heartbeat for 10 s -> no_link", status_led.drone_state(d_, T + 10, T - 100) == "no_link")
d_.sys_present = d_.sys_enabled = status_led.PREARM_BIT
d_.sys_health = status_led.PREARM_BIT
check("pre-arm OK -> ready", status_led.drone_state(d_, T + 1, T - 100) == "ready")
d_.sys_health = 0
check("pre-arm failing -> not_ready", status_led.drone_state(d_, T + 1, T - 100) == "not_ready")
check("same just after link -> starting (white)", status_led.drone_state(d_, T + 1, T - 5) == "starting")
d_.sys_health = status_led.PREARM_BIT
d_.status_texts = [(T, 3, "PreArm: Compass not healthy")]
check("recent error message -> error", status_led.drone_state(d_, T + 2, T - 100) == "error")
d_.last_hb = T + 19
check("old error forgotten",status_led.drone_state(d_, T + 20, T - 100) == "ready")
d_.status_texts = [(T, 6, "EKF3 IMU0 is using optical flow")]
check("info message is not an error", status_led.drone_state(d_, T + 2, T - 100) == "ready")
d_.armed = True
check("armed -> armed", status_led.drone_state(d_, T + 1, T - 100) == "armed")
d_.armed = False
d_.ekf_flags = 0
check("no position estimate -> not ready even if pre-arm bit set", status_led.drone_state(d_, T + 1, T - 100) == "not_ready")
d_.ekf_flags = 8 | 16
d_.sys_present = 0
d_.sys_health = 0
check("FC without pre-arm bit: falls back to EKF -> ready", status_led.drone_state(d_, T + 1, T - 100) == "ready")
check("LED colours: ready=yellow, armed=green, error=red blink",
      status_led.STATE_LED["ready"] == "yellow" and status_led.STATE_LED["armed"] == "green"
      and status_led.STATE_LED["error"] == "red_blink" and status_led.STATE_LED["no_link"] == "red_blink")

# ---------------------------------------------------------------- the launcher end to end (fake drone, no hardware)
import argparse
import jatayu

jatayu.time.sleep = lambda s: None               # no waiting in tests
args = argparse.Namespace(wav=None, fake=True, sim=False, no_leds=True, dry_run=True, model="", device="")
L = jatayu.Launcher(args)
L.connect()
t0 = time.time()
while L.state() != "ready" and time.time() - t0 < 5:
    real_sleep = time.sleep
    real_sleep(0.1)
check("launcher: fake drone becomes ready (yellow)", L.state() == "ready", L.state())
L.dialog.feed("jatayu start test mission of square 4 by 2", True)
L.dialog.feed("confirm", True)
check("launcher: square 4 by 2 -> scan task with length 4 width 2",
      L.launched and L.launched[-1][:6] == ["--task", "scan", "--length", "4", "--width", "2"], str(L.launched))
check("launcher: --auto passed (no second button press)", "--auto" in L.launched[-1])
L.dialog.feed("jatayu start mission 3 by 2", True)
L.dialog.feed("confirm", True)
check("launcher: mission 3 by 2 -> zigzag task", L.launched[-1][:6] == ["--task", "zigzag", "--length", "3", "--width", "2"], str(L.launched))
L.dialog.feed("jatayu start the final mission", True)
L.dialog.feed("confirm", True)
check("launcher: final mission -> --task full", L.launched[-1][:2] == ["--task", "full"], str(L.launched[-1]))
n0 = len(L.launched)
L.dialog.feed("jatayu start", True)                            # ONE command, no confirm
check("launcher: just \"start\" -> 8 by 8 zigzag at once, no confirm",
      len(L.launched) == n0 + 1 and L.launched[-1][:6] == ["--task", "zigzag", "--length", "8", "--width", "8"]
      and "--auto" in L.launched[-1], str(L.launched[-1]))
C.VOICE_START_NEEDS_CONFIRM = True
L.dialog.feed("jatayu start", True)
check("launcher: with VOICE_START_NEEDS_CONFIRM it waits for confirm", len(L.launched) == n0 + 1)
L.dialog.feed("confirm", True)
check("launcher: ...and starts after confirm", len(L.launched) == n0 + 2)
C.VOICE_START_NEEDS_CONFIRM = False
n = len(L.launched)
L.drone.armed = True                                           # pretend it is armed / not ready
L.status.state = status_led.drone_state(L.drone)
L.dialog.feed("jatayu start mission 2 by 2", True)
L.dialog.feed("confirm", True)
check("launcher: refuses while not 'ready' (armed)", len(L.launched) == n)
L.drone.armed = False
L.drone.last_hb = time.time() - 60                             # link lost
L.status.state = status_led.drone_state(L.drone)
L.dialog.feed("jatayu start mission 2 by 2", True)
L.dialog.feed("confirm", True)
check("launcher: refuses with no flight-controller link", len(L.launched) == n)
L.status.stop()

print()
print("ALL PASS" if not fails else f"{len(fails)} FAILED: {fails}")
sys.exit(1 if fails else 0)
