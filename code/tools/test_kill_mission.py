"""
tools/test_kill_mission.py  -  press the (simulated) radio kill button during a flight of the
REAL mission code on the pretend drone, and check the motors stop at once.

    python tools/test_kill_mission.py
"""
import os
import sys
import tempfile
import threading
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import config as C                  # noqa: E402
import main as M                    # noqa: E402
import rf_kill as R                 # noqa: E402
from fake_drone import FakeDrone    # noqa: E402

holder = {}


def make(*a, **k):
    holder["d"] = FakeDrone(*a, **k)
    return holder["d"]


def run(press_after_s, task="zigzag"):
    os.chdir(tempfile.mkdtemp())
    M.Drone = make
    M.wait_for_start_button = lambda pin: None
    C.START_COUNTDOWN_S = 0
    C.KNOWN_OBSTACLES = []
    m = M.Mission(types.SimpleNamespace(sim=True, video=None, task=task, gesture=False, seed=7,
                                        obstacle=None, alt=2.0, length=2.0, width=2.0, keyboard=False))
    m.known_obstacles, m.mines.obstacles = [], []
    m.rf = R.RfKillReceiver(m.on_kill, C.RF_KEY, log=lambda *_: None)
    pressed = {}

    def button():
        while not holder.get("d") or not holder["d"].armed:
            time.sleep(0.02)
        time.sleep(press_after_s)
        edges, _ = R.frame_edges(R.CMD_KILL, 5, C.RF_KEY, start_us=0)
        pressed["t"] = time.time()
        for t, level in edges:                       # the radio's edges arrive in order
            m.rf.decoder.feed(t, level)
        m.rf.decoder.poll(edges[-1][0] + 5000)       # the poller thread does this on the Pi
        pressed["decoded"] = time.time()

    threading.Thread(target=button, daemon=True).start()
    m.run()
    return m, holder["d"], pressed


ok = True
for after in (0.5, 2.0, 5.0):
    m, d, p = run(after)
    stopped = not d.armed and ("force_disarm",) in d.commands
    msg = m.result or ""
    good = stopped and msg.startswith("pilot: RADIO KILL") and "decoded" in p
    print(f"  [{'PASS' if good else 'FAIL'}] kill {after:>3} s after arming: {msg} | decode took "
          f"{(p.get('decoded', 0) - p.get('t', 0)) * 1000:.0f} ms of computer time")
    ok &= good
print("\nALL PASS" if ok else "\nFAILED")
sys.exit(0 if ok else 1)
