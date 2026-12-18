"""
tools/test_signal_disarm.py  -  send SIGUSR1 (what tools/enter_disarm.py does) to the REAL mission code
during a pretend flight and check the motors stop at once. Linux only (skipped on Windows).
"""
import os, signal, sys, tempfile, threading, time, types
if not hasattr(signal, "SIGUSR1"):
    print("SKIPPED (no SIGUSR1 on this system)"); sys.exit(0)
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import config as C
import main as M
from fake_drone import FakeDrone
holder = {}
def make(*a, **k):
    holder["d"] = FakeDrone(*a, **k); return holder["d"]
os.chdir(tempfile.mkdtemp())
M.Drone = make
M.wait_for_start_button = lambda pin: None
C.START_COUNTDOWN_S = 0
C.KNOWN_OBSTACLES = []
m = M.Mission(types.SimpleNamespace(sim=True, video=None, task="zigzag", gesture=False, seed=7,
                                    obstacle=None, alt=2.0, length=2.0, width=2.0, keyboard=False))
m.known_obstacles, m.mines.obstacles = [], []
M._KILL_HOOK[:] = [lambda: m.on_kill("KEYBOARD DISARM (test)")]
signal.signal(signal.SIGUSR1, lambda s, f: M._KILL_HOOK and M._KILL_HOOK[0]())
def press():
    while not holder.get("d") or not holder["d"].armed:
        time.sleep(0.02)
    time.sleep(1.0)
    os.kill(os.getpid(), signal.SIGUSR1)
threading.Thread(target=press, daemon=True).start()
m.run()
d = holder["d"]
ok = (not d.armed) and ("force_disarm",) in d.commands and (m.result or "").startswith("pilot:")
print(("PASS" if ok else "FAIL"), "SIGUSR1 -> disarmed:", m.result)
print("ALL PASS" if ok else "FAILED")
sys.exit(0 if ok else 1)