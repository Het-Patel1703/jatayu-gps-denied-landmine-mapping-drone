"""
tools/enter_disarm.py  -  watch the running mission and DISARM it with the Enter key, over SSH.

    ssh -t pi@<ip> "cd ~/robofest/code && bash run.sh tools/enter_disarm.py"

  Enter            DISARM NOW (force disarm: the motors stop at once - in the air the drone FALLS)
  l  then Enter    LAND where it is (a gentle stop; use this if you can)
  q  then Enter    just close this window (the mission keeps going)

It also shows the voice launcher's log, so you can see the LED states, errors and the flight
controller's messages. It finds the mission program (main.py) by itself; it needs the same
permissions as the mission, which is why it runs through run.sh (root).
The serial port to the flight controller belongs to the mission, so this tool only sends it a signal.
"""
import os
import signal
import subprocess
import sys
import threading
import time


def mission_pids():
    out = subprocess.run(["pgrep", "-f", r"python3? .*[/ ]main\.py"], capture_output=True, text=True).stdout
    return [int(p) for p in out.split() if int(p) != os.getpid()]


def send(sig, what):
    pids = mission_pids()
    if not pids:
        print(f"[tool] no mission program is running - nothing to {what}")
        return False
    for pid in pids:
        os.kill(pid, sig)
    print(f"[tool] >>> {what} sent to the mission (pid {', '.join(map(str, pids))}) <<<")
    return True


def follow_log():
    p = subprocess.Popen(["journalctl", "-u", "jatayu", "-f", "-n", "15", "--no-pager", "-o", "cat"],
                         stdout=subprocess.PIPE, text=True)
    for line in p.stdout:
        if "[status]" not in line:
            print("  | " + line.rstrip())


def main():
    print(__doc__)
    if hasattr(signal, "SIGUSR1") is False:
        print("This tool only works on the Pi (Linux).")
        return 1
    threading.Thread(target=follow_log, daemon=True).start()
    time.sleep(1.0)
    print("\n[tool] READY.  Enter = DISARM NOW   |   l + Enter = LAND   |   q + Enter = quit\n")
    while True:
        try:
            line = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            return 0
        if line == "q":
            return 0
        if line == "l":
            send(signal.SIGTERM, "LAND")
        else:
            send(signal.SIGUSR1, "DISARM")


if __name__ == "__main__":
    sys.exit(main())