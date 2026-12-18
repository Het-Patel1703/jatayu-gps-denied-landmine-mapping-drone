"""
jatayu.py  -  the voice launcher. Run it once on the Pi; leave it running.

    bash run.sh jatayu.py                    # real: microphone + flight controller
    bash run.sh jatayu.py --wav say.wav      # test: a recording instead of the microphone
    bash run.sh jatayu.py --fake --wav ...   # test on a laptop: pretend flight controller, no LEDs

What it does
  1. Shows the flight controller's state on the LEDs (status_led.py):
       red blinking = not ready / error / no link      yellow = ready to arm
  2. Listens for "Jatayu"                              LEDs turn BLUE
  3. "start mission 4 by 4" (see voice.py for all)     LEDs blink BLUE: say "confirm"
  4. "confirm"                                         green flash, then main.py takes over
     (10 s countdown with amber blinking -> arms -> GREEN while flying -> rainbow when done)
  The mission is only started when the flight controller says READY (yellow).
  When the mission program ends, this launcher goes back to step 1.
  Disarming in an emergency is still only the radio button (rf_kill) - never voice.
"""
import argparse
import os
import subprocess
import sys
import threading
import time

import config as C
import voice
from leds import Leds
from status_led import StatusMonitor

HERE = os.path.dirname(os.path.abspath(__file__))


def mission_argv(cmd):
    """Command -> arguments for main.py."""
    base = ["--auto", "--alt", str(C.VOICE_FLIGHT_ALT_M)]
    if cmd.kind == "full":
        return ["--task", "full", "--auto"]
    if cmd.kind == "hover":
        return ["--task", "hover"] + base
    task = "scan" if cmd.kind == "square" else "zigzag"          # square: out, across, back, home
    return ["--task", task, "--length", f"{cmd.length:g}", "--width", f"{cmd.width:g}"] + base


class Launcher:
    def __init__(self, args):
        self.args = args
        self.leds = Leds() if not args.no_leds else _PrintLeds()
        self.drone = None
        self.status = None
        self.mission = None                       # subprocess.Popen of main.py
        self.launched = []                        # (argv) for tests
        self.lock = threading.Lock()
        self.dialog = voice.VoiceDialog(self.on_wake, self.on_heard, self.on_confirmed,
                                        self.on_reject, self.on_idle)

    # --- flight controller link ------------------------------------------------------
    def connect(self):
        """Connect to the flight controller (retry for ever; red blinking meanwhile)."""
        if self.args.fake:
            from tools.fake_drone import FakeDrone
            self.drone = FakeDrone()
            self.drone.start()
            self._start_status()
            return
        self.leds.set("red_blink")
        threading.Thread(target=self._connect_loop, daemon=True).start()

    def _connect_loop(self):
        from drone import Drone
        while self.drone is None:
            try:
                d = Drone(C.SIM_CONNECTION if self.args.sim else C.FC_CONNECTION, C.FC_BAUD)
                d.start(timeout=10)
                self.drone = d
            except Exception as e:
                print(f"[jatayu] no flight controller yet ({e.__class__.__name__}) - retrying")
                time.sleep(2)
        self._start_status()

    def _start_status(self):
        self.status = StatusMonitor(self.drone, self.leds).start()

    def state(self):
        return self.status.state if self.status else "no_link"

    # --- dialog callbacks ------------------------------------------------------------
    def on_wake(self):
        print("[jatayu] wake word heard - listening")
        if self.status:
            self.status.hold("blue", C.VOICE_LISTEN_S)
        else:
            self.leds.set("blue")

    def on_heard(self, cmd):
        print(f"[jatayu] understood: {cmd.describe()}   -> say 'confirm' (or 'cancel')")
        if self.state() != "ready":
            print(f"[jatayu] REFUSED: the drone is not ready to arm (state: {self.state()})")
            self.leds.flash("red", 1.5)
            self.dialog.cancel()
            return
        if self.status:
            self.status.hold("blue_blink", C.VOICE_CONFIRM_S)

    def on_reject(self, reason):
        print(f"[jatayu] not done: {reason}")
        self.leds.flash("red", 1.2)

    def on_idle(self):
        if self.status:
            self.status.release()

    def on_confirmed(self, cmd):
        with self.lock:
            if self.mission is not None and self.mission.poll() is None:
                print("[jatayu] a mission is already running")
                return
            if self.state() != "ready":
                print(f"[jatayu] REFUSED at confirm: not ready (state: {self.state()})")
                self.leds.flash("red", 1.5)
                return
            argv = mission_argv(cmd)
            print(f"[jatayu] CONFIRMED: {cmd.describe()}  ->  main.py {' '.join(argv)}")
            self.leds.flash("green", 1.0)
            time.sleep(1.1)
            self.launched.append(argv)
            if self.args.dry_run:
                print("[jatayu] (dry run: nothing started)")
                return
            self._hand_over(argv)

    def _hand_over(self, argv):
        """main.py needs the serial port, the LEDs and the microphone-free CPU: let go of them."""
        self.status.stop()
        time.sleep(0.6)
        self.drone.close()
        self.drone, self.status = None, None
        self.leds.close()
        self.mission = subprocess.Popen([sys.executable, os.path.join(HERE, "main.py")] + argv, cwd=HERE)
        threading.Thread(target=self._wait_mission, daemon=True).start()

    def _wait_mission(self):
        code = self.mission.wait()
        print(f"[jatayu] mission program ended (exit {code}) - back to listening")
        self.leds = Leds() if not self.args.no_leds else _PrintLeds()
        self.connect()

    def mission_running(self):
        return self.mission is not None and self.mission.poll() is None


class _PrintLeds:
    """For laptops: prints colour changes instead of lighting LEDs."""

    def __init__(self):
        self.mode = None

    def set(self, mode):
        if mode != self.mode:
            print(f"[leds] {mode}")
            self.mode = mode

    def flash(self, colour, seconds=0.8):
        print(f"[leds] FLASH {colour}")

    def close(self):
        pass


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--wav", help="16 kHz mono 16-bit recording instead of the microphone")
    p.add_argument("--model", default=C.VOICE_MODEL_PATH, help="Vosk model folder")
    p.add_argument("--device", default=C.VOICE_ALSA_DEVICE, help="ALSA microphone device")
    p.add_argument("--fake", action="store_true", help="pretend flight controller (laptop test)")
    p.add_argument("--sim", action="store_true", help="use the SITL simulator")
    p.add_argument("--no-leds", action="store_true", help="print the LED colours")
    p.add_argument("--dry-run", action="store_true", help="never start main.py; print what it would run")
    args = p.parse_args()

    L = Launcher(args)
    L.connect()
    audio = voice.WavAudio(args.wav) if args.wav else voice.ArecordAudio(args.device)
    listener = voice.VoskListener(args.model, audio, L.dialog)
    print("[jatayu] listening. Say: 'Jatayu' ... 'start mission 2 by 2' ... 'confirm'")
    try:
        listener.run()
        if args.wav:
            time.sleep(1.5)
    except KeyboardInterrupt:
        pass
    finally:
        if L.status:
            L.status.stop()
        L.leds.close()
    return L


if __name__ == "__main__":
    main()
