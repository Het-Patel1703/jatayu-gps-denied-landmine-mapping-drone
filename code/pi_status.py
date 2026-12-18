"""
pi_status.py  -  is the Raspberry Pi itself healthy? (power, temperature)

The Pi is fed from a buck converter off the LiPo. If that supply sags below
4.63 V the Pi reports "under-voltage" and, if it gets worse, resets in flight.
`vcgencmd get_throttled` is the Pi's own warning light. This file reads it.

  python3 pi_status.py          -> prints the current state (run on the Pi)

Bits of the number (hex):
  0x1     under-voltage RIGHT NOW        0x10000  under-voltage happened since boot
  0x2     ARM frequency capped NOW       0x20000  frequency capping happened
  0x4     throttled NOW                  0x40000  throttling happened
  0x8     soft temperature limit NOW     0x80000  soft temp limit happened
0x0 = perfect.
"""
import re
import subprocess

NOW_BITS = {0x1: "UNDER-VOLTAGE now", 0x2: "ARM frequency capped now",
            0x4: "throttled now", 0x8: "soft temperature limit now"}
PAST_BITS = {0x10000: "under-voltage happened since boot",
             0x20000: "frequency capping happened since boot",
             0x40000: "throttling happened since boot",
             0x80000: "soft temperature limit happened since boot"}


def _run(*cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=2).stdout
    except Exception:
        return ""


def get_throttled():
    """Integer from `vcgencmd get_throttled`, or None if this is not a Pi."""
    m = re.search(r"0x[0-9a-fA-F]+", _run("vcgencmd", "get_throttled"))
    return int(m.group(0), 16) if m else None


def cpu_temp():
    """CPU temperature in deg C, or None."""
    m = re.search(r"([0-9.]+)", _run("vcgencmd", "measure_temp"))
    return float(m.group(1)) if m else None


def describe(value):
    """Plain-English list of what the number means."""
    if value is None:
        return ["not a Raspberry Pi (no vcgencmd)"]
    if value == 0:
        return ["all good (0x0)"]
    out = [t for b, t in NOW_BITS.items() if value & b]
    out += [t for b, t in PAST_BITS.items() if value & b]
    return out


def undervoltage_now(value):
    return value is not None and bool(value & 0x1)


if __name__ == "__main__":
    v = get_throttled()
    print("throttled:", None if v is None else hex(v), "->", "; ".join(describe(v)))
    print("cpu temp :", cpu_temp(), "C")
