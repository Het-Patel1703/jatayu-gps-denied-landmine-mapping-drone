"""
tools/uart_loopback.py  -  prove the Pi's own serial port works, with NO flight
controller attached. Put one jumper wire between Pi pin 8 (TX) and pin 10 (RX).

  python3 tools/uart_loopback.py
Expected:  "LOOPBACK OK at 921600 baud"
If it fails, the problem is on the Pi (raspi-config / config.txt), not the FC.
Remove the jumper afterwards!   (needs: sudo apt install python3-serial)
"""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/serial0"
for baud in (115200, 921600):
    with serial.Serial(port, baud, timeout=0.5) as s:
        s.reset_input_buffer()
        msg = b"robofest-loopback-123"
        s.write(msg)
        time.sleep(0.05)
        got = s.read(len(msg))
        print(f"{baud:>7} baud: sent {msg!r}, got {got!r}")
        if got != msg:
            print(f"LOOPBACK FAILED at {baud} baud -> check Chapter 'serial port' steps")
            sys.exit(1)
print("LOOPBACK OK at 921600 baud")
