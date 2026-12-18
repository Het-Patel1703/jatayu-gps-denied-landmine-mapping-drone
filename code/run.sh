#!/bin/bash
# run.sh - start any script as root (needed for the LED strip) WITH your pip packages.
# Why: "sudo python3 ..." does not see packages installed with `pip install --user`
# (pymavlink, gpiozero, neopixel). This wrapper hands root the same package folder.
#
#   ./run.sh main.py --task hover
#   ./run.sh main.py --obstacle 12,1.5 --obstacle 25,-2
#   ./run.sh tools/preflight_check.py
cd "$(dirname "$0")" || exit 1
USER_SITE=$(sudo -u "${SUDO_USER:-$USER}" python3 -m site --user-site 2>/dev/null)
exec sudo env "PYTHONPATH=${USER_SITE}:${PYTHONPATH}" python3 "$@"
