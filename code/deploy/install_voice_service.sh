#!/bin/bash
# Usage:  sudo bash deploy/install_voice_service.sh on      # voice launcher starts at every boot
#         sudo bash deploy/install_voice_service.sh off     # back to manual
#         sudo bash deploy/install_voice_service.sh status
#         journalctl -u jatayu -f                           # watch it (over SSH, only when you want to)
set -e
UNIT=/etc/systemd/system/jatayu.service
case "$1" in
  on)
    cp "$(dirname "$0")/jatayu.service" "$UNIT"
    systemctl daemon-reload
    systemctl disable --now robofest.service 2>/dev/null || true     # the button version: not both
    systemctl enable jatayu.service
    echo "Enabled. After the next reboot: red blinking -> yellow (ready) -> say: Jatayu ... start"
    ;;
  off)
    systemctl disable --now jatayu.service 2>/dev/null || true
    rm -f "$UNIT"; systemctl daemon-reload
    echo "Disabled. Start it by hand with: bash run.sh jatayu.py"
    ;;
  status) systemctl status jatayu.service --no-pager || true ;;
  *) echo "usage: sudo bash $0 on|off|status"; exit 1 ;;
esac