#!/bin/bash
# Usage:  sudo bash deploy/install_service.sh on     # autostart at every boot
#         sudo bash deploy/install_service.sh off    # back to manual (bench tests)
#         sudo bash deploy/install_service.sh status
set -e
UNIT=/etc/systemd/system/robofest.service
case "$1" in
  on)
    cp "$(dirname "$0")/robofest.service" "$UNIT"
    systemctl daemon-reload
    systemctl enable robofest.service
    echo "Enabled. After the next reboot the mission waits for the START button."
    echo "Watch it:  journalctl -u robofest -f"
    ;;
  off)
    systemctl disable --now robofest.service 2>/dev/null || true
    rm -f "$UNIT"; systemctl daemon-reload
    echo "Disabled. Run missions by hand again."
    ;;
  status) systemctl status robofest.service --no-pager || true ;;
  *) echo "usage: sudo bash $0 on|off|status"; exit 1 ;;
esac
