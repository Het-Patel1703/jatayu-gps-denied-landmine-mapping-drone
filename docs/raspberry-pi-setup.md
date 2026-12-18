# Raspberry Pi: setup state and every command you need

## Facts
- Pi 4B, hostname `jatayuf1`, user `pi`, Debian 13 (trixie), Python 3.13.5, code in `/home/pi/robofest/code`
  (previous copies: `code_backup_2026-12-18`, `code_v2_backup_2026-12-17`). The IP changes with the Wi-Fi hotspot
  (last: **10.20.227.183** on hotspot `<your hotspot>`; `.local` name did not resolve). Laptop and Pi must be on the
  same hotspot for SSH. The mission itself needs **no network**.
- Packages (pip --user, under `/home/pi/.local/lib/python3.13/site-packages`): pymavlink, numpy, opencv, picamera2 stack,
  `rpi_ws281x`, `adafruit-circuitpython-neopixel` (+Blinka), `vosk` 0.3.45; apt: `python3-lgpio`, `alsa-utils`.
  `pigpio` daemon is NOT available on trixie (lgpio fallback in `rf_kill.py`).
- Speech model: `/home/pi/robofest/models/vosk-model-small-en-us-0.15` (from alphacephei.com).
- `/boot/firmware/config.txt` additions: `dtparam=i2s=on` and `dtoverlay=googlevoicehat-soundcard`
  (backup `config.txt.bak_2026-12-18`). Mic card name: `sndrpigooglevoi`; use `hw:CARD=sndrpigooglevoi,DEV=0`.
- Boot service: `/etc/systemd/system/jatayu.service` (enabled). Undo: `sudo bash deploy/install_voice_service.sh off`.
  The older button service `robofest.service` is disabled (they conflict).
- Always run Pi programs through `run.sh` (root + user packages): `bash run.sh [-u] script.py args`
  (`-u` = unbuffered output). For multi-line remote commands, write a script, `scp` it to `/tmp`, run it (PowerShell
  quoting breaks long inline bash).

## SSH key on a new PC
```powershell
ssh-keygen -t ed25519 -f "$env:USERPROFILE\.ssh\jatayuf1_ed25519" -N '""'
type "$env:USERPROFILE\.ssh\jatayuf1_ed25519.pub"
```
The team logs in once with the Pi password (they type it) and appends the public key to `~/.ssh/authorized_keys`
(or `ssh-copy-id`). Then use `-i key -o BatchMode=yes`. Never store or repeat passwords.

## Daily commands (PowerShell, replace the IP)
```powershell
$k="$env:USERPROFILE\.ssh\jatayuf1_ed25519"; $ip="10.20.227.183"
ssh -i $k pi@$ip "cd ~/robofest/code && bash run.sh tools/preflight_check.py"          # must say GO
ssh -i $k pi@$ip "journalctl -u jatayu -b --no-pager | tail -40"                       # what the boot service did
ssh -t -i $k pi@$ip "cd ~/robofest/code && bash run.sh tools/enter_disarm.py"          # watch log; Enter = DISARM, l = land
ssh -t -i $k pi@$ip "cd ~/robofest/code && bash run.sh main.py --task zigzag --alt 2 --length 4 --width 4 --keyboard"  # manual start
ssh -i $k pi@$ip "cd ~/robofest/code && bash run.sh -u jatayu.py --fake --no-leds --dry-run"      # voice test, nothing flies
scp -i $k "code\leds.py" "code\main.py" pi@${ip}:robofest/code/                         # copy updated files
```
- Voice-launch 8x8: "Jatayu ... start". Sizes: "start mission 4 by 4" (first = length forward, second = width right).
- Enter in `enter_disarm.py` = **force disarm** (motors stop, drone falls). `l` + Enter = land.
- After a flight wait for `logs saved` before cutting power. Each run: `~/robofest/code/logs/run_<date>/`
  (video.mp4, marks.csv, marks_map.png, camera_track.csv, flight_trail.csv, detections). Only the newest video is kept.
- Fetch a flight-controller log (drone on USB, LiPo off): `python data\drone_logs.py --port COM18 --baud 115200`.
- Fetch a run: `scp -r -i $k pi@${ip}:robofest/code/logs/run_<date> pi-runs/`.

## LED colours (what you should see)
white breathing = starting; red blinking = not ready / error / no link; yellow = ready to arm; blue = heard
"Jatayu" (6 s); blue blinking = waiting for "confirm"; green flash = accepted; red quick flash = not understood /
refused; amber blinking = 10 s countdown (step back); green steady = armed and flying; rainbow = mission done.
A command is refused unless the LEDs are yellow.

## Offline tests (also run on the Pi)
`python3 tools/test_voice.py`, `tools/test_kill_mission.py`, `tools/test_rc_override.py`, `tools/test_rf_kill.py`,
`tools/test_signal_disarm.py` (Pi/Linux), `tools/offline_mission_test.py --quick`.

## Re-installing the Pi from scratch (ask the team before each download/reboot)
1. Copy `Robofest_PoC_code_v3_fixed.zip` to the Pi, unzip into `~/robofest/` (folder `code`).
2. `pip3 install --user --break-system-packages pymavlink numpy opencv-python-headless rpi_ws281x adafruit-circuitpython-neopixel vosk`
   and `sudo apt install python3-lgpio alsa-utils python3-picamera2`.
3. Download the Vosk model into `~/robofest/models/` and unzip.
4. Add the two I2S lines to `/boot/firmware/config.txt` (back it up first), reboot.
5. `sudo bash deploy/install_voice_service.sh on` only when the team wants the boot start.
