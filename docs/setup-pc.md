# Setting up the new PC (check dependencies, then install what is missing)

`setup_new_pc.ps1` in this folder does the checks first and only lists what is missing; installing is a second,
explicit step the team approves.

## What the project needs on the PC
| Need | Used for | Version on the old laptop |
|---|---|---|
| Windows 10/11, PowerShell | everything | Windows 11 |
| Python 3 + venv | offline tests, log analysis, flight log scripts | 3.14.7 (3.11+ fine) |
| pip packages | `pymavlink`, `numpy`, `opencv-python-headless`, `matplotlib`, `pyserial`, `pillow` | pymavlink 2.4.50, numpy 2.5.5, opencv 5.1.0.95, matplotlib 3.11.2, pyserial 3.5 (`pi-snapshot/laptop_tools.txt`) |
| OpenSSH client (`ssh`, `scp`) | talking to the Pi | built into Windows |
| Arduino CLI + `esp32:esp32` core | ESP32-C3 ground station sketch | arduino-cli 1.5.1, esp32 core 3.2.0 |
| USB drivers | flight controller (STM32 virtual COM, was COM18), ESP32-C3 native USB (COM13) | Windows built-in CDC drivers worked |
| ArduPilot Methodic Configurator / Mission Planner (optional) | parameter work, calibration | team's choice |
| (optional) Vosk on the PC | only if you want PC-side speech tests; not needed — the Pi runs Vosk | — |

## Steps
1. `powershell -ExecutionPolicy Bypass -File .\setup_new_pc.ps1` — only **checks** and prints what is missing.
2. Team approves; then `.\setup_new_pc.ps1 -Install` creates `.venv` here and installs the pip packages (from PyPI) and,
   if the team agrees, installs Arduino CLI with `winget` and the ESP32 core.
3. Create the SSH key and have the team authorise it on the Pi (`05_PI_SETUP_AND_COMMANDS.md`).
4. Run the offline tests:
   ```powershell
   cd code
   ..\.venv\Scripts\python tools\test_voice.py
   ..\.venv\Scripts\python tools\test_kill_mission.py
   ..\.venv\Scripts\python tools\test_rc_override.py
   ..\.venv\Scripts\python tools\test_rf_kill.py
   ..\.venv\Scripts\python tools\offline_mission_test.py --quick
   ```
   (`tools/test_signal_disarm.py` only runs on Linux/the Pi.) Everything printed `ALL PASS` on 2026-12-18.
5. Check the ESP32 sketch still compiles (no upload needed):
   `arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc code\hardware\esp32_kill_transmitter`
6. Hardware (only with the team, LiPo disconnected, props off): connect the FC by USB, find the port in Device Manager,
   read parameters with `data\drone_data.py`, list logs with `data\drone_logs.py` (edit the COM port).
7. Firmware/hardware updates: see `07_FIRMWARE_PARAMETERS_AND_FC.md` (ask first; no reflash for wobble diagnosis).

## Models and large files
- Vosk speech model is already on the Pi (`~/robofest/models/vosk-model-small-en-us-0.15`). If the Pi is re-imaged,
  re-download it (about 41 MB, alphacephei.com) — ask first.
- Nothing else (no AI model weights) is needed; mine detection uses classic colour/shape code in `vision.py`.
