# Flight controller, firmware and parameters

## Firmware
- Running: **ArduCopter 4.6.3 (62465dec)** optical-flow build, Zerodrag Nova F4. Flash with the team's supplied HEX
  (in the team's Downloads; not in this folder). Ask the team before flashing; "do not reflash as part of wobble diagnosis".
- Restore to 4.6.1: `backups/Drone-config-backup-2026-12-16/BEFORE-FIRMWARE-4.6.3/RESTORE-NovaF4-4.6.1.apj`.
- Tools: ArduPilot Methodic Configurator and/or Mission Planner / MAVProxy / `pymavlink` scripts. USB port was **COM18**
  at 115200. Unplug the LiPo for USB checks; props off.

## Read-only helpers (`data/`)
- `drone_data.py` — read parameters/state over USB (read-only).
- `drone_logs.py` — list/get dataflash logs: `python drone_logs.py --port COM18 --baud 115200` (see `--help`).
- Latest parameter snapshots: `data/complete.param`, `data/00_default.param`, `data/nova_params_snapshot_2026-12-15_2143.param`
  (older) and `backups/.../NO-COMPASS-WITH-PI/` (newest set).

## Parameters read on 2026-12-18 (read-only; none changed that day)
WPNAV_SPEED_UP 250, WPNAV_SPEED 150, WPNAV_SPEED_DN 150, WPNAV_ACCEL_Z 100, PILOT_SPEED_UP 250, RC_OPTIONS 32
(bit 1 "ignore MAVLink overrides" is OFF — required for the Pi RC override), SYSID_MYGCS 255, RC_OVERRIDE_TIME 3,
FS_THR_ENABLE 1, FS_THR_VALUE 975, FS_GCS_ENABLE 5, FS_OPTIONS 16, ARMING_CHECK 1, RC3_MIN 1001 / MAX 2000 / TRIM 1001,
EK3_ALT_M_NSE 1.0, EK3_SRC1_POSZ 1, EK3_RNG_USE_HGT -1, FLTMODE1 0, RC6_OPTION 56, LAND_SPEED 50.
The mission code sets `WPNAV_SPEED` to `SCAN_SPEED_CMS` (150) at takeoff and uses 0.4 m/s inside zigzags via
position commands.

## RC override (Pi) — what to verify on the FC
`PI_RC_OVERRIDE True` in `config.py`: roll/pitch/yaw 1500, throttle `PI_RC_THROTTLE_PWM` 1001, ch5 1100 (mode 1),
ch6 1000, ch7/8 ignored (65535), sent at 10 Hz while a Pi program is connected; stops 3 s after the program ends and the
FC's own failsafes take over. Verify: "Radio Failsafe Cleared" appears, RC_OPTIONS bit 1 off, SYSID_MYGCS 255, throttle
above FS_THR_VALUE (975). The message "Battery 1 below minimum arming voltage" on USB power is normal.

## Ground rules for changing parameters
Explain the evidence, record the existing value, say how it will be verified; ask first. Keep battery protection and
other pre-arm checks. No RTL / safe-land. Details: `06_SAFETY_RULES_AND_DECISIONS.md`.
