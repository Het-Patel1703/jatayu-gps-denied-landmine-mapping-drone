# Pi stands in for the RC receiver (chosen 2026-12-18)

The flight controller says `PreArm: RC not found` when no RC receiver is connected. While any Pi program
that connects to the flight controller is running (`main.py`, `jatayu.py`, `tools/preflight_check.py`), it sends a
neutral RC signal 10 times a second (MAVLink `RC_CHANNELS_OVERRIDE`, see `PI_RC_*` in `config.py`). That makes the
flight controller see an RC input, so the "RC not found" check clears by itself. No flight-controller setting
and no other pre-arm check is changed.

The values sent: roll, pitch, yaw 1500; throttle 1000 (above the RC failsafe value); channel 5 (mode) 1100 =
position 1; channel 6 1000 = off; channels 7 and 8 untouched.

## What you lose
- **No channel-6 pilot takeover and no manual control.** The Pi's values replace a real transmitter's. If a real
  receiver is also connected and the Pi program is running, the transmitter sticks and switches are ignored.
- **No radio kill switch** (the receiver is not used either, `RF_KILL_ENABLED = False`).
- Emergency stop has to be the flight controller's own: pull the battery connector or the arming switch is gone,
  so keep people and property clear and stay far back.

## If the Pi program stops or crashes
The override stops after `RC_OVERRIDE_TIME` (3 s by default). The flight controller then runs its own failsafes
(`FS_THR_ENABLE`, `FS_GCS_ENABLE`, battery). Check those settings on the bench before flying.

## Things to check with the flight controller connected
1. The `RC not found` message disappears within a few seconds of starting `preflight_check.py`.
2. `RC_OPTIONS` bit 1 ("ignore MAVLink overrides") is off, and `SYSID_MYGCS` is 255 (default).
3. Throttle 1000 is above `FS_THR_VALUE`, or the flight controller reports a throttle failsafe: raise `PI_RC_THROTTLE_PWM`.
4. Pre-arm messages other than RC (compass, GPS, EKF) must still be solved normally.

To go back to a real receiver: `PI_RC_OVERRIDE = False` in `config.py`.
