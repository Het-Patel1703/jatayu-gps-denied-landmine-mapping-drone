# Flight log and video index

Logs are ArduPilot dataflash `.bin` files in `flight-data/logs` (open with Mission Planner, MAVExplorer or pymavlink).
Notes are from the flight-controller's own data; they are estimates, not an independent ground-truth measurement.

| File | What it shows |
|---|---|
| `log23-final-before-payload.bin` | Baseline before the Raspberry Pi and payload were added |
| `log31.bin` | First Loiter flight on the optical-flow firmware (4.6.3); held position about 25 s |
| `log36.bin` | Payload on, compass disabled; Loiter wander about 0.5 m over 45 s; tail-heavy (rear motors higher) |
| `log37.bin` | After the altitude-controller gain change: height error about 3 cm, wander about 0.5 m over 26 s |
| `log38.bin` | First automatic 1 m hover: real height overshot to about 3 m because the EKF height read low in takeoff |
| `log39-41.bin` | AltHold after `EK3_ALT_M_NSE` 2.0 to 1.0: typical estimate-to-barometer gap 0.08-0.17 m (was up to 3.8 m) |
| `log42.bin` | Automatic 1 m hover: peak 1.74 m, settled about 1.0 m |
| `log43-44.bin` | Autonomous rectangle scan: path error about 0.12 m average, 0.34 m worst |
| `log45.bin` | Square with stop-at-corner, turn the nose, fly forward; video recorded |
| `log46.bin` | First 2 x 2 m zigzag: corners within about 0.1 m, heading drift about 2 degrees in 78 s |

| Video | Notes |
|---|---|
| `flight45-square-camera.mp4` | Downward camera footage of the square flight (log 45) |
| `flight46-zigzag-camera.mp4` | Downward camera footage of the zigzag flight (log 46) |
| `run-20261218-011739-camera.mp4` | Camera footage of an earlier run on 2026-12-18 |

`flight-data/pi-runs/` holds the Pi's mission output per run: marked photos (start, corners, landing),
`marks.csv`, `marks_map.png`, camera track and flight trail.