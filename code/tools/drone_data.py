#!/usr/bin/env python3
"""Show and record live drone data. Never arms, moves or reconfigures the drone.

On the Raspberry Pi:  python drone_data.py
Stop with Ctrl+C. Each run writes a new CSV file in ./flight-data/
"""
import argparse
import csv
import os
import time

from pymavlink import mavutil

MODES = {0: "Stabilize", 2: "AltHold", 5: "Loiter", 9: "Land"}
# message id: rate in Hz
STREAMS = {30: 10, 32: 10, 100: 10, 132: 10, 1: 2, 74: 5}
FIELDS = ["time", "armed", "mode", "battery_v", "current_a", "height_cm", "flow_quality",
          "roll_deg", "pitch_deg", "yaw_deg", "pos_north_m", "pos_east_m", "vel_north", "vel_east", "throttle_pct"]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until Ctrl+C)")
    args = ap.parse_args()

    link = mavutil.mavlink_connection(args.port, baud=args.baud, source_system=255, source_component=191)
    if link.wait_heartbeat(timeout=20) is None:
        raise SystemExit("No heartbeat. Check wiring (TX and RX cross over), port and baud.")
    for msg_id, hz in STREAMS.items():
        link.mav.command_long_send(link.target_system, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                   0, msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    os.makedirs("flight-data", exist_ok=True)
    path = os.path.join("flight-data", time.strftime("data-%Y%m%d-%H%M%S.csv"))
    row = dict.fromkeys(FIELDS, "")
    start = last_write = last_print = time.time()
    with open(path, "w", newline="") as f:
        out = csv.DictWriter(f, FIELDS)
        out.writeheader()
        print("Recording to", path)
        try:
            while not args.seconds or time.time() - start < args.seconds:
                m = link.recv_match(blocking=True, timeout=1)
                if m is None or m.get_srcComponent() != 1:
                    continue
                t = m.get_type()
                if t == "HEARTBEAT":
                    row["armed"] = int(bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED))
                    row["mode"] = MODES.get(m.custom_mode, m.custom_mode)
                elif t == "SYS_STATUS":
                    row["battery_v"] = m.voltage_battery / 1000
                    row["current_a"] = m.current_battery / 100
                elif t == "DISTANCE_SENSOR":
                    row["height_cm"] = m.current_distance
                elif t == "OPTICAL_FLOW":
                    row["flow_quality"] = m.quality
                elif t == "ATTITUDE":
                    row["roll_deg"] = round(m.roll * 57.2958, 2)
                    row["pitch_deg"] = round(m.pitch * 57.2958, 2)
                    row["yaw_deg"] = round(m.yaw * 57.2958, 1)
                elif t == "LOCAL_POSITION_NED":
                    row["pos_north_m"], row["pos_east_m"] = round(m.x, 2), round(m.y, 2)
                    row["vel_north"], row["vel_east"] = round(m.vx, 2), round(m.vy, 2)
                elif t == "VFR_HUD":
                    row["throttle_pct"] = m.throttle
                elif t == "STATUSTEXT":
                    print("Drone says:", m.text)

                now = time.time()
                if now - last_write >= 0.1:
                    row["time"] = round(now - start, 2)
                    out.writerow(row)
                    last_write = now
                if now - last_print >= 1:
                    print(f"{row['mode']:>9} armed={row['armed']} batt={row['battery_v']}V "
                          f"height={row['height_cm']}cm flow={row['flow_quality']}")
                    last_print = now
        except KeyboardInterrupt:
            pass
    print("Saved", path)


if __name__ == "__main__":
    main()
