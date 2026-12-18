#!/usr/bin/env python3
"""List or download the drone's flight logs. Downloads only while disarmed; never deletes.

python drone_logs.py list
python drone_logs.py get          (newest log)
python drone_logs.py get 34
"""
import argparse
import os
import time

from pymavlink import mavutil


def connect(port, baud):
    link = mavutil.mavlink_connection(port, baud=baud, source_system=255, source_component=191)
    hb = link.wait_heartbeat(timeout=20)
    if hb is None:
        raise SystemExit("No heartbeat. Check wiring, port and baud.")
    return link, bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def listing(link):
    entries, start = {}, time.time()
    link.mav.log_request_list_send(link.target_system, 1, 0, 0xFFFF)
    while time.time() - start < 30:
        e = link.recv_match(type="LOG_ENTRY", blocking=True, timeout=3)
        if e is None:
            if entries:
                break
            link.mav.log_request_list_send(link.target_system, 1, 0, 0xFFFF)
            continue
        if e.num_logs == 0:
            break
        entries[e.id] = e.size
        if len(entries) >= e.num_logs:
            break
    return entries


def download(link, log_id, size, path):
    data = bytearray(size)
    have = bytearray((size + 89) // 90)
    last_print = last_data = time.time()
    link.mav.log_request_data_send(link.target_system, 1, log_id, 0, 0xFFFFFFFF)
    while 0 in have:
        d = link.recv_match(type="LOG_DATA", blocking=True, timeout=0.5)
        if d is not None and d.id == log_id and d.ofs < size:
            n = min(d.count, size - d.ofs)
            data[d.ofs:d.ofs + n] = bytes(d.data[:n])
            have[d.ofs // 90] = 1
            last_data = time.time()
            if last_data - last_print > 5:
                print(f"{100 * have.count(1) / len(have):.0f}%", flush=True)
                last_print = last_data
            if d.ofs + n < size:
                continue
        if time.time() - last_data > 60:
            raise SystemExit("Download stalled.")
        gap = have.find(0)
        if gap >= 0:
            end = gap
            while end < len(have) and not have[end]:
                end += 1
            link.mav.log_request_data_send(link.target_system, 1, log_id, gap * 90, (end - gap) * 90)
    link.mav.log_request_end_send(link.target_system, 1)
    with open(path, "wb") as f:
        f.write(data)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("action", choices=["list", "get"])
    ap.add_argument("id", nargs="?", type=int)
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=921600)
    args = ap.parse_args()

    link, armed = connect(args.port, args.baud)
    if armed:
        raise SystemExit("Drone is armed. Disarm before reading logs.")
    logs = listing(link)
    if not logs:
        raise SystemExit("No logs found.")
    if args.action == "list":
        for i in sorted(logs):
            print(f"log {i}: {logs[i] / 1e6:.1f} MB")
        return
    log_id = args.id or max(logs)
    if log_id not in logs:
        raise SystemExit("No such log.")
    os.makedirs("flight-logs", exist_ok=True)
    path = os.path.join("flight-logs", f"log{log_id}.bin")
    print(f"Downloading log {log_id} ({logs[log_id] / 1e6:.1f} MB)")
    download(link, log_id, logs[log_id], path)
    print("Saved", path)


if __name__ == "__main__":
    main()
