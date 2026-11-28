#!/usr/bin/env python3
"""Probe the IMU / control HID interface of RayNeo Air glasses (USB 1bbb:af50).

Only sends commands that change no stored settings: device info (0x00), IMU on (0x01)
and IMU off (0x02). Leaves the IMU off when it exits.

    python3 tools/probe.py            # device info + 3 s IMU capture with statistics
    python3 tools/probe.py --watch    # live IMU values (move your head to see the axes)
"""
import argparse
import glob
import math
import os
import select
import struct
import sys
import time

VID, PID = 0x1BBB, 0xAF50
MAGIC_OUT, MAGIC_IN = 0x66, 0x99
CMD_INFO, CMD_IMU_ON, CMD_IMU_OFF = 0x00, 0x01, 0x02
TYPE_IMU, TYPE_ACK = 0x65, 0xC8
SAFE_COMMANDS = {CMD_INFO, CMD_IMU_ON, CMD_IMU_OFF}


def find_hidraw():
    for node in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
        try:
            with open(os.path.join(node, "device", "uevent")) as f:
                uevent = f.read()
        except OSError:
            continue
        for line in uevent.splitlines():
            if line.startswith("HID_ID="):
                _, vid, pid = line[len("HID_ID="):].split(":")
                if int(vid, 16) == VID and int(pid, 16) == PID:
                    return "/dev/" + os.path.basename(node)
    return None


def send(fd, cmd, value=0):
    if cmd not in SAFE_COMMANDS:
        raise ValueError(f"refusing to send command 0x{cmd:02x}")
    # hidraw: first byte is the report id, 0 because this device has no numbered reports.
    frame = bytearray(65)
    frame[1], frame[2], frame[3] = MAGIC_OUT, cmd, value
    os.write(fd, bytes(frame))


def frames(fd, seconds):
    end = time.monotonic() + seconds
    while True:
        left = end - time.monotonic()
        if left <= 0:
            return
        ready, _, _ = select.select([fd], [], [], left)
        if not ready:
            return
        yield time.monotonic(), os.read(fd, 64)


def decode_info(b):
    """XrHidDeviceInfo layout from the RayNeo SDK headers (64 bytes, little endian)."""
    tick, value = struct.unpack_from("<IB", b, 4)
    return {
        "tick": tick,
        "value": value,
        "cpuid": b[9:21].hex(),
        "board_id": hex(b[21]),
        "sensor_on": b[22],
        "support_fov": b[23],
        "fw_date": b[24:36].split(b"\0")[0].decode("ascii", "replace"),
        "date_ymd": struct.unpack_from("<HBB", b, 36),
        "glasses_fps": b[40],
        "luminance": b[41],
        "volume": b[42],
        "side_by_side": b[43],
        "psensor_enable": b[44],
        "audio_mode": b[45],
        "dp_status": b[46],
        "status3": b[47],
        "psensor_valid": b[48],
        "lsensor_valid": b[49],
        "gyro_valid": b[50],
        "magnet_valid": b[51],
        "max_luminance": b[60],
        "max_volume": b[61],
        "support_panel_color_adjust": b[62],
        "flag": b[63],
    }


def decode_imu(b):
    acc = struct.unpack_from("<3f", b, 4)        # m/s^2
    gyro = struct.unpack_from("<3f", b, 16)      # deg/s
    temp, mx, my, tick, ps, ls, mz = struct.unpack_from("<3fI3f", b, 28)
    return acc, gyro, temp, (mx, my, mz), tick, ps, ls


def stats(values):
    n = len(values)
    mean = sum(values) / n
    sd = math.sqrt(sum((v - mean) ** 2 for v in values) / n)
    return mean, sd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--watch", action="store_true", help="print live IMU values until Ctrl+C")
    args = ap.parse_args()

    path = find_hidraw()
    if not path:
        sys.exit("RayNeo glasses (1bbb:af50) not found")
    try:
        fd = os.open(path, os.O_RDWR)
    except PermissionError:
        sys.exit(f"no permission on {path}: install udev/70-rayneo-air.rules")
    print(f"opened {path}")

    try:
        # Anything streaming before we send a command?
        idle = list(frames(fd, 0.3))
        print(f"frames before any command: {len(idle)}"
              + (f" (first type 0x{idle[0][1][1]:02x})" if idle else ""))

        send(fd, CMD_IMU_OFF)
        for _ in frames(fd, 0.2):
            pass
        send(fd, CMD_INFO)
        got_info = False
        for _, b in frames(fd, 1.0):
            if b[0] == MAGIC_IN and b[1] == TYPE_ACK:
                print("ack/info frame:", b.hex(" "))
                if b[8] == CMD_INFO:
                    for k, v in decode_info(b).items():
                        print(f"  {k:28s} {v}")
                    got_info = True
                    break
            else:
                print("other frame:", b.hex(" "))
        if not got_info:
            print("no device info reply")

        send(fd, CMD_IMU_ON)
        if args.watch:
            print("watching IMU, Ctrl+C to stop")
            last = 0.0
            for t, b in frames(fd, 1e9):
                if b[0] == MAGIC_IN and b[1] == TYPE_IMU and t - last > 0.1:
                    last = t
                    acc, gyro, temp, mag, tick, ps, ls = decode_imu(b)
                    print("acc % 7.2f % 7.2f % 7.2f | gyro % 8.2f % 8.2f % 8.2f | mag % 7.2f % 7.2f % 7.2f | %.1fC ps %.0f ls %.0f"
                          % (*acc, *gyro, *mag, temp, ps, ls))
            return

        imu, other = [], []
        for t, b in frames(fd, args.seconds):
            (imu if b[0] == MAGIC_IN and b[1] == TYPE_IMU else other).append((t, b))
        print(f"IMU frames: {len(imu)} in {args.seconds:.1f} s  ->  {len(imu) / args.seconds:.0f} Hz")
        if other:
            print(f"non-IMU frames during capture: {len(other)}, first: {other[0][1].hex(' ')}")
        if not imu:
            return
        print("first IMU frame:", imu[0][1].hex(" "))
        samples = [decode_imu(b) for _, b in imu]
        for name, idx in (("acc m/s2", 0), ("gyro deg/s", 1), ("mag", 3)):
            for axis in range(3):
                m, sd = stats([s[idx][axis] for s in samples])
                print(f"  {name:10s} {'xyz'[axis]}: mean {m:9.4f}  sd {sd:8.4f}")
        g = [math.sqrt(sum(a * a for a in s[0])) for s in samples]
        print(f"  |acc| mean {stats(g)[0]:.3f} (9.81 if m/s^2)")
        print(f"  temperature {samples[-1][2]:.2f}  psensor {samples[-1][5]}  lsensor {samples[-1][6]}")
        ticks = [s[4] for s in samples]
        dticks = [(b - a) & 0xFFFFFFFF for a, b in zip(ticks, ticks[1:])]
        if dticks:
            span = (imu[-1][0] - imu[0][0]) / max(1, sum(dticks))
            print(f"  tick step mean {sum(dticks) / len(dticks):.2f}, host seconds per tick {span:.3e}")
    finally:
        try:
            send(fd, CMD_IMU_OFF)
        except OSError:
            pass
        os.close(fd)


if __name__ == "__main__":
    main()
