#!/usr/bin/env python3
"""Record raw IMU samples from RayNeo glasses to CSV (for checking axes and tuning).

    python3 tools/record.py out.csv --seconds 60

Sends only IMU on (0x01) and IMU off (0x02). Don't run it while rayneod is running:
both would switch the stream on and off.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from probe import CMD_IMU_OFF, CMD_IMU_ON, MAGIC_IN, TYPE_IMU, decode_imu, find_hidraw, frames, send  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=60.0)
    args = ap.parse_args()

    path = find_hidraw()
    if not path:
        sys.exit("RayNeo glasses (1bbb:af50) not found")
    fd = os.open(path, os.O_RDWR)
    n = 0
    t0 = time.monotonic()
    try:
        send(fd, CMD_IMU_ON)
        with open(args.out, "w") as f:
            f.write("t,tick,ax,ay,az,gx,gy,gz\n")
            for t, b in frames(fd, args.seconds):
                if b[0] != MAGIC_IN or b[1] != TYPE_IMU:
                    continue
                acc, gyro, _, _, tick, _, _ = decode_imu(b)
                f.write("%.6f,%d,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n" % (t - t0, tick, *acc, *gyro))
                n += 1
    finally:
        send(fd, CMD_IMU_OFF)
        os.close(fd)
    print(f"recorded {n} samples in {time.monotonic() - t0:.1f} s to {args.out}")


if __name__ == "__main__":
    main()
