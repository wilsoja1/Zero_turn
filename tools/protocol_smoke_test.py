#!/usr/bin/env python3
"""Bench serial smoke test. Defaults to neutral."""

import argparse
import pathlib
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/fastrak_control"))

import serial

from fastrak_control.protocol import FLAG_ARM, TYPE_DRIVE, TYPE_TELEMETRY, FrameScanner, Packet, encode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--left", type=int, default=0)
    parser.add_argument("--right", type=int, default=0)
    args = parser.parse_args()

    if not (-1000 <= args.left <= 1000 and -1000 <= args.right <= 1000):
        raise SystemExit("commands must be in [-1000, 1000]")

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    scanner = FrameScanner()

    for seq in range(20):
        ser.write(encode(Packet(TYPE_DRIVE, seq, 0, 0, FLAG_ARM)))
        time.sleep(0.05)

    print("neutral handshake sent; Ctrl-C to stop")
    seq = 20
    try:
        while True:
            ser.write(encode(Packet(TYPE_DRIVE, seq, args.left, args.right, FLAG_ARM)))
            seq = (seq + 1) & 0xFFFF
            data = ser.read(256)
            for packet in scanner.feed(data):
                if packet.packet_type == TYPE_TELEMETRY:
                    print(packet)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            ser.write(encode(Packet(TYPE_DRIVE, seq, 0, 0, 0)))
            time.sleep(0.05)
        ser.close()


if __name__ == "__main__":
    main()
