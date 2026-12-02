#!/usr/bin/env python3
"""Scan a Dynamixel bus and report every responding servo.

Examples:
    python3 dxl_check.py
    python3 dxl_check.py --device /dev/u2d2 --baudrate 1000000
    python3 dxl_check.py --start-id 1 --end-id 20

The script exits 0 when at least one servo responds, 1 when none respond,
and 2 when the serial port cannot be opened/configured.
"""

import argparse
import sys

try:
    from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
except ImportError as exc:  # pragma: no cover - depends on the runtime image
    sys.exit(
        "ERROR: the Python 'dynamixel_sdk' module is missing.\n"
        "Inside the container, source ROS first (the module ships with "
        "ros-jazzy-dynamixel-sdk):\n"
        "  source /opt/ros/jazzy/setup.bash\n"
        f"({exc})"
    )


DEFAULT_DEVICE = "/dev/u2d2"
DEFAULT_BAUDRATE = 1000000
DEFAULT_PROTOCOL = 2.0


def parse_args():
    parser = argparse.ArgumentParser(
        description="Ping every Dynamixel ID on a bus and print the responders.",
    )
    parser.add_argument(
        "--device", default=DEFAULT_DEVICE,
        help=f"Serial device (default: {DEFAULT_DEVICE})",
    )
    parser.add_argument(
        "--baudrate", type=int, default=DEFAULT_BAUDRATE,
        help=f"Bus baudrate (default: {DEFAULT_BAUDRATE})",
    )
    parser.add_argument(
        "--protocol", type=float, default=DEFAULT_PROTOCOL,
        help=f"Dynamixel protocol version (default: {DEFAULT_PROTOCOL})",
    )
    parser.add_argument(
        "--start-id", type=int, default=1,
        help="First servo ID to scan (default: 1)",
    )
    parser.add_argument(
        "--end-id", type=int, default=252,
        help="Last servo ID to scan (default: 252)",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if not 0 <= args.start_id <= args.end_id <= 252:
        print("ERROR: require 0 <= start-id <= end-id <= 252", file=sys.stderr)
        return 2

    try:
        port = PortHandler(args.device)
    except Exception as exc:  # pyserial raises FileNotFoundError for a missing device
        print(f"ERROR: cannot open {args.device}: {exc}", file=sys.stderr)
        return 2
    packet = PacketHandler(args.protocol)

    try:
        opened = port.openPort()
    except Exception as exc:
        print(f"ERROR: cannot open {args.device}: {exc}", file=sys.stderr)
        return 2
    if not opened:
        print(f"ERROR: cannot open {args.device}", file=sys.stderr)
        return 2
    try:
        try:
            baud_ok = port.setBaudRate(args.baudrate)
        except Exception as exc:
            print(f"ERROR: cannot set baudrate {args.baudrate}: {exc}", file=sys.stderr)
            return 2
        if not baud_ok:
            print(f"ERROR: cannot set baudrate {args.baudrate}", file=sys.stderr)
            return 2

        found = []
        for dxl_id in range(args.start_id, args.end_id + 1):
            model_number, comm_result, dxl_error = packet.ping(port, dxl_id)
            if comm_result == COMM_SUCCESS:
                found.append((dxl_id, model_number))
                print(f"[OK]   ID {dxl_id:3d}  model {model_number}")
            elif dxl_error != 0:
                print(f"[ERR]  ID {dxl_id:3d}  {packet.getRxPacketError(dxl_error)}")

        print()
        print(
            f"Found {len(found)} servo(s) on {args.device} "
            f"at {args.baudrate} bps (protocol {args.protocol:g})"
        )
        if found:
            print("IDs:", ", ".join(str(dxl_id) for dxl_id, _ in found))
            return 0
        print("No servos responded. Check power, wiring, baudrate, and device path.")
        return 1
    finally:
        port.closePort()


if __name__ == "__main__":
    sys.exit(main())
