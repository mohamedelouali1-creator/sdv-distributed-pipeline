#!/usr/bin/env python3
"""ECU 2 - Powertrain.

Binds 127.0.0.1:6002 and prints engine / transmission signals.
"""

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "common")))

import sdv_protocol as p


def format_message(msg):
    rpm = "N/A" if not math.isfinite(msg["rpm"]) else f"{msg['rpm']:.0f}"
    gear = "N/A" if msg["gear"] == -2 else msg["gear"]
    wheels = ", ".join(f"{w:.1f}" for w in msg["wheel_speed"])
    torque = "N/A" if not math.isfinite(msg["torque_nm"]) else f"{msg['torque_nm']:.0f}"
    return (
        f"[ECU2-Powertrain] t={msg['time']:.2f}s seq={msg['seq']} "
        f"rpm={rpm} gear={gear} wheels=[{wheels}]rad/s "
        f"torque={torque}Nm "
        f"thr={msg['throttle']:.2f} brk={msg['brake']:.2f}"
    )


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass

    parser = argparse.ArgumentParser(description="SDV ECU2 - Powertrain")
    parser.add_argument(
        "--rate",
        type=float,
        default=1.0,
        help="print rate in Hz (0 = print every message)",
    )
    args = parser.parse_args()
    min_interval = 1.0 / args.rate if args.rate > 0 else 0.0

    sock = p.open_socket(p.DOMAIN_POWERTRAIN)
    print(f"ECU2 Powertrain listening on {p.HOST}:{p.DOMAIN_PORTS[p.DOMAIN_POWERTRAIN]}")
    reassembler = p.Reassembler()
    last_print = 0.0

    try:
        while True:
            message, _ = sock.recvfrom(65535)
            msg = reassembler.feed(message)
            if msg is None or msg["domain"] != p.DOMAIN_POWERTRAIN:
                continue
            now = time.monotonic()
            if min_interval and now - last_print < min_interval:
                continue
            last_print = now
            print(format_message(msg))
    except KeyboardInterrupt:
        print("\nECU2 stopped")
        return 0


if __name__ == "__main__":
    sys.exit(main())
