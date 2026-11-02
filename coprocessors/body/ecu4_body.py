#!/usr/bin/env python3
"""ECU 4 - Body.

Binds 127.0.0.1:6004 and prints lights / wiper signals.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "common")))

import sdv_protocol as p

INDICATOR_NAMES = {0: "off", 1: "right", 2: "left"}
WIPER_NAMES = {0: "down", 1: "slow", 2: "normal", 3: "fast"}


def format_message(msg):
    indicator = INDICATOR_NAMES.get(msg["indicator"], msg["indicator"])
    wiper = WIPER_NAMES.get(msg["wiper"], msg["wiper"])
    doors = ", ".join(str(v) for v in msg["door_open"])
    windows = ", ".join(f"{v}%" for v in msg["window_position"])
    locked = ", ".join(str(v) for v in msg["door_locked"])
    return (
        f"[ECU4-Body] t={msg['time']:.2f}s seq={msg['seq']} "
        f"indicator={indicator} hazard={msg['hazard']} "
        f"dipped={msg['dipped']} antifog={msg['antifog']} wiper={wiper} "
        f"doors=[{doors}] windows=[{windows}] locked=[{locked}]"
    )


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass

    parser = argparse.ArgumentParser(description="SDV ECU4 - Body")
    parser.add_argument(
        "--rate",
        type=float,
        default=1.0,
        help="print rate in Hz (0 = print every message)",
    )
    args = parser.parse_args()
    min_interval = 1.0 / args.rate if args.rate > 0 else 0.0

    sock = p.open_socket(p.DOMAIN_BODY)
    print(f"ECU4 Body listening on {p.HOST}:{p.DOMAIN_PORTS[p.DOMAIN_BODY]}")
    reassembler = p.Reassembler()
    last_print = 0.0

    try:
        while True:
            message, _ = sock.recvfrom(65535)
            msg = reassembler.feed(message)
            if msg is None or msg["domain"] != p.DOMAIN_BODY:
                continue
            now = time.monotonic()
            if min_interval and now - last_print < min_interval:
                continue
            last_print = now
            print(format_message(msg))
    except KeyboardInterrupt:
        print("\nECU4 stopped")
        return 0


if __name__ == "__main__":
    sys.exit(main())
