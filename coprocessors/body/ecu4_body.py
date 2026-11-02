#!/usr/bin/env python3
"""ECU 4 - Body.

Binds 127.0.0.1:6004 and prints lights / wiper signals.
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "common")))

import sdv_pb2
import sdv_protocol as p
from telemetry import TelemetryPublisher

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
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--heartbeat", type=float, default=1.0)
    args = parser.parse_args()
    min_interval = 1.0 / args.rate if args.rate > 0 else 0.0

    sock = p.open_socket(p.DOMAIN_BODY)
    telemetry = TelemetryPublisher(args.gateway, "ECU4")
    telemetry.start()
    print(
        f"ECU4 Body listening on {p.HOST}:{p.DOMAIN_PORTS[p.DOMAIN_BODY]} "
        f"| telemetry -> {args.gateway}",
        flush=True,
    )
    reassembler = p.Reassembler()
    last_print = 0.0
    last_body = None
    last_body_time = 0.0
    telemetry_seq = 0

    try:
        while True:
            message, _ = sock.recvfrom(65535)
            msg = reassembler.feed(message)
            if msg is None or msg["domain"] != p.DOMAIN_BODY:
                continue
            now = time.monotonic()
            signature = (
                msg["indicator"], msg["hazard"], msg["dipped"], msg["antifog"],
                msg["wiper"], tuple(msg["door_open"]),
                tuple(msg["window_position"]), tuple(msg["door_locked"]),
            )
            if (signature != last_body
                    or now - last_body_time >= args.heartbeat):
                last_body = signature
                last_body_time = now
                telemetry_seq += 1
                telemetry.submit(
                    sdv_pb2.TelemetryFrame(
                        body=sdv_pb2.BodyTelemetry(
                            seq=telemetry_seq,
                            sim_time=msg["time"],
                            indicator=msg["indicator"],
                            hazard=msg["hazard"],
                            dipped=msg["dipped"],
                            antifog=msg["antifog"],
                            wiper=msg["wiper"],
                            door_open=msg["door_open"],
                            window_position=msg["window_position"],
                            door_locked=msg["door_locked"],
                        )
                    )
                )
            if min_interval and now - last_print < min_interval:
                continue
            last_print = now
            print(format_message(msg))
    except KeyboardInterrupt:
        print("\nECU4 stopped")
        return 0


if __name__ == "__main__":
    sys.exit(main())
