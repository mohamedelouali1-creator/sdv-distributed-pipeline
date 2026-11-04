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

import sdv_pb2
import sdv_protocol as p
from telemetry import TelemetryPublisher
from log import print, enable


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
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--telemetry-rate", type=float, default=10.0)
    parser.add_argument("--logs", action="store_true")
    args = parser.parse_args()
    enable(args.logs)
    min_interval = 1.0 / args.rate if args.rate > 0 else 0.0
    telemetry_period = (
        1.0 / args.telemetry_rate if args.telemetry_rate > 0 else 0.0
    )

    sock = p.open_socket(p.DOMAIN_POWERTRAIN)
    telemetry = TelemetryPublisher(args.gateway, "ECU2")
    telemetry.start()
    print(
        f"ECU2 Powertrain listening on {p.HOST}:{p.DOMAIN_PORTS[p.DOMAIN_POWERTRAIN]} "
        f"| telemetry -> {args.gateway}",
        flush=True,
    )
    reassembler = p.Reassembler()
    last_print = 0.0
    last_telemetry = 0.0
    telemetry_seq = 0

    try:
        while True:
            message, _ = sock.recvfrom(65535)
            msg = reassembler.feed(message)
            if msg is None or msg["domain"] != p.DOMAIN_POWERTRAIN:
                continue
            now = time.monotonic()
            if telemetry_period and now - last_telemetry >= telemetry_period:
                last_telemetry = now
                telemetry_seq += 1
                wheels = msg["wheel_speed"]
                telemetry.submit(
                    sdv_pb2.TelemetryFrame(
                        powertrain=sdv_pb2.PowertrainTelemetry(
                            seq=telemetry_seq,
                            sim_time=msg["time"],
                            rpm=msg["rpm"],
                            gear=msg["gear"],
                            wheel_fl=wheels[0],
                            wheel_fr=wheels[1],
                            wheel_rl=wheels[2],
                            wheel_rr=wheels[3],
                            throttle=msg["throttle"],
                            brake=msg["brake"],
                            torque_nm=msg["torque_nm"],
                        )
                    )
                )
            if min_interval and now - last_print < min_interval:
                continue
            last_print = now
            print(format_message(msg))
    except KeyboardInterrupt:
        print("\nECU2 stopped")
        return 0


if __name__ == "__main__":
    sys.exit(main())
