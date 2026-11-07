#!/usr/bin/env python3
"""ECU 4 - Body.

Receives body telemetry (lights, wiper, doors, windows, rear dumper) and
forwards body commands from the HCP to the Webots controller.
"""

import argparse
import os
import socket
import sys
import threading
import time
from concurrent import futures

import grpc

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "common")))

import sdv_pb2
import sdv_pb2_grpc
import sdv_protocol as p
from telemetry import TelemetryPublisher
from log import print, enable

INDICATOR_NAMES = {0: "off", 1: "right", 2: "left"}
WIPER_NAMES = {0: "down", 1: "slow", 2: "normal", 3: "fast"}


class BodyCommandService(sdv_pb2_grpc.BodyCommandServiceServicer):
    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = addr
        self.lock = threading.Lock()
        self.seq = 0

    def SendCommand(self, request, context):
        with self.lock:
            self.seq += 1
            frame = p.pack_body_command(
                self.seq,
                int(request.indicator),
                bool(request.hazard),
                bool(request.dipped),
                bool(request.antifog),
                int(request.wiper),
                door_open=list(request.door_open),
                window_position=list(request.window_position),
                rear_dumper=int(request.rear_dumper),
            )
        try:
            self.sock.sendto(frame, self.addr)
        except Exception:
            pass
        return sdv_pb2.Ack(ok=True, message="body command accepted")


def start_grpc(listen, sock, addr):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    service = BodyCommandService(sock, addr)
    sdv_pb2_grpc.add_BodyCommandServiceServicer_to_server(service, server)
    server.add_insecure_port(listen)
    server.start()
    return server, service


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
        f"doors=[{doors}] windows=[{windows}] locked=[{locked}] "
        f"rear_dumper={msg['rear_dumper']}%"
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
    parser.add_argument("--grpc-listen", default="127.0.0.1:50054")
    parser.add_argument("--command-port", type=int, default=p.COMMAND_PORT)
    parser.add_argument("--heartbeat", type=float, default=1.0)
    parser.add_argument("--logs", action="store_true")
    args = parser.parse_args()
    enable(args.logs)
    min_interval = 1.0 / args.rate if args.rate > 0 else 0.0

    sock = p.open_socket(p.DOMAIN_BODY)
    command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    command_addr = (p.HOST, args.command_port)
    server, body_service = start_grpc(args.grpc_listen, command_sock, command_addr)
    telemetry = TelemetryPublisher(args.gateway, "ECU4")
    telemetry.start()
    print(
        f"ECU4 Body listening on {p.HOST}:{p.DOMAIN_PORTS[p.DOMAIN_BODY]} "
        f"| gRPC {args.grpc_listen} | commands -> {args.command_port} "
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
                msg["rear_dumper"],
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
                            rear_dumper=msg["rear_dumper"],
                        )
                    )
                )
            if min_interval and now - last_print < min_interval:
                continue
            last_print = now
            print(format_message(msg))
    except KeyboardInterrupt:
        print("\nECU4 stopped")
        server.stop(0)
        return 0


if __name__ == "__main__":
    sys.exit(main())
