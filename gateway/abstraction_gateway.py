#!/usr/bin/env python3
"""Abstraction gateway between the ECUs and the HCP.

Data path:

    ECU3 --gRPC--> Gateway --gRPC--> HCP
    HCP  --gRPC--> Gateway --gRPC--> ECU1

The gateway is the contract boundary: it validates/normalises the perception
frames and clamps the abstract vehicle commands before forwarding them.
"""

import argparse
import math
import os
import sys
import threading
import time
from concurrent import futures

import grpc

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "common")))

import sdv_pb2
import sdv_pb2_grpc


def _clamp(value, low, high):
    if not math.isfinite(value):
        return 0.0
    return max(low, min(high, value))


class Gateway(sdv_pb2_grpc.PerceptionIngestServicer, sdv_pb2_grpc.VehicleCommandServiceServicer, sdv_pb2_grpc.MonitoringIngestServicer):
    def __init__(self, hcp_target, ecu1_target):
        self._hcp_channel = grpc.insecure_channel(hcp_target, options=[('grpc.max_receive_message_length', 64*1024*1024)])
        self._hcp = sdv_pb2_grpc.PerceptionIngestStub(self._hcp_channel)
        self._ecu1_channel = grpc.insecure_channel(ecu1_target, options=[('grpc.max_receive_message_length', 64*1024*1024)])
        self._ecu1 = sdv_pb2_grpc.VehicleCommandServiceStub(self._ecu1_channel)

        self._lock = threading.Lock()
        self.perception_count = 0
        self.command_count = 0
        self.last_perception_time = 0.0
        self.last_error = ""
        self.last_error_time = 0.0

    def _log_error(self, message):
        now = time.monotonic()
        with self._lock:
            if now - self.last_error_time < 1.0:
                return
            self.last_error_time = now
        print(f"[Gateway] {message}", file=sys.stderr, flush=True)

    def Ingest(self, request, context):
        # Abstraction/validation: timestamps must be finite, angles are in rad.
        if not math.isfinite(request.sim_time):
            return sdv_pb2.Ack(ok=False, message="invalid sim_time")

        try:
            ack = self._hcp.Ingest(request, timeout=0.5)
        except grpc.RpcError as exc:
            self._log_error(f"HCP ingest failed: {exc.code().name}")
            return sdv_pb2.Ack(ok=False, message=f"HCP unavailable: {exc.code().name}")

        with self._lock:
            self.perception_count += 1
            self.last_perception_time = request.sim_time
        return ack

    def SendCommand(self, request, context):
        # Abstraction: HCP expresses intent; the gateway enforces vehicle limits.
        if not math.isfinite(request.steering_angle):
            steering = 0.0
        else:
            steering = _clamp(request.steering_angle, -0.5, 0.5)
        speed = _clamp(request.target_speed_kmh, 0.0, 250.0)
        command = sdv_pb2.VehicleCommand(
            seq=request.seq,
            sim_time=request.sim_time,
            steering_angle=steering,
            target_speed_kmh=speed,
            enabled=bool(request.enabled),
            frame_seq=request.frame_seq,
        )

        try:
            ack = self._ecu1.SendCommand(command, timeout=0.5)
        except grpc.RpcError as exc:
            self._log_error(f"ECU1 command failed: {exc.code().name}")
            return sdv_pb2.Ack(ok=False, message=f"ECU1 unavailable: {exc.code().name}")

        with self._lock:
            self.command_count += 1
        return ack


    def Publish(self, request, context):
        # Monitoring path: accept and drop, never block control.
        with self._lock:
            self._monitor_count = getattr(self, "_monitor_count", 0) + 1
        return sdv_pb2.Ack(ok=True, message="monitoring accepted")

def serve(args):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8), options=[('grpc.max_receive_message_length', 64*1024*1024)])
    gateway = Gateway(args.hcp, args.ecu1)
    sdv_pb2_grpc.add_PerceptionIngestServicer_to_server(gateway, server)
    sdv_pb2_grpc.add_VehicleCommandServiceServicer_to_server(gateway, server)
    sdv_pb2_grpc.add_MonitoringIngestServicer_to_server(gateway, server)
    server.add_insecure_port(args.listen)
    server.start()
    print(
        f"[Gateway] listening on {args.listen} | HCP={args.hcp} | ECU1={args.ecu1}",
        flush=True,
    )

    try:
        while True:
            time.sleep(2.0)
            with gateway._lock:
                print(
                    f"[Gateway] perception={gateway.perception_count} "
                    f"commands={gateway.command_count} "
                    f"last_sim={gateway.last_perception_time:.2f}s",
                    flush=True,
                )
    except KeyboardInterrupt:
        pass
    server.stop(0)
    return 0


def main():
    parser = argparse.ArgumentParser(description="SDV abstraction gateway")
    parser.add_argument("--listen", default="127.0.0.1:50051")
    parser.add_argument("--hcp", default="127.0.0.1:50052")
    parser.add_argument("--ecu1", default="127.0.0.1:50053")
    args = parser.parse_args()
    return serve(args)


if __name__ == "__main__":
    sys.exit(main())
