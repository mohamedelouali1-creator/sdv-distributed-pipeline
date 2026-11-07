#!/usr/bin/env python3
"""ECU 1 - Dynamics / vehicle command.

Receives the decision directly from the Decision Maker, applies the final
safety clamp and forwards the command to the Webots controller over UDP 6010.
It also publishes dynamics telemetry to the abstraction gateway.

Inputs:
    UDP 6001 : raw dynamics (telemetry + current speed)
    UDP 6011 : fast control feedback (speed, rpm, gear, steering)
    gRPC     : VehicleCommandService, Decision Maker command
Output:
    UDP 6010 : SdvCommand to the Webots controller
    gRPC     : DynamicsTelemetry to the gateway
"""

import argparse
import math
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


class CommandService(sdv_pb2_grpc.VehicleCommandServiceServicer):
    def __init__(self, sock, addr):
        self.lock = threading.Lock()
        self.command = None
        self.received_at = 0.0
        self.count = 0
        self.sock = sock
        self.addr = addr

    def _send(self, cmd, seq_counter):
        frame_seq = int(getattr(cmd, "frame_seq", 0))
        try:
            self.sock.sendto(
                p.pack_command(seq_counter, float(cmd.steering_angle),
                               float(cmd.target_speed_kmh), bool(cmd.enabled),
                               frame_seq),
                self.addr,
            )
        except Exception:
            pass

    def SendCommand(self, request, context):
        command = sdv_pb2.VehicleCommand(
            seq=request.seq,
            sim_time=request.sim_time,
            steering_angle=clamp(float(request.steering_angle), -0.5, 0.5),
            target_speed_kmh=clamp(float(request.target_speed_kmh), 0.0, 250.0),
            enabled=bool(request.enabled),
            frame_seq=request.frame_seq,
        )
        with self.lock:
            self.command = command
            self.received_at = time.monotonic()
            self.count += 1
            seq = self.count
        self._send(command, seq)
        return sdv_pb2.Ack(ok=True, message="command accepted")

    def latest(self):
        with self.lock:
            return self.command, self.received_at, self.count


class ManualCommandService(sdv_pb2_grpc.ManualDriveServiceServicer):
    """Manual driving commands (Drive app -> HCP -> ECU1 -> controller).

    Commands are clamped here (final safety clamp) and forwarded to the
    Webots controller over UDP 6010 with the SDVM magic; the controller
    applies them only in DRIVE_MODE=MANUAL (watchdog fail-safe otherwise).
    """

    def __init__(self, sock, addr):
        self.lock = threading.Lock()
        self.command = None
        self.received_at = 0.0
        self.count = 0
        self.sock = sock
        self.addr = addr

    def _send(self, cmd, seq_counter):
        try:
            self.sock.sendto(
                p.pack_manual_command(seq_counter, float(cmd.steering_angle),
                                      float(cmd.throttle), float(cmd.brake),
                                      int(cmd.gear), int(cmd.mode)),
                self.addr,
            )
        except Exception:
            pass

    def SendCommand(self, request, context):
        command = sdv_pb2.ManualDriveCommand(
            seq=request.seq,
            sim_time=request.sim_time,
            steering_angle=clamp(float(request.steering_angle), -0.5, 0.5),
            throttle=clamp(float(request.throttle), 0.0, 1.0),
            brake=clamp(float(request.brake), 0.0, 1.0),
            gear=int(request.gear),
            mode=p.DRIVE_MODE_MANUAL if int(request.mode) == p.DRIVE_MODE_MANUAL
            else p.DRIVE_MODE_AUTO,
        )
        with self.lock:
            self.command = command
            self.received_at = time.monotonic()
            self.count += 1
            seq = self.count
        self._send(command, seq)
        return sdv_pb2.Ack(ok=True, message="manual command accepted")

    def latest(self):
        with self.lock:
            return self.command, self.received_at, self.count


def start_grpc(listen, sock, addr):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    service = CommandService(sock, addr)
    manual_service = ManualCommandService(sock, addr)
    sdv_pb2_grpc.add_VehicleCommandServiceServicer_to_server(service, server)
    sdv_pb2_grpc.add_ManualDriveServiceServicer_to_server(manual_service, server)
    server.add_insecure_port(listen)
    server.start()
    return server, service, manual_service


def drain_dynamics(sock, reassembler, state):
    while True:
        try:
            data, _ = sock.recvfrom(65535)
        except BlockingIOError:
            break
        msg = reassembler.feed(data)
        if msg is None or msg["domain"] != p.DOMAIN_DYNAMICS:
            continue
        speed = msg["speed_kmh"]
        if math.isfinite(speed):
            state["speed_kmh"] = speed
            state["speed_time"] = time.monotonic()
        state["dynamics"] = msg
        state["dynamics_time"] = time.monotonic()


def drain_feedback(sock, state):
    while True:
        try:
            data, _ = sock.recvfrom(65535)
        except BlockingIOError:
            break
        fb = p.decode_feedback(data)
        if fb is None:
            continue
        state["feedback"] = fb
        state["feedback_time"] = time.monotonic()


def clamp(value, low, high):
    if not math.isfinite(value):
        return 0.0
    return max(low, min(high, value))


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass

    parser = argparse.ArgumentParser(description="SDV ECU1 - Dynamics / command")
    parser.add_argument("--grpc-listen", default="127.0.0.1:50053")
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--telemetry-rate", type=float, default=20.0)
    parser.add_argument("--command-timeout", type=float, default=0.5)
    parser.add_argument("--disabled-brake", type=float, default=0.4)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--logs", action="store_true")
    args = parser.parse_args()
    enable(args.logs)

    dynamics_sock = p.open_socket(p.DOMAIN_DYNAMICS)
    dynamics_sock.setblocking(False)
    feedback_sock = p.open_port(p.FEEDBACK_PORT)
    feedback_sock.setblocking(False)

    command_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    command_addr = (p.HOST, p.COMMAND_PORT)

    reassembler = p.Reassembler(timeout=1.0)
    state = {
        "speed_kmh": 0.0,
        "speed_time": 0.0,
        "feedback": None,
        "feedback_time": 0.0,
        "dynamics": None,
        "dynamics_time": 0.0,
    }

    server, service, manual_service = start_grpc(args.grpc_listen, command_sock, command_addr)
    telemetry = TelemetryPublisher(args.gateway, "ECU1")
    telemetry.start()
    print(
        f"[ECU1] gRPC on {args.grpc_listen} (VehicleCommandService + ManualDriveService) "
        f"| dynamics :{p.DOMAIN_PORTS[p.DOMAIN_DYNAMICS]} "
        f"| feedback :{p.FEEDBACK_PORT} | commands -> :{p.COMMAND_PORT} "
        f"| telemetry -> {args.gateway}",
        flush=True,
    )

    last_steer = 0.0
    seq = 0
    mseq = 0
    last_print = 0.0
    last_telemetry = 0.0
    telemetry_seq = 0
    telemetry_period = 1.0 / args.telemetry_rate if args.telemetry_rate > 0 else 0.0

    period = 0.02  # 50 Hz command computation
    next_tick = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            drain_dynamics(dynamics_sock, reassembler, state)
            drain_feedback(feedback_sock, state)

            cmd, cmd_time, _ = service.latest()
            age = now - cmd_time if cmd_time else 1e9
            timeout = cmd is None or age > args.command_timeout

            enabled = bool(cmd.enabled) if cmd is not None else False
            target_speed = float(cmd.target_speed_kmh) if cmd is not None else 0.0
            target_steer = float(cmd.steering_angle) if cmd is not None else last_steer

            # Relay the DM decision; actuation (cruising speed, brake, slew) is
            # performed by the Webots controller, like autonomous_vehicle.c.
            if not math.isfinite(target_steer):
                target_steer = 0.0
            steer = clamp(target_steer, -0.5, 0.5)
            last_steer = steer

            if not timeout:
                seq += 1
                fs = int(getattr(cmd, "frame_seq", 0))
                command_sock.sendto(
                    p.pack_command(seq, steer, target_speed, enabled, fs), command_addr
                )
            # else: stop sending -> controller watchdog triggers fail-safe (B2)

            # Relay the latest manual command (same watchdog semantics); the
            # controller applies it only in DRIVE_MODE=MANUAL.
            mcmd, mcmd_time, _ = manual_service.latest()
            mcmd_age = now - mcmd_time if mcmd_time else 1e9
            mcmd_timeout = mcmd is None or mcmd_age > args.command_timeout
            if not mcmd_timeout:
                mseq += 1
                command_sock.sendto(
                    p.pack_manual_command(mseq, float(mcmd.steering_angle),
                                          float(mcmd.throttle), float(mcmd.brake),
                                          int(mcmd.gear), int(mcmd.mode)),
                    command_addr,
                )

            now = time.monotonic()
            dynamics = state["dynamics"]
            if (dynamics is not None and telemetry_period > 0
                    and now - last_telemetry >= telemetry_period):
                last_telemetry = now
                telemetry_seq += 1
                pos = dynamics["position"]
                rpy = dynamics["orientation"]
                vel = dynamics["velocity"]
                omega = dynamics["angular_velocity"]
                telemetry.submit(
                    sdv_pb2.TelemetryFrame(
                        dynamics=sdv_pb2.DynamicsTelemetry(
                            seq=telemetry_seq,
                            sim_time=dynamics["time"],
                            position_x=pos[0],
                            position_y=pos[1],
                            position_z=pos[2],
                            roll=rpy[0],
                            pitch=rpy[1],
                            yaw=rpy[2],
                            velocity_x=vel[0],
                            velocity_y=vel[1],
                            velocity_z=vel[2],
                            angular_x=omega[0],
                            angular_y=omega[1],
                            angular_z=omega[2],
                            speed_kmh=dynamics["speed_kmh"],
                        )
                    )
                )

            if args.rate > 0 and now - last_print >= 1.0 / args.rate:
                last_print = now
                speed = state["speed_kmh"]
                rpm = state["feedback"]["rpm"] if state["feedback"] is not None else float("nan")
                rpm_text = f"{rpm:.0f}" if math.isfinite(rpm) else "n/a"
                if mcmd is None:
                    manual_text = "manual=n/a"
                else:
                    manual_text = (f"manual mode={mcmd.mode} gear={mcmd.gear} "
                                   f"thr={mcmd.throttle:.2f} brk={mcmd.brake:.2f} "
                                   f"age={min(mcmd_age, 99.0):.2f}s")
                print(
                    f"[ECU1] v={speed:5.1f}km/h target={target_speed:5.1f} "
                    f"steer={steer:+.3f}rad enabled={enabled} "
                    f"rpm={rpm_text:>6} dm_age={min(age, 99.0):.2f}s "
                    f"{'SAFE-STOP' if timeout else ('RUN' if enabled else 'DISABLED')} "
                    f"{manual_text}",
                    flush=True,
                )

            next_tick += period
            sleep = next_tick - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_tick = time.monotonic()
    except KeyboardInterrupt:
        pass

    server.stop(0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
