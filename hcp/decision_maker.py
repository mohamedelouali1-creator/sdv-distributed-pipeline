#!/usr/bin/env python3
"""Decision Maker (DM) of the SDV.

Control path:

    ECU3 --gRPC--> Decision Maker --gRPC--> ECU1 --UDP--> Webots

It keeps the same driving policy as the former Webots controller (yellow-line
PID + basic obstacle/radar safety). It consumes processed perception only and
sends its decisions and telemetry independently:

  * commands go directly to ECU1 at a fixed 50 Hz;
  * decision telemetry goes to the abstraction gateway at 20 Hz;
  * console output is limited to 1 Hz.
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
from telemetry import TelemetryPublisher

PERCEPTION_TIMEOUT = 0.5
COMMAND_PERIOD = 0.02
TELEMETRY_PERIOD = 0.05


def _show(value, spec):
    if value is None or not math.isfinite(value):
        return "n/a"
    return format(value, spec)


class LinePID:
    """Same gains/structure as the former C line-following PID."""

    KP = 0.25
    KI = 0.006
    KD = 2.0
    INTEGRAL_LIMIT = 30.0

    def __init__(self):
        self.old = 0.0
        self.integral = 0.0
        self.reset_needed = False

    def reset(self):
        self.reset_needed = True

    def update(self, angle):
        if self.reset_needed:
            self.old = angle
            self.integral = 0.0
            self.reset_needed = False

        if (math.copysign(1.0, angle) < 0) != (math.copysign(1.0, self.old) < 0):
            self.integral = 0.0

        diff = angle - self.old
        if -self.INTEGRAL_LIMIT < self.integral < self.INTEGRAL_LIMIT:
            self.integral += angle
        self.old = angle
        return self.KP * angle + self.KI * self.integral + self.KD * diff


class DecisionMaker(sdv_pb2_grpc.DecisionIngestServicer):
    def __init__(self, ecu1_target, telemetry_target, base_speed_kmh):
        self._ecu1_channel = grpc.insecure_channel(ecu1_target)
        self._ecu1 = sdv_pb2_grpc.VehicleCommandServiceStub(self._ecu1_channel)
        self._telemetry = TelemetryPublisher(telemetry_target, "DM")
        self._telemetry.start()

        self._lock = threading.RLock()
        self._pid = LinePID()
        self._seq = 0
        self._steering_state = 0.0
        self._last_frame_seq = 0
        self._last_decision = (0.0, float(base_speed_kmh), True)
        self._last_decision_time = 0.0
        self._base_speed = base_speed_kmh
        self._last_error_time = 0.0
        self._frames = 0
        self._commands = 0
        self._last_print = 0.0
        self._last_telemetry = 0.0
        self._telemetry_seq = 0
        self._last_mode = "NORMAL"

        self._latest = None
        self._latest_time = 0.0
        self._decision = (0.0, 0.0, False)

        self._stop = threading.Event()
        self._control = threading.Thread(
            target=self._control_loop, name="dm-command", daemon=True
        )
        self._control.start()

    def stop(self):
        self._stop.set()
        self._control.join(timeout=2.0)

    def _log_error(self, message):
        now = time.monotonic()
        with self._lock:
            if now - self._last_error_time < 1.0:
                return
            self._last_error_time = now
        print(f"[DM] {message}", file=sys.stderr, flush=True)

    def _mode_for(self, request, enabled):
        if not enabled:
            return "STOP"
        processed = request.processed
        if (processed.obstacle_detected
                and math.isfinite(processed.obstacle_distance)
                and math.isfinite(processed.obstacle_angle)):
            return "OBSTACLE"
        return "NORMAL"

    def _publish_telemetry(self, sim_time, steer, target_speed, enabled, frame_seq, mode, now):
        with self._lock:
            if now - self._last_telemetry < TELEMETRY_PERIOD:
                return
            self._last_telemetry = now
            self._telemetry_seq += 1
            frame = sdv_pb2.TelemetryFrame(
                decision=sdv_pb2.DecisionTelemetry(
                    seq=self._telemetry_seq,
                    sim_time=sim_time,
                    steering_angle=steer,
                    target_speed_kmh=target_speed,
                    enabled=enabled,
                    frame_seq=frame_seq,
                    mode=mode,
                )
            )
        self._telemetry.submit(frame)

    def _set_steering(self, wheel):
        if not math.isfinite(wheel):
            wheel = 0.0
        s = self._steering_state
        wheel = max(s - 0.1, min(s + 0.1, wheel))
        self._steering_state = wheel  # etat non clampé, comme en C
        return max(-0.5, min(0.5, wheel))

    def _decide_frame(self, p):
        st = self._steering_state
        line_ok = p.line_detected and math.isfinite(p.yellow_line_angle)
        obstacle = (p.obstacle_detected and math.isfinite(p.obstacle_distance)
                    and math.isfinite(p.obstacle_angle))
        enabled, speed = True, float(self._base_speed)
        if obstacle:
            dist = max(p.obstacle_distance, 0.1)
            ang = p.obstacle_angle
            obs = st
            if 0.0 < ang < 0.4:
                obs = st + (ang - 0.25) / dist
            elif ang > -0.4:
                obs = st + (ang + 0.25) / dist
            steer = st
            if line_ok:
                ls = self._pid.update(p.yellow_line_angle)
                if obs > 0 and ls > 0:
                    steer = max(obs, ls)
                elif obs < 0 and ls < 0:
                    steer = min(obs, ls)
                # sinon : steer = steering_angle (comme le C)
            else:
                self._pid.reset()
            out = self._set_steering(steer)
        elif line_ok:
            out = self._set_steering(self._pid.update(p.yellow_line_angle))
        else:
            self._pid.reset()
            enabled, speed = False, 0.0  # frein 0.4, direction inchangée
            out = max(-0.5, min(0.5, self._steering_state))
        return out, speed, enabled

    def _send_command_now(self, request, decision, now):
        steer, target_speed, enabled = decision
        age = 0.0
        if self._latest_time:
            age = now - self._latest_time
        timed_out = self._latest is None or age > PERCEPTION_TIMEOUT
        if timed_out:
            enabled = False
            target_speed = 0.0
        frame_seq = int(getattr(request.processed, "frame_seq", 0))
        mode = "FAILSAFE" if timed_out else self._mode_for(request, enabled)
        with self._lock:
            self._last_mode = mode
            self._seq += 1
            command = sdv_pb2.VehicleCommand(
                seq=self._seq,
                sim_time=request.sim_time,
                steering_angle=steer,
                target_speed_kmh=target_speed,
                enabled=enabled,
                frame_seq=frame_seq,
            )
        try:
            self._ecu1.SendCommand(command, timeout=0.2)
            with self._lock:
                self._commands += 1
        except grpc.RpcError as exc:
            self._log_error(f"ECU1 command failed: {exc.code().name}")
        self._publish_telemetry(
            request.sim_time, steer, target_speed, enabled, frame_seq, mode, now
        )

    def Ingest(self, request, context):
        now = time.monotonic()
        with self._lock:
            self._frames += 1
            self._latest = request
            self._latest_time = now
            p = request.processed
            frame_seq = int(getattr(p, "frame_seq", 0))
            if frame_seq != 0 and frame_seq == self._last_frame_seq:
                # duplicate frame: reuse last decision
                decision = self._last_decision
            else:
                if frame_seq != 0:
                    self._last_frame_seq = frame_seq
                decision = self._decide_frame(p)
                self._last_decision = decision
                self._last_decision_time = now
            self._decision = decision

        # Send command immediately for this frame, out of lock.
        self._send_command_now(request, decision, now)

        with self._lock:
            if now - self._last_print >= 1.0:
                self._last_print = now
                p = request.processed
                print(
                    f"[DM] t={request.sim_time:.2f}s frames={self._frames} "
                    f"cmds={self._commands} line={p.line_detected} "
                    f"angle={_show(p.yellow_line_angle, '+.3f')}rad "
                    f"obs={p.obstacle_detected} "
                    f"dist={_show(p.obstacle_distance, '.1f')}m "
                    f"radar={p.radar_count} ttc={_show(p.radar_ttc, '.2f')}s "
                    f"-> steer={decision[0]:+.3f} "
                    f"speed={decision[1]:.0f} enabled={decision[2]}",
                    flush=True,
                )
        return sdv_pb2.Ack(ok=True, message="perception accepted")

    def _control_loop(self):
        next_tick = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                latest = self._latest
                age = now - self._latest_time if self._latest_time else 1e9
                steer, target_speed, enabled = self._decision
                timed_out = latest is None or age > PERCEPTION_TIMEOUT

                if timed_out:
                    enabled = False
                    target_speed = 0.0

                frame_seq = 0
                sim_time = 0.0
                if latest is not None:
                    frame_seq = int(getattr(latest.processed, "frame_seq", 0))
                    sim_time = latest.sim_time

                mode = "FAILSAFE" if timed_out else self._mode_for(latest, enabled)
                self._last_mode = mode
                self._seq += 1
                command = sdv_pb2.VehicleCommand(
                    seq=self._seq,
                    sim_time=sim_time,
                    steering_angle=steer,
                    target_speed_kmh=target_speed,
                    enabled=enabled,
                    frame_seq=frame_seq,
                )

            try:
                self._ecu1.SendCommand(command, timeout=0.2)
                with self._lock:
                    self._commands += 1
            except grpc.RpcError as exc:
                self._log_error(f"ECU1 command failed: {exc.code().name}")

            self._publish_telemetry(
                sim_time, steer, target_speed, enabled, frame_seq, mode, now
            )

            next_tick += COMMAND_PERIOD
            sleep = next_tick - time.monotonic()
            if sleep > 0.0:
                time.sleep(sleep)
            else:
                next_tick = time.monotonic()


def serve(args):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    decision_maker = DecisionMaker(args.ecu1, args.gateway, args.target_speed)
    sdv_pb2_grpc.add_DecisionIngestServicer_to_server(decision_maker, server)
    server.add_insecure_port(args.listen)
    server.start()
    print(
        f"[DM] listening on {args.listen} | ECU1={args.ecu1} "
        f"| telemetry={args.gateway} | target={args.target_speed:.0f}km/h "
        f"| commands {1.0 / COMMAND_PERIOD:.0f}Hz",
        flush=True,
    )
    try:
        while not decision_maker._stop.wait(1.0):
            pass
    except KeyboardInterrupt:
        pass
    decision_maker.stop()
    server.stop(0)
    return 0


def main():
    parser = argparse.ArgumentParser(description="SDV Decision Maker")
    parser.add_argument("--listen", default="127.0.0.1:50052")
    parser.add_argument("--ecu1", default="127.0.0.1:50053")
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--target-speed", type=float, default=60.0)
    args = parser.parse_args()
    return serve(args)


if __name__ == "__main__":
    sys.exit(main())
