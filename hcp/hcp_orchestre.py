#!/usr/bin/env python3
"""HCP orchestrator of the SDV.

The HCP is no longer only the Decision Maker. It now hosts both the driving
decision path and the client application control path:

    ECU3 --gRPC--> HCP --gRPC--> ECU1 --UDP--> Webots (driving decisions)
    Apps --gRPC--> HCP --gRPC--> ECU4 --UDP--> Webots (vehicle body)
    Drive app --gRPC--> HCP --gRPC--> ECU1 --UDP--> Webots (manual driving,
    mode AUTO/MANUAL dynamique via le signal Vehicle.DriveMode)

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
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "gen")))

import sdv_pb2
import sdv_pb2_grpc
from telemetry import TelemetryPublisher
from log import print, enable

from kuksa.val.v2 import val_pb2, val_pb2_grpc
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


class BodyCommandOrchestrator:
    """Body control plane: client app -> HCP -> ECU4 -> vehicle body.

    It keeps the latest domain state in the HCP and forwards every accepted
    body command to the corresponding ECU4 gRPC service.
    """

    _BOOL_SIGNALS = {
        "Vehicle.Body.Lights.Dipped.IsOn": "dipped",
        "Vehicle.Body.Lights.AntiFog.IsOn": "antifog",
        "Vehicle.Body.Lights.Hazard.IsSignalling": "hazard",
        "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignalling": "left_indicator",
        "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignalling": "right_indicator",
        "Vehicle.Cabin.Door.Row1.DriverSide.IsOpen": "door_fl",
        "Vehicle.Cabin.Door.Row1.PassengerSide.IsOpen": "door_fr",
        "Vehicle.Cabin.Door.Row2.DriverSide.IsOpen": "door_rl",
        "Vehicle.Cabin.Door.Row2.PassengerSide.IsOpen": "door_rr",
        "Vehicle.Body.Trunk.Rear.IsOpen": "rear_dumper",
    }
    _UINT_SIGNALS = {
        "Vehicle.Body.Windshield.Wiping.Sweep.Type": "wiper",
        "Vehicle.Cabin.Door.Row1.DriverSide.Window.Position": "window_fl",
        "Vehicle.Cabin.Door.Row1.PassengerSide.Window.Position": "window_fr",
        "Vehicle.Cabin.Door.Row2.DriverSide.Window.Position": "window_rl",
        "Vehicle.Cabin.Door.Row2.PassengerSide.Window.Position": "window_rr",
    }
    _DOOR_INDEX = {"door_fl": 0, "door_fr": 1, "door_rl": 2, "door_rr": 3}
    _WINDOW_INDEX = {"window_fl": 0, "window_fr": 1, "window_rl": 2, "window_rr": 3}

    def __init__(self, ecu4_target):
        self._channel = grpc.insecure_channel(ecu4_target)
        self._ecu4 = sdv_pb2_grpc.BodyCommandServiceStub(self._channel)
        self._lock = threading.Lock()
        self._seq = 0
        self._last_error_time = 0.0
        self._state = {
            "indicator": 0,
            "hazard": False,
            "dipped": False,
            "antifog": False,
            "wiper": 0,
            "door_open": [0, 0, 0, 0],
            "window_position": [0, 0, 0, 0],
            "rear_dumper": 0,
        }

    def stop(self):
        self._channel.close()

    def _log_error(self, message):
        now = time.monotonic()
        with self._lock:
            if now - self._last_error_time < 1.0:
                return
            self._last_error_time = now
        print(f"[HCP-Body] {message}", file=sys.stderr, flush=True)

    def _extract_value(self, value, expected_kind):
        typed = value.WhichOneof("typed_value")
        if typed == "bool":
            if expected_kind == "uint":
                raise ValueError("bool value for uint signal")
            return bool(value.bool)
        if typed in ("uint32", "int32"):
            if expected_kind == "bool":
                raise ValueError("integer value for bool signal")
            return int(value.uint32 if typed == "uint32" else value.int32)
        raise ValueError(f"unsupported value type {typed}")

    def merge_signal(self, path, value):
        if path in self._BOOL_SIGNALS:
            field, kind = self._BOOL_SIGNALS[path], "bool"
        elif path in self._UINT_SIGNALS:
            field, kind = self._UINT_SIGNALS[path], "uint"
        else:
            raise ValueError(f"unsupported body signal {path}")

        parsed = self._extract_value(value, kind)

        with self._lock:
            if field == "left_indicator":
                self._state["indicator"] = 2 if parsed else 0
            elif field == "right_indicator":
                self._state["indicator"] = 1 if parsed else 0
            elif field in self._DOOR_INDEX:
                self._state["door_open"][self._DOOR_INDEX[field]] = 1 if parsed else 0
            elif field in self._WINDOW_INDEX:
                self._state["window_position"][self._WINDOW_INDEX[field]] = max(
                    0, min(100, int(parsed))
                )
            elif field == "rear_dumper":
                self._state["rear_dumper"] = 100 if parsed else 0
            else:
                self._state[field] = parsed
            self._seq += 1
            command = sdv_pb2.BodyCommand(
                seq=self._seq,
                indicator=self._state["indicator"],
                hazard=self._state["hazard"],
                dipped=self._state["dipped"],
                antifog=self._state["antifog"],
                wiper=self._state["wiper"],
                door_open=self._state["door_open"],
                window_position=self._state["window_position"],
                rear_dumper=self._state["rear_dumper"],
            )
        return self._send(command)

    def _send(self, command):
        try:
            self._ecu4.SendCommand(command, timeout=0.2)
        except grpc.RpcError as exc:
            self._log_error(f"ECU4 body command failed: {exc.code().name}")
            return None
        return command

    def send_command(self, command):
        if command is None:
            return None
        return self._send(command)


class DriveOrchestrator:
    """Manual driving control plane: Drive app -> HCP -> ECU1 -> vehicle.

    The Drive app actuates VSS/custom signals via the HCP KUKSA val.v2
    endpoint; every accepted command is merged into a manual-drive state and
    forwarded to the ECU1 `ManualDriveService` (which clamps and relays to the
    Webots controller over UDP 6010 with the SDVM magic).

    Signal mapping (VSS paths, steering angle in degrees like the gateway):
      Vehicle.DriveMode                                uint32  0=AUTO, 1=MANUAL
      Vehicle.Chassis.Accelerator.PedalPosition        uint32  percent 0..100
      Vehicle.Chassis.Brake.PedalPosition              uint32  percent 0..100
      Vehicle.Chassis.SteeringWheel.Angle              float   degrees (+/-30)
      Vehicle.Powertrain.Transmission.SelectedGear     int32   -1=R, 0=N, 1..Fwd
    """

    _UINT_SIGNALS = {
        "Vehicle.DriveMode": "mode",
        "Vehicle.Chassis.Accelerator.PedalPosition": "throttle_pct",
        "Vehicle.Chassis.Brake.PedalPosition": "brake_pct",
    }
    _INT_SIGNALS = {
        "Vehicle.Powertrain.Transmission.SelectedGear": "gear",
    }
    _FLOAT_SIGNALS = {
        "Vehicle.Chassis.SteeringWheel.Angle": "steer_deg",
    }

    def __init__(self, ecu1_target):
        self._channel = grpc.insecure_channel(ecu1_target)
        self._ecu1 = sdv_pb2_grpc.ManualDriveServiceStub(self._channel)
        self._lock = threading.Lock()
        self._seq = 0
        self._last_error_time = 0.0
        self._state = {
            "mode": 0,
            "throttle_pct": 0,
            "brake_pct": 100,  # freinage initial securitaire
            "steer_deg": 0.0,
            "gear": 0,
        }

    def stop(self):
        self._channel.close()

    def _log_error(self, message):
        now = time.monotonic()
        with self._lock:
            if now - self._last_error_time < 1.0:
                return
            self._last_error_time = now
        print(f"[HCP-Drive] {message}", file=sys.stderr, flush=True)

    def _extract_value(self, value, expected_kind):
        typed = value.WhichOneof("typed_value")
        if typed == "bool":
            if expected_kind != "bool":
                raise ValueError("bool value for non-bool signal")
            return bool(value.bool)
        if typed in ("uint32", "int32"):
            if expected_kind == "bool":
                raise ValueError("integer value for bool signal")
            raw = int(value.uint32 if typed == "uint32" else value.int32)
            if expected_kind == "float":
                return float(raw)
            return raw
        if typed == "float":
            return float(value.float)
        raise ValueError(f"unsupported value type {typed}")

    def merge_signal(self, path, value):
        with self._lock:
            if path in self._UINT_SIGNALS:
                field, parsed = self._UINT_SIGNALS[path], int(
                    self._extract_value(value, "uint")
                )
                if field == "mode":
                    parsed = 1 if parsed == 1 else 0
                else:
                    parsed = max(0, min(100, parsed))
                self._state[field] = parsed
            elif path in self._INT_SIGNALS:
                parsed = int(self._extract_value(value, "int"))
                self._state["gear"] = max(-1, min(8, parsed))
            elif path in self._FLOAT_SIGNALS:
                parsed = float(self._extract_value(value, "float"))
                if not math.isfinite(parsed):
                    parsed = 0.0
                self._state["steer_deg"] = max(-180.0, min(180.0, parsed))
            else:
                raise ValueError(f"unsupported drive signal {path}")
            self._seq += 1
            command = sdv_pb2.ManualDriveCommand(
                seq=self._seq,
                sim_time=time.time(),
                steering_angle=math.radians(self._state["steer_deg"]),
                throttle=self._state["throttle_pct"] / 100.0,
                brake=self._state["brake_pct"] / 100.0,
                gear=self._state["gear"],
                mode=self._state["mode"],
            )
        return self._send(command)

    def _send(self, command):
        try:
            self._ecu1.SendCommand(command, timeout=0.2)
        except grpc.RpcError as exc:
            self._log_error(f"ECU1 manual command failed: {exc.code().name}")
            return None
        return command

    def send_command(self, command):
        if command is None:
            return None
        return self._send(command)


class HcpValService(val_pb2_grpc.VALServicer):
    """Minimal KUKSA val.v2 server in the HCP for client body/drive commands."""

    def __init__(self, body, drive):
        self._body = body
        self._drive = drive

    def _signal_path(self, request, context):
        if not request.signal_id.WhichOneof("signal") == "path":
            raise ValueError("signal id without path")
        path = request.signal_id.path
        if not path:
            raise ValueError("empty signal path")
        return path

    def _apply_value(self, path, value):
        # `value` is already a kuksa.val.v2.Value message coming from the
        # request (data_point.value for PublishValue, value for Actuate).
        # Each orchestrator.merge_signal expects that message directly.
        try:
            self._body.merge_signal(path, value)
            return
        except ValueError:
            pass
        self._drive.merge_signal(path, value)

    def PublishValue(self, request, context):
        path = self._signal_path(request, context)
        value = request.data_point.value
        self._apply_value(path, value)
        return val_pb2.PublishValueResponse()

    def Actuate(self, request, context):
        path = self._signal_path(request, context)
        value = request.value
        self._apply_value(path, value)
        return val_pb2.ActuateResponse()

    def GetValue(self, request, context):
        path = self._signal_path(request, context)
        return val_pb2.GetValueResponse(
            data_point=val_pb2.Datapoint(value=val_pb2.Value(bool=False))
        )

    def GetServerInfo(self, request, context):
        return val_pb2.GetServerInfoResponse(
            name="SDV-HCP",
            version="0.1",
        )

def serve(args):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    decision_maker = DecisionMaker(args.ecu1, args.gateway, args.target_speed)
    body = BodyCommandOrchestrator(args.ecu4)
    drive = DriveOrchestrator(args.ecu1)
    val_service = HcpValService(body, drive)
    sdv_pb2_grpc.add_DecisionIngestServicer_to_server(decision_maker, server)
    val_pb2_grpc.add_VALServicer_to_server(val_service, server)
    server.add_insecure_port(args.listen)
    server.start()
    print(
        f"[HCP] listening on {args.listen} | ECU1={args.ecu1} | ECU4={args.ecu4} "
        f"| telemetry={args.gateway} | target={args.target_speed:.0f}km/h "
        f"| driving {1.0 / COMMAND_PERIOD:.0f}Hz",
        flush=True,
    )
    try:
        while not decision_maker._stop.wait(1.0):
            pass
    except KeyboardInterrupt:
        pass
    decision_maker.stop()
    body.stop()
    drive.stop()
    server.stop(0)
    return 0


def main():
    parser = argparse.ArgumentParser(description="SDV Decision Maker")
    parser.add_argument("--listen", default="127.0.0.1:50052")
    parser.add_argument("--ecu1", default="127.0.0.1:50053")
    parser.add_argument("--ecu4", default="127.0.0.1:50054")
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--target-speed", type=float, default=60.0)
    parser.add_argument("--logs", action="store_true")
    args = parser.parse_args()
    enable(args.logs)
    return serve(args)


if __name__ == "__main__":
    sys.exit(main())
