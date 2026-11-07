#!/usr/bin/env python3
"""Abstraction gateway for SDV telemetry.

The gateway stays off the driving control path:

    ECU3 --gRPC--> HCP --gRPC--> ECU1 --UDP--> Webots

It receives scalar telemetry from the four ECUs and the Decision Maker,
normalizes units, separates sources and pushes them to KUKSA DataBroker. Raw
camera/LiDAR frames stay on the monitoring channel for client applications.

    ECU1/ECU2/ECU3/ECU4/DM --gRPC--> Gateway --> KUKSA DataBroker
    ECU3 raw frames        --gRPC--> Gateway MonitoringIngest
"""

import argparse
import math
import os
import queue
import sys
import threading
import time
from concurrent import futures

import grpc

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "common")))
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "gen")))

import sdv_pb2
import sdv_pb2_grpc
from log import print, enable

from kuksa.val.v2 import types_pb2, val_pb2, val_pb2_grpc

WHEEL_RADIUS_M = 0.75
SOURCES = ("dynamics", "powertrain", "adas", "body", "decision")
INDICATOR_NAMES = {0: "off", 1: "right", 2: "left"}
WIPER_NAMES = {0: "down", 1: "slow", 2: "normal", 3: "fast"}
WIPER_VSS = {0: "OFF", 1: "SLOW", 2: "MEDIUM", 3: "FAST"}

VSS_SIGNALS = {
    "dynamics": [
        ("speed_kmh", "Vehicle.Speed", "float"),
        ("roll_deg", "Vehicle.AngularVelocity.Roll", "float"),
        ("pitch_deg", "Vehicle.AngularVelocity.Pitch", "float"),
        ("yaw_deg", "Vehicle.AngularVelocity.Yaw", "float"),
    ],
    "powertrain": [
        ("rpm", "Vehicle.Powertrain.CombustionEngine.Speed", "uint32"),
        ("torque_nm", "Vehicle.Powertrain.CombustionEngine.Torque", "uint32"),
        ("gear", "Vehicle.Powertrain.Transmission.SelectedGear", "int32"),
        ("wheel_fl_kmh", "Vehicle.Chassis.Axle.Row1.Wheel.Left.Speed", "float"),
        ("wheel_fr_kmh", "Vehicle.Chassis.Axle.Row1.Wheel.Right.Speed", "float"),
        ("wheel_rl_kmh", "Vehicle.Chassis.Axle.Row2.Wheel.Left.Speed", "float"),
        ("wheel_rr_kmh", "Vehicle.Chassis.Axle.Row2.Wheel.Right.Speed", "float"),
        ("throttle_pct", "Vehicle.Chassis.Accelerator.PedalPosition", "uint32"),
        ("brake_pct", "Vehicle.Chassis.Brake.PedalPosition", "uint32"),
    ],
    "adas": [
        ("line_detected", "Vehicle.ADAS.LaneDepartureDetection.IsWarning", "bool"),
    ],
    "body": [
        ("dipped", "Vehicle.Body.Lights.Beam.Low.IsOn", "bool"),
        ("antifog", "Vehicle.Body.Lights.Fog.Front.IsOn", "bool"),
        ("hazard", "Vehicle.Body.Lights.Hazard.IsSignaling", "bool"),
        ("turn_right", "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignaling", "bool"),
        ("turn_left", "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignaling", "bool"),
        ("wiper_mode", "Vehicle.Body.Windshield.Front.Wiping.Mode", "string"),
    ],
    "decision": [
        ("steer_deg", "Vehicle.Chassis.SteeringWheel.Angle", "int32"),
        ("target_kmh", "Vehicle.ADAS.CruiseControl.SpeedSet", "float"),
        ("enabled", "Vehicle.ADAS.CruiseControl.IsActive", "bool"),
    ],
}

# Door order in SdvBody: FL, FR, RL, RR.
BODY_DOOR_PATHS = (
    "Vehicle.Cabin.Door.Row1.DriverSide",
    "Vehicle.Cabin.Door.Row1.PassengerSide",
    "Vehicle.Cabin.Door.Row2.DriverSide",
    "Vehicle.Cabin.Door.Row2.PassengerSide",
)


def _finite(value):
    return value if value is not None and math.isfinite(value) else None


def _fmt(value, spec, unit=""):
    value = _finite(value)
    if value is None:
        return "n/a"
    return f"{value:{spec}}{unit}"


def _fmt_tuple(values, spec, unit=""):
    return "(" + ", ".join(_fmt(v, spec) for v in values) + ")" + unit


class GatewayState:
    """Latest normalized sample per source, protected by one lock."""

    def __init__(self):
        self.lock = threading.Lock()
        self.latest = {source: None for source in SOURCES}
        self.updated = {source: 0.0 for source in SOURCES}
        self.counts = {source: 0 for source in SOURCES}
        self.monitor_count = 0
        self.last_error_time = 0.0

    def log_error(self, message):
        now = time.monotonic()
        with self.lock:
            if now - self.last_error_time < 1.0:
                return
            self.last_error_time = now
        print(f"[Gateway] {message}", file=sys.stderr, flush=True)

    def record(self, source, sim_time, normalized):
        with self.lock:
            self.latest[source] = (sim_time, normalized)
            self.updated[source] = time.monotonic()
            self.counts[source] += 1

    def record_monitor(self):
        with self.lock:
            self.monitor_count += 1


def _normalize_dynamics(msg):
    roll, pitch, yaw = (math.degrees(v) for v in (msg.roll, msg.pitch, msg.yaw))
    return {
        "speed_kmh": _finite(msg.speed_kmh),
        "rpy_deg": tuple((roll, pitch, yaw)),
        "velocity_mps": tuple((msg.velocity_x, msg.velocity_y, msg.velocity_z)),
        "omega_deg_s": tuple(
            math.degrees(v) for v in (msg.angular_x, msg.angular_y, msg.angular_z)
        ),
        "roll_deg": roll,
        "pitch_deg": pitch,
        "yaw_deg": yaw,
    }


def _normalize_powertrain(msg):
    wheel_kmh = tuple(
        v * WHEEL_RADIUS_M * 3.6
        for v in (msg.wheel_fl, msg.wheel_fr, msg.wheel_rl, msg.wheel_rr)
    )
    throttle = _finite(msg.throttle)
    brake = _finite(msg.brake)
    gear = int(msg.gear)
    throttle_pct = throttle * 100.0 if throttle is not None else None
    brake_pct = brake * 100.0 if brake is not None else None
    return {
        "rpm": _finite(msg.rpm),
        "gear": None if gear == -2 else gear,
        "wheel_kmh": wheel_kmh,
        "wheel_fl_kmh": wheel_kmh[0],
        "wheel_fr_kmh": wheel_kmh[1],
        "wheel_rl_kmh": wheel_kmh[2],
        "wheel_rr_kmh": wheel_kmh[3],
        "throttle_pct": throttle_pct,
        "brake_pct": brake_pct,
        "torque_nm": _finite(msg.torque_nm),
    }


def _normalize_adas(msg):
    line_angle = _finite(msg.yellow_line_angle) if msg.line_detected else None
    obstacle_angle = _finite(msg.obstacle_angle) if msg.obstacle_detected else None
    obstacle_distance = _finite(msg.obstacle_distance) if msg.obstacle_detected else None
    return {
        "line_deg": math.degrees(line_angle) if line_angle is not None else None,
        "line_detected": bool(msg.line_detected),
        "obstacle_deg": math.degrees(obstacle_angle) if obstacle_angle is not None else None,
        "obstacle_m": obstacle_distance,
        "obstacle_detected": bool(msg.obstacle_detected),
        "radar_count": int(msg.radar_count),
        "radar_distance_m": _finite(msg.radar_nearest_distance),
        "radar_speed_mps": _finite(msg.radar_nearest_speed),
        "radar_ttc_s": _finite(msg.radar_ttc),
        "camera_seq": int(msg.camera_seq),
        "lidar_seq": int(msg.lidar_seq),
        "frame_seq": int(msg.frame_seq),
    }


def _normalize_body(msg):
    indicator = int(msg.indicator)
    wiper = WIPER_NAMES.get(int(msg.wiper), str(msg.wiper))
    return {
        "indicator": INDICATOR_NAMES.get(indicator, str(indicator)),
        "hazard": bool(msg.hazard),
        "dipped": bool(msg.dipped),
        "antifog": bool(msg.antifog),
        "wiper": wiper,
        "wiper_mode": WIPER_VSS.get(int(msg.wiper), str(msg.wiper)),
        "turn_right": bool(indicator == 1),
        "turn_left": bool(indicator == 2),
        "doors": list(msg.door_open),
        "windows": list(msg.window_position),
        "locked": list(msg.door_locked),
        "rear_dumper": int(msg.rear_dumper),
    }


def _normalize_decision(msg):
    steer = _finite(msg.steering_angle)
    return {
        "steer_deg": math.degrees(steer) if steer is not None else None,
        "target_kmh": _finite(msg.target_speed_kmh),
        "enabled": bool(msg.enabled),
        "frame_seq": int(msg.frame_seq),
        "mode": msg.mode or "n/a",
    }


class DatabrokerPublisher(threading.Thread):
    """Publishes VSS-normalized signals to the KUKSA DataBroker.

    Signals are grouped by source and sent with a tiny per-source delay so
    the gateway keeps a bounded control-path footprint.
    """

    def __init__(self, state, endpoint, rate=10.0):
        super().__init__(name="gateway-databroker", daemon=True)
        self._state = state
        self._stub = val_pb2_grpc.VALStub(grpc.insecure_channel(endpoint))
        self._period = 1.0 / rate if rate > 0 else 0.0
        self._last_error = 0.0
        self.sent = 0
        self.failed = 0

    def _publish(self, path, kind, value, sim_time):
        try:
            request = val_pb2.PublishValueRequest()
            request.signal_id.path = path
            datapoint = request.data_point
            datapoint.timestamp.seconds = int(sim_time)
            datapoint.timestamp.nanos = int((sim_time % 1.0) * 1e9)
            if kind == "bool":
                datapoint.value.bool = bool(value)
            elif kind == "int32":
                datapoint.value.int32 = int(value)
            elif kind == "uint32":
                datapoint.value.uint32 = int(value)
            elif kind == "string":
                datapoint.value.string = str(value)
            else:
                datapoint.value.float = float(value)
            self._stub.PublishValue(request, timeout=0.2)
            self.sent += 1
            return True
        except grpc.RpcError as exc:
            self.failed += 1
            now = time.monotonic()
            if now - self._last_error >= 1.0:
                self._last_error = now
                print(f"[GW-Broker] {path} failed: {exc.code().name}", file=sys.stderr, flush=True)
            return False

    def _publish_source(self, source, sim_time, data):
        for field, path, kind in VSS_SIGNALS[source]:
            value = data.get(field, None)
            if value is None:
                continue
            self._publish(path, kind, value, sim_time)

        if source == "body":
            doors = data.get("doors") or []
            windows = data.get("windows") or []
            locked = data.get("locked") or []
            for index, base in enumerate(BODY_DOOR_PATHS):
                if index < len(doors):
                    self._publish(f"{base}.IsOpen", "bool", bool(doors[index]), sim_time)
                if index < len(windows):
                    self._publish(
                        f"{base}.Window.Position", "uint32", int(windows[index]), sim_time
                    )
                if index < len(locked):
                    self._publish(
                        f"{base}.IsLocked", "bool", bool(locked[index]), sim_time
                    )
            rear_dumper = data.get("rear_dumper")
            if rear_dumper is not None:
                self._publish(
                    "Vehicle.Body.Trunk.Rear.IsOpen",
                    "bool",
                    int(rear_dumper) > 50,
                    sim_time,
                )

    def run(self):
        while True:
            now = time.monotonic()
            snapshot = {}
            for source in SOURCES:
                with self._state.lock:
                    sample = self._state.latest[source]
                if sample is None:
                    continue
                snapshot[source] = sample
            for source, (sim_time, data) in snapshot.items():
                self._publish_source(source, sim_time, data)
            if self._period > 0:
                elapsed = time.monotonic() - now
                sleep_for = max(0.0, self._period - elapsed)
                time.sleep(sleep_for)


def _format_source(source, sim_time, data):
    timestamp = _fmt(sim_time, ".2f", "s")
    if source == "dynamics":
        return (
            f"[GW][DYNAMICS] t={timestamp} speed={_fmt(data['speed_kmh'], '.1f', 'km/h')} "
            f"rpy={_fmt_tuple(data['rpy_deg'], '.1f', 'deg')} "
            f"vel={_fmt_tuple(data['velocity_mps'], '.2f', 'm/s')} "
            f"omega={_fmt_tuple(data['omega_deg_s'], '.1f', 'deg/s')}"
        )
    if source == "powertrain":
        return (
            f"[GW][POWERTRAIN] t={timestamp} rpm={_fmt(data['rpm'], '.0f')} "
            f"gear={data['gear'] if data['gear'] is not None else 'n/a'} "
            f"wheels={_fmt_tuple(data['wheel_kmh'], '.1f', 'km/h')} "
            f"thr={_fmt(data['throttle_pct'], '.0f', '%')} "
            f"brk={_fmt(data['brake_pct'], '.0f', '%')} "
            f"torque={_fmt(data['torque_nm'], '.0f', 'Nm')}"
        )
    if source == "adas":
        return (
            f"[GW][ADAS] t={timestamp} line={_fmt(data['line_deg'], '+.1f', 'deg')} "
            f"detected={data['line_detected']} "
            f"obs={_fmt(data['obstacle_m'], '.1f', 'm')}/"
            f"{_fmt(data['obstacle_deg'], '+.1f', 'deg')} "
            f"radar={data['radar_count']} "
            f"dist={_fmt(data['radar_distance_m'], '.1f', 'm')} "
            f"ttc={_fmt(data['radar_ttc_s'], '.2f', 's')} "
            f"frame={data['frame_seq']}"
        )
    if source == "body":
        doors = "".join("1" if value else "0" for value in data["doors"]) or "n/a"
        windows = ",".join(str(value) for value in data["windows"]) or "n/a"
        locked = "".join("1" if value else "0" for value in data["locked"]) or "n/a"
        return (
            f"[GW][BODY] t={timestamp} indicator={data['indicator']} "
            f"hazard={data['hazard']} low={data['dipped']} fog={data['antifog']} "
            f"wiper={data['wiper']} doors={doors} windows={windows} locked={locked}"
        )
    return (
        f"[GW][DM] t={timestamp} steer={_fmt(data['steer_deg'], '+.1f', 'deg')} "
        f"target={_fmt(data['target_kmh'], '.0f', 'km/h')} "
        f"enabled={data['enabled']} mode={data['mode']} frame={data['frame_seq']}"
    )


def _print_loop(state, stop_event, period):
    while not stop_event.wait(period):
        now = time.monotonic()
        with state.lock:
            snapshot = {
                source: (state.latest[source], state.updated[source])
                for source in SOURCES
            }
            monitor_count = state.monitor_count
        for source in SOURCES:
            sample, updated = snapshot[source]
            if sample is None or now - updated > 2.0:
                print(f"[GW][{source.upper()}] n/a", flush=True)
            else:
                sim_time, data = sample
                print(_format_source(source, sim_time, data), flush=True)
        print(f"[GW][RAW] monitoring_frames={monitor_count}", flush=True)


class TelemetryService(sdv_pb2_grpc.TelemetryIngestServicer):
    def __init__(self, state):
        self._state = state

    def Publish(self, request, context):
        source = request.WhichOneof("data")
        if source is None:
            return sdv_pb2.Ack(ok=False, message="empty telemetry frame")

        msg = getattr(request, source)
        if not math.isfinite(msg.sim_time):
            return sdv_pb2.Ack(ok=False, message="invalid sim_time")
        if source == "dynamics":
            normalized = _normalize_dynamics(msg)
        elif source == "powertrain":
            normalized = _normalize_powertrain(msg)
        elif source == "adas":
            normalized = _normalize_adas(msg)
        elif source == "body":
            normalized = _normalize_body(msg)
        else:
            normalized = _normalize_decision(msg)

        self._state.record(source, msg.sim_time, normalized)
        return sdv_pb2.Ack(ok=True, message=f"{source} accepted")


class MonitoringBroadcaster:
    """Fan-out raw frames to monitoring stream subscribers."""

    def __init__(self, max_queue=4):
        self._max_queue = max_queue
        self._lock = threading.Lock()
        self._queues = []

    def subscribe(self):
        q = queue.Queue(maxsize=self._max_queue)
        with self._lock:
            self._queues.append(q)
        return q

    def unsubscribe(self, q):
        with self._lock:
            try:
                self._queues.remove(q)
            except ValueError:
                pass

    def publish(self, bundle):
        with self._lock:
            queues = list(self._queues)
        for q in queues:
            try:
                q.put_nowait(bundle)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(bundle)
                except (queue.Empty, queue.Full):
                    pass


class MonitoringService(sdv_pb2_grpc.MonitoringIngestServicer):
    def __init__(self, state, broadcaster):
        self._state = state
        self._broadcaster = broadcaster

    def Publish(self, request, context):
        self._state.record_monitor()
        self._broadcaster.publish(request)
        return sdv_pb2.Ack(ok=True, message="monitoring accepted")


class MonitoringStreamService(sdv_pb2_grpc.MonitoringStreamServicer):
    def __init__(self, broadcaster):
        self._broadcaster = broadcaster

    def Subscribe(self, request, context):
        q = self._broadcaster.subscribe()
        try:
            while context.is_active():
                try:
                    yield q.get(timeout=0.5)
                except queue.Empty:
                    continue
        finally:
            self._broadcaster.unsubscribe(q)


def serve(args):
    state = GatewayState()
    server = grpc.server(
        futures.ThreadPoolExecutor(max_workers=8),
        options=[("grpc.max_receive_message_length", 64 * 1024 * 1024)],
    )
    sdv_pb2_grpc.add_TelemetryIngestServicer_to_server(TelemetryService(state), server)
    broadcaster = MonitoringBroadcaster()
    sdv_pb2_grpc.add_MonitoringIngestServicer_to_server(
        MonitoringService(state, broadcaster), server
    )
    sdv_pb2_grpc.add_MonitoringStreamServicer_to_server(
        MonitoringStreamService(broadcaster), server
    )
    server.add_insecure_port(args.listen)
    server.start()

    stop_event = threading.Event()
    printer = threading.Thread(
        target=_print_loop,
        args=(state, stop_event, 1.0 / args.print_rate),
        name="gateway-print",
        daemon=True,
    )
    printer.start()

    broker = DatabrokerPublisher(state, args.broker, args.publish_rate)
    broker.start()

    print(
        f"[Gateway] telemetry on {args.listen} | broker {args.broker} "
        f"| publish {args.publish_rate:.0f}Hz | print {args.print_rate:.0f}Hz",
        flush=True,
    )
    try:
        while True:
            time.sleep(2.0)
    except KeyboardInterrupt:
        pass
    stop_event.set()
    server.stop(0)
    return 0


def main():
    parser = argparse.ArgumentParser(description="SDV abstraction gateway")
    parser.add_argument("--listen", default="127.0.0.1:50051")
    parser.add_argument("--broker", default="127.0.0.1:55555")
    parser.add_argument("--publish-rate", type=float, default=10.0)
    parser.add_argument("--print-rate", type=float, default=1.0)
    parser.add_argument("--logs", action="store_true")
    args = parser.parse_args()
    enable(args.logs)
    return serve(args)


if __name__ == "__main__":
    sys.exit(main())
