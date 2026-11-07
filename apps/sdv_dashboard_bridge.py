#!/usr/bin/env python3
"""WebSocket bridge for the SDV monitoring dashboard.

Relays VSS signal values from the KUKSA DataBroker (gRPC) and LiDAR frames
from the Abstraction Gateway MonitoringStream (gRPC) to browser WebSocket
clients, so that apps/sdv_monitoring_dashboard.html can display live
monitoring data.

Expected message protocol from the dashboard bridge:
    {"values": {"<vss.path>": <value>, "<alias>": <value>, ...}}
    {"camera": {"jpeg": "<base64>", "width": <int>, "height": <int>, "seq": <int>}}
    {"lidar": {"fov": <float>, "ranges": [<float|null>, ...]}}

Scalar values come from the KUKSA DataBroker; camera frames and LiDAR scans
come from the Abstraction Gateway MonitoringStream, as in
apps/monitoring_system_app.py. Listens on ws://127.0.0.1:8765 by default.
"""

import argparse
import base64
import hashlib
import io
import json
import math
import os
import socket
import socketserver
import struct
import sys
import threading
import time

import grpc

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for _path in (ROOT, os.path.join(ROOT, "gen"), os.path.join(ROOT, "common")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from kuksa.val.v2 import types_pb2, val_pb2, val_pb2_grpc
import sdv_pb2, sdv_pb2_grpc
import sdv_protocol as p

VSS_PATHS = [
    "Vehicle.Speed",
    "Vehicle.AngularVelocity.Roll",
    "Vehicle.AngularVelocity.Pitch",
    "Vehicle.AngularVelocity.Yaw",
    "Vehicle.Powertrain.CombustionEngine.Speed",
    "Vehicle.Powertrain.CombustionEngine.Torque",
    "Vehicle.Powertrain.Transmission.SelectedGear",
    "Vehicle.Chassis.Axle.Row1.Wheel.Left.Speed",
    "Vehicle.Chassis.Axle.Row1.Wheel.Right.Speed",
    "Vehicle.Chassis.Axle.Row2.Wheel.Left.Speed",
    "Vehicle.Chassis.Axle.Row2.Wheel.Right.Speed",
    "Vehicle.Chassis.Accelerator.PedalPosition",
    "Vehicle.Chassis.Brake.PedalPosition",
    "Vehicle.Body.Lights.Beam.Low.IsOn",
    "Vehicle.Body.Lights.Fog.Front.IsOn",
    "Vehicle.Body.Lights.Hazard.IsSignaling",
    "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignaling",
    "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignaling",
    "Vehicle.Body.Windshield.Front.Wiping.Mode",
    "Vehicle.ADAS.LaneDepartureDetection.IsWarning",
    "Vehicle.Cabin.Door.Row1.DriverSide.IsOpen",
    "Vehicle.Cabin.Door.Row1.PassengerSide.IsOpen",
    "Vehicle.Cabin.Door.Row2.DriverSide.IsOpen",
    "Vehicle.Cabin.Door.Row2.PassengerSide.IsOpen",
    "Vehicle.Cabin.Door.Row1.DriverSide.Window.Position",
    "Vehicle.Cabin.Door.Row1.PassengerSide.Window.Position",
    "Vehicle.Cabin.Door.Row2.DriverSide.Window.Position",
    "Vehicle.Cabin.Door.Row2.PassengerSide.Window.Position",
    "Vehicle.Body.Hood.IsOpen",
    "Vehicle.Body.Trunk.Rear.IsOpen",
]

WS_HOST = "127.0.0.1"
WS_PORT = 8765
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

# Short aliases used by sdv_monitoring_dashboard.html (its internal `P` map).
# The bridge publishes every signal under both its VSS path and this alias so
# the dashboard can display live DataBroker values.
DASHBOARD_KEYS = {
    "Vehicle.Speed": "speed",
    "Vehicle.AngularVelocity.Roll": "roll",
    "Vehicle.AngularVelocity.Pitch": "pitch",
    "Vehicle.AngularVelocity.Yaw": "yaw",
    "Vehicle.Powertrain.CombustionEngine.Speed": "rpm",
    "Vehicle.Powertrain.CombustionEngine.Torque": "torque",
    "Vehicle.Powertrain.Transmission.SelectedGear": "gear",
    "Vehicle.Chassis.Axle.Row1.Wheel.Left.Speed": "wFL",
    "Vehicle.Chassis.Axle.Row1.Wheel.Right.Speed": "wFR",
    "Vehicle.Chassis.Axle.Row2.Wheel.Left.Speed": "wRL",
    "Vehicle.Chassis.Axle.Row2.Wheel.Right.Speed": "wRR",
    "Vehicle.Chassis.Accelerator.PedalPosition": "throttle",
    "Vehicle.Chassis.Brake.PedalPosition": "brake",
    "Vehicle.Body.Lights.Beam.Low.IsOn": "dipped",
    "Vehicle.Body.Lights.Fog.Front.IsOn": "fog",
    "Vehicle.Body.Lights.Hazard.IsSignaling": "hazard",
    "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignaling": "tr",
    "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignaling": "tl",
    "Vehicle.Body.Windshield.Front.Wiping.Mode": "wiper",
    "Vehicle.ADAS.LaneDepartureDetection.IsWarning": "lane",
    "Vehicle.Cabin.Door.Row1.DriverSide.IsOpen": "dFL",
    "Vehicle.Cabin.Door.Row1.PassengerSide.IsOpen": "dFR",
    "Vehicle.Cabin.Door.Row2.DriverSide.IsOpen": "dRL",
    "Vehicle.Cabin.Door.Row2.PassengerSide.IsOpen": "dRR",
    "Vehicle.Cabin.Door.Row1.DriverSide.Window.Position": "nFL",
    "Vehicle.Cabin.Door.Row1.PassengerSide.Window.Position": "nFR",
    "Vehicle.Cabin.Door.Row2.DriverSide.Window.Position": "nRL",
    "Vehicle.Cabin.Door.Row2.PassengerSide.Window.Position": "nRR",
    "Vehicle.Body.Hood.IsOpen": "hood",
    "Vehicle.Body.Trunk.Rear.IsOpen": "trunk",
}


def _vss_value(datapoint):
    typed = datapoint.value.WhichOneof("typed_value")
    if typed is None:
        return None
    return getattr(datapoint.value, typed)


def _encode_camera_jpeg(frame, quality=90):
    """Return JPEG bytes for the browser canvas.

    Frames already encoded by the Webots controller (ENC_JPEG) are forwarded
    untouched; raw BGRA8/RGB8 frames are encoded here as a fallback.
    """
    width, height = int(frame.width), int(frame.height)
    channels = int(frame.channels or 4)
    raw = bytes(frame.data)
    if width <= 0 or height <= 0 or not raw:
        return None
    if int(getattr(frame, "encoding", p.ENC_BGRA8)) == p.ENC_JPEG:
        return raw
    try:
        from PIL import Image
    except ImportError:
        try:
            import cv2
            import numpy as np
        except ImportError:
            return None
        image = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, channels)
        if channels == 4:
            image = image[:, :, :3]
        ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        return buf.tobytes() if ok else None
    if channels == 4:
        image = Image.frombytes("RGBA", (width, height), raw, "raw", "BGRA").convert("RGB")
    elif channels == 3:
        image = Image.frombytes("RGB", (width, height), raw)
    else:
        return None
    out = io.BytesIO()
    image.save(out, format="JPEG", quality=quality, subsampling=0)
    return out.getvalue()


def _lidar_ranges(frame):
    """Decode float32 ranges, keeping the sample count and using None for NaN."""
    raw = bytes(frame.data)
    count = min(int(frame.width) if frame.width else len(raw) // 4, len(raw) // 4)
    if count <= 0:
        return []
    values = struct.unpack_from(f"<{count}f", raw)
    return [float(v) if math.isfinite(v) else None for v in values]


class ValueFeeder(threading.Thread):
    """Polls the DataBroker for the dashboard VSS signals and pushes snapshots."""

    def __init__(self, broker, hub, interval=0.1):
        super().__init__(name="sdv-bridge-values", daemon=True)
        self.broker = broker
        self.hub = hub
        self.interval = interval
        self._stop = threading.Event()
        self._last_error = None

    def _fetch_batch(self, stub):
        request = val_pb2.GetValuesRequest()
        for path in VSS_PATHS:
            request.signal_ids.add().path = path
        response = stub.GetValues(request, timeout=0.5)
        return {path: _vss_value(dp) for path, dp in zip(VSS_PATHS, response.data_points)}

    def _fetch_individually(self, stub):
        values = {}
        for path in VSS_PATHS:
            try:
                request = val_pb2.GetValueRequest()
                request.signal_id.path = path
                values[path] = _vss_value(stub.GetValue(request, timeout=0.3).data_point)
            except grpc.RpcError:
                values[path] = None
        return values

    def _publish(self, values):
        # Expose both the full VSS path (bridge protocol) and the short alias
        # expected by the dashboard, so signals are assigned automatically.
        payload = dict(values)
        for path, value in values.items():
            alias = DASHBOARD_KEYS.get(path)
            if alias is not None:
                payload[alias] = value
        self.hub.broadcast({"values": payload})

    def run(self):
        channel = grpc.insecure_channel(self.broker)
        stub = val_pb2_grpc.VALStub(channel)
        while not self._stop.is_set():
            try:
                values = self._fetch_batch(stub)
                self._last_error = None
            except grpc.RpcError as exc:
                values = self._fetch_individually(stub)
                message = f"{exc.code().name}: {exc.details()}"
                if message != self._last_error:
                    print(f"[BRIDGE] DataBroker GetValues failed ({message}), using per-signal fallback",
                          file=sys.stderr, flush=True)
                    self._last_error = message
            except Exception as exc:  # noqa: BLE001
                values = {}
                if str(exc) != self._last_error:
                    print(f"[BRIDGE] DataBroker poll failed: {exc}", file=sys.stderr, flush=True)
                    self._last_error = str(exc)
            # Only push once the broker actually has data, so the dashboard keeps
            # its simulation as a fallback while the pipeline is starting.
            if any(value is not None for value in values.values()):
                self._publish(values)
            self._stop.wait(self.interval)


class MonitoringFeeder(threading.Thread):
    """Streams camera + LiDAR frames from the Gateway MonitoringStream and pushes them."""

    def __init__(self, gateway, hub, timeout=3600.0, quality=90):
        super().__init__(name="sdv-bridge-monitoring", daemon=True)
        self.gateway = gateway
        self.hub = hub
        self.timeout = timeout
        self.quality = quality
        self._stop = threading.Event()
        self._camera_error = None

    def _publish_camera(self, front, seq):
        jpeg = _encode_camera_jpeg(front, self.quality)
        if jpeg is None:
            message = "camera frames cannot be encoded (install Pillow or OpenCV)"
            if message != self._camera_error:
                print(f"[BRIDGE] {message}", file=sys.stderr, flush=True)
                self._camera_error = message
            return
        self._camera_error = None
        self.hub.broadcast({"camera": {
            "jpeg": base64.b64encode(jpeg).decode("ascii"),
            "width": int(front.width),
            "height": int(front.height),
            "seq": int(seq),
        }})

    def _publish_lidar(self, lidar):
        self.hub.broadcast({"lidar": {
            "fov": float(lidar.fov) if lidar.fov else math.pi,
            "ranges": _lidar_ranges(lidar),
        }})

    def run(self):
        channel = grpc.insecure_channel(self.gateway)
        stub = sdv_pb2_grpc.MonitoringStreamStub(channel)
        while not self._stop.is_set():
            try:
                stream = stub.Subscribe(sdv_pb2.SubscribeRequest(), timeout=self.timeout)
                for bundle in stream:
                    front = bundle.front_camera
                    if front.data and front.width and front.height:
                        self._publish_camera(front, bundle.seq)
                    lidar = bundle.lidar
                    if lidar.data and lidar.width:
                        self._publish_lidar(lidar)
            except Exception as exc:  # noqa: BLE001
                print(f"[BRIDGE] Gateway MonitoringStream failed: {exc}", file=sys.stderr, flush=True)
            self._stop.wait(2.0)


class Hub:
    def __init__(self):
        self._clients = set()
        self._lock = threading.Lock()

    def add(self, handler):
        with self._lock:
            self._clients.add(handler)

    def discard(self, handler):
        with self._lock:
            self._clients.discard(handler)

    def broadcast(self, message):
        text = json.dumps(message)
        with self._lock:
            clients = list(self._clients)
        for handler in clients:
            try:
                handler.send_text(text)
            except Exception:
                self.discard(handler)


class BridgeHandler(socketserver.BaseRequestHandler):
    """Minimal RFC 6455 WebSocket handler (server -> client unmasked text frames)."""

    hub = None

    def setup(self):
        self.request.settimeout(30)
        self.buf = b""
        self.send_lock = threading.Lock()
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = self.request.recv(4096)
            if not chunk:
                self.handshake_ok = False
                return
            data += chunk
        head = data.decode("latin-1")
        key = ""
        for line in head.split("\r\n"):
            name, _, value = line.partition(":")
            if name.strip().lower() == "sec-websocket-key":
                key = value.strip()
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode("utf-8")).digest()).decode("ascii")
        self.request.sendall((
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        ).encode("latin-1"))
        self.handshake_ok = True

    def _read_exact(self, n):
        while len(self.buf) < n:
            try:
                chunk = self.request.recv(65536)
            except socket.timeout:
                # Browsers only receive data and never send frames unless the
                # page is closing. An idle read timeout must not drop the
                # connection, otherwise the dashboard loses live values after
                # 30 s and falls back to its simulation.
                continue
            except (ConnectionResetError, OSError):
                return None
            if not chunk:
                return None
            self.buf += chunk
        out = self.buf[:n]
        self.buf = self.buf[n:]
        return out

    def _read_frame(self):
        header = self._read_exact(2)
        if header is None or len(header) < 2:
            return None
        b1, b2 = header[0], header[1]
        opcode = b1 & 0x0F
        masked = bool(b2 & 0x80)
        length = b2 & 0x7F
        if length == 126:
            ext = self._read_exact(2)
            if ext is None:
                return None
            length = struct.unpack(">H", ext)[0]
        elif length == 127:
            ext = self._read_exact(8)
            if ext is None:
                return None
            length = struct.unpack(">Q", ext)[0]
        mask = b"\x00\x00\x00\x00"
        if masked:
            mask = self._read_exact(4)
            if mask is None:
                return None
        payload = self._read_exact(length) if length > 0 else b""
        if payload is None:
            return None
        if masked:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        return opcode, payload

    def send_text(self, text):
        payload = text.encode("utf-8")
        n = len(payload)
        if n < 126:
            frame = b"\x81" + bytes([n]) + payload
        elif n < 65536:
            frame = b"\x81\x7e" + struct.pack(">H", n) + payload
        else:
            frame = b"\x81\x7f" + struct.pack(">Q", n) + payload
        # Value / monitoring feeders run on separate threads: serialize writes so
        # WebSocket frames from different threads never interleave.
        with self.send_lock:
            self.request.sendall(frame)

    def handle(self):
        if not getattr(self, "handshake_ok", False):
            return
        self.hub.add(self)
        try:
            while True:
                frame = self._read_frame()
                if frame is None:
                    break
                opcode, _payload = frame
                if opcode == 0x8:
                    break
        finally:
            self.hub.discard(self)


class BridgeServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description="SDV monitoring WebSocket bridge")
    parser.add_argument("--listen", default="127.0.0.1:8765")
    parser.add_argument("--broker", default="127.0.0.1:55555")
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--interval", type=float, default=0.1)
    parser.add_argument("--jpeg-quality", type=int, default=90)
    args = parser.parse_args()
    host, port_str = args.listen.rsplit(":", 1)
    port = int(port_str)
    hub = Hub()
    BridgeHandler.hub = hub
    value_feeder = ValueFeeder(args.broker, hub, args.interval)
    monitoring_feeder = MonitoringFeeder(args.gateway, hub, quality=args.jpeg_quality)
    value_feeder.start()
    monitoring_feeder.start()
    server = BridgeServer((host, port), BridgeHandler)
    print(f"[BRIDGE] listening on ws://{host}:{port} (broker={args.broker} gateway={args.gateway})", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
