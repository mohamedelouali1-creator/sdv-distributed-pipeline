#!/usr/bin/env python3
"""WebSocket bridge for the SDV command dashboard.

Browser (apps/sdv_command_dashboard.html) -> this bridge -> HCP KUKSA val.v2
`Actuate`. It reproduces exactly the logic of apps/body_command_app.py and
apps/drive_app.py, with the Tkinter GUI replaced by the HTML dashboard:

    Dashboard -> bridge -> HCP -> ECU1/ECU4 -> sdv_vehicle.c -> Webots

Same VSS paths, same value types, same clamps as the two apps:
  * body signals are sent once, on change (dipped, antifog, hazard,
    indicators, wipers, doors, windows, rear dumper);
  * drive signals (mode, throttle, brake, steering, gear) are kept in a shared
    state and streamed to the HCP at a fixed rate (~12 Hz) as long as at least
    one dashboard is connected, like a joystick radio. If the dashboard / the
    bridge dies, the stream stops and the ECU1 / controller watchdog brakes the
    vehicle (fail-safe).

Protocol, dashboard -> bridge (JSON text frames):
    {"cmd": "dipped" | "antifog" | "hazard" | "dumper", "value": bool}
    {"cmd": "indicator", "value": "off" | "left" | "right"}
    {"cmd": "wiper", "value": 0..3}
    {"cmd": "door",   "name": "fl|fr|rl|rr", "value": bool}
    {"cmd": "window", "name": "fl|fr|rl|rr", "value": 0..100}
    {"cmd": "mode", "value": 0|1}              0 = AUTO, 1 = MANUAL
    {"cmd": "gear", "value": -1..8}
    {"cmd": "drive", "throttle": 0..100, "brake": 0..100, "steer": deg,
                     "commit": bool}           state update (+ immediate send)
    {"cmd": "release_all" | "emergency_brake" | "all_off"}
    {"cmd": "sync"}                            ask for the full state again

Protocol, bridge -> dashboard:
    {"hello": {"hcp": "<addr>", "stream_hz": 12.0}}
    {"state": {"drive": {...}, "body": {...}}, "sync": bool}
    {"ack": {"ok": bool, "label": str, "ts": "HH:MM:SS", "error": str|null}}
    {"hcp": {"connected": bool, "info": str, "target": str}}

Listens on ws://127.0.0.1:8766 by default (the monitoring bridge uses 8765).

Usage:
    python3 apps/sdv_command_bridge.py
    python3 apps/sdv_command_bridge.py --hcp 127.0.0.1:50052 --listen 127.0.0.1:8766
    python3 apps/sdv_command_bridge.py --test        # headless self-test (no browser)
"""
import argparse
import base64
import copy
import hashlib
import json
import os
import socket
import socketserver
import struct
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "gen"))

import grpc
from kuksa.val.v2 import val_pb2, val_pb2_grpc

# --------------------------------------------------------------------------
# VSS paths expected by hcp/hcp_orchestre.py (identical to the two apps).
# --------------------------------------------------------------------------
# Body (BodyCommandOrchestrator)
P_DIPPED = "Vehicle.Body.Lights.Dipped.IsOn"
P_ANTIFOG = "Vehicle.Body.Lights.AntiFog.IsOn"
P_HAZARD = "Vehicle.Body.Lights.Hazard.IsSignalling"
P_LEFT = "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignalling"
P_RIGHT = "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignalling"
P_WIPER = "Vehicle.Body.Windshield.Wiping.Sweep.Type"
P_DUMPER = "Vehicle.Body.Trunk.Rear.IsOpen"

DOOR_NAMES = ("fl", "fr", "rl", "rr")
DOOR_PATHS = {
    "fl": "Vehicle.Cabin.Door.Row1.DriverSide",
    "fr": "Vehicle.Cabin.Door.Row1.PassengerSide",
    "rl": "Vehicle.Cabin.Door.Row2.DriverSide",
    "rr": "Vehicle.Cabin.Door.Row2.PassengerSide",
}
P_DOOR = {name: f"{path}.IsOpen" for name, path in DOOR_PATHS.items()}
P_WINDOW = {name: f"{path}.Window.Position" for name, path in DOOR_PATHS.items()}

WIPER_MODES = {0: "OFF", 1: "SLOW", 2: "MEDIUM", 3: "FAST"}

# Drive (DriveOrchestrator)
P_MODE = "Vehicle.DriveMode"
P_THROTTLE = "Vehicle.Chassis.Accelerator.PedalPosition"
P_BRAKE = "Vehicle.Chassis.Brake.PedalPosition"
P_STEER = "Vehicle.Chassis.SteeringWheel.Angle"
P_GEAR = "Vehicle.Powertrain.Transmission.SelectedGear"

MODES = {0: "AUTO", 1: "MANUAL"}

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def ts():
    return time.strftime("%H:%M:%S")


# --------------------------------------------------------------------------
# gRPC client: union of BodyClient and DriveClient from the two apps.
# --------------------------------------------------------------------------
class VehicleClient:
    """Thin gRPC client for the HCP val.v2 `Actuate` service."""

    def __init__(self, target, timeout=1.0):
        self.target = target
        self.timeout = timeout
        self.channel = grpc.insecure_channel(target)
        self.stub = val_pb2_grpc.VALStub(self.channel)

    def close(self):
        self.channel.close()

    def server_info(self):
        resp = self.stub.GetServerInfo(
            val_pb2.GetServerInfoRequest(), timeout=self.timeout
        )
        return f"{resp.name} {resp.version}"

    def actuate(self, path, **value):
        req = val_pb2.ActuateRequest()
        req.signal_id.path = path
        for field, v in value.items():
            setattr(req.value, field, v)
        self.stub.Actuate(req, timeout=self.timeout)

    # ---- body (body_command_app.py)
    def set_dipped(self, on):
        self.actuate(P_DIPPED, bool=on)

    def set_antifog(self, on):
        self.actuate(P_ANTIFOG, bool=on)

    def set_hazard(self, on):
        self.actuate(P_HAZARD, bool=on)

    def set_left(self, on):
        self.actuate(P_LEFT, bool=on)

    def set_right(self, on):
        self.actuate(P_RIGHT, bool=on)

    def set_wiper(self, mode):
        self.actuate(P_WIPER, uint32=int(mode))

    def set_door(self, name, on):
        self.actuate(P_DOOR[name], bool=on)

    def set_window(self, name, position):
        self.actuate(P_WINDOW[name], uint32=max(0, min(100, int(position))))

    def set_rear_dumper(self, on):
        self.actuate(P_DUMPER, bool=on)

    def set_indicator(self, side):
        if side == "left":
            self.set_left(True)
        elif side == "right":
            self.set_right(True)
        else:
            self.set_left(False)
            self.set_right(False)

    def all_off(self):
        self.set_dipped(False)
        self.set_antifog(False)
        self.set_hazard(False)
        self.set_indicator("off")
        self.set_wiper(0)
        for name in DOOR_NAMES:
            self.set_door(name, False)
            self.set_window(name, 0)
        self.set_rear_dumper(False)

    # ---- drive (drive_app.py)
    def set_mode(self, mode):
        self.actuate(P_MODE, uint32=1 if int(mode) == 1 else 0)

    def set_throttle(self, percent):
        self.actuate(P_THROTTLE, uint32=max(0, min(100, int(percent))))

    def set_brake(self, percent):
        self.actuate(P_BRAKE, uint32=max(0, min(100, int(percent))))

    def set_steering(self, degrees):
        self.actuate(P_STEER, float=float(degrees))

    def set_gear(self, gear):
        self.actuate(P_GEAR, int32=max(-1, min(8, int(gear))))

    def release_all(self):
        self.set_throttle(0)
        self.set_brake(0)
        self.set_steering(0.0)

    def emergency_brake(self):
        self.set_throttle(0)
        self.set_brake(100)


# --------------------------------------------------------------------------
# Shared command state (what the two Tkinter GUIs kept in their widgets).
# --------------------------------------------------------------------------
def _num(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


class CommandState:
    def __init__(self):
        self.lock = threading.Lock()
        # Same initial values as drive_app.py: AUTO, neutral, brake held.
        self.drive = {"mode": 0, "throttle": 0.0, "brake": 100.0, "steer": 0.0, "gear": 0}
        self.body = self._fresh_body()

    @staticmethod
    def _fresh_body():
        return {
            "dipped": False,
            "antifog": False,
            "hazard": False,
            "indicator": "off",
            "wiper": 0,
            "doors": {n: False for n in DOOR_NAMES},
            "windows": {n: 0 for n in DOOR_NAMES},
            "dumper": False,
        }

    def reset_body(self):
        with self.lock:
            self.body = self._fresh_body()

    def drive_snapshot(self):
        with self.lock:
            return dict(self.drive)

    def snapshot(self):
        with self.lock:
            return {"drive": dict(self.drive), "body": copy.deepcopy(self.body)}


# --------------------------------------------------------------------------
# WebSocket hub
# --------------------------------------------------------------------------
class Hub:
    def __init__(self, on_empty=None):
        self._clients = set()
        self._lock = threading.Lock()
        self._on_empty = on_empty

    def add(self, handler):
        with self._lock:
            self._clients.add(handler)

    def discard(self, handler):
        with self._lock:
            had = handler in self._clients
            self._clients.discard(handler)
            empty = had and not self._clients
        if empty and self._on_empty:
            threading.Thread(target=self._on_empty, daemon=True).start()

    def count(self):
        with self._lock:
            return len(self._clients)

    def broadcast(self, message):
        text = json.dumps(message)
        with self._lock:
            clients = list(self._clients)
        for handler in clients:
            try:
                handler.send_text(text)
            except Exception:  # noqa: BLE001
                self.discard(handler)


# --------------------------------------------------------------------------
# Command execution
# --------------------------------------------------------------------------
class Bridge:
    def __init__(self, client, hub=None):
        self.client = client
        self.hub = hub
        self.state = CommandState()
        self.hcp_status = {"connected": False, "info": "", "target": client.target}

    # -- helpers
    def _ack(self, ok, label, error=None):
        return {"ack": {"ok": ok, "label": label, "ts": ts(), "error": error}}

    def _state_msg(self, sync=False):
        return {"state": self.state.snapshot(), "sync": sync}

    def execute(self, msg):
        """Run one dashboard command. Returns (ack_message, state_changed)."""
        cmd = msg.get("cmd")
        value = msg.get("value")
        name = msg.get("name")
        c, st = self.client, self.state
        label = str(cmd)
        try:
            if cmd == "sync":
                return None, True
            if cmd in ("dipped", "antifog", "hazard", "dumper"):
                on = bool(value)
                label = f"{cmd} {'ON' if on else 'OFF'}"
                {"dipped": c.set_dipped, "antifog": c.set_antifog,
                 "hazard": c.set_hazard, "dumper": c.set_rear_dumper}[cmd](on)
                with st.lock:
                    st.body[cmd] = on
            elif cmd == "indicator":
                side = value if value in ("left", "right") else "off"
                label = f"indicator {side}"
                c.set_indicator(side)
                with st.lock:
                    st.body["indicator"] = side
            elif cmd == "wiper":
                mode = max(0, min(3, int(_num(value))))
                label = f"wiper {WIPER_MODES[mode]}"
                c.set_wiper(mode)
                with st.lock:
                    st.body["wiper"] = mode
            elif cmd == "door":
                if name not in DOOR_NAMES:
                    raise ValueError(f"unknown door {name!r}")
                on = bool(value)
                label = f"door {name.upper()} {'open' if on else 'closed'}"
                c.set_door(name, on)
                with st.lock:
                    st.body["doors"][name] = on
            elif cmd == "window":
                if name not in DOOR_NAMES:
                    raise ValueError(f"unknown window {name!r}")
                pos = max(0, min(100, int(_num(value))))
                label = f"window {name.upper()} {pos}%"
                c.set_window(name, pos)
                with st.lock:
                    st.body["windows"][name] = pos
            elif cmd == "all_off":
                label = "body all off"
                c.all_off()
                st.reset_body()
            elif cmd == "mode":
                mode = 1 if int(_num(value)) == 1 else 0
                label = f"mode {MODES[mode]}"
                with st.lock:
                    st.drive["mode"] = mode
                c.set_mode(mode)
            elif cmd == "gear":
                gear = max(-1, min(8, int(_num(value))))
                label = f"gear {gear}"
                with st.lock:
                    st.drive["gear"] = gear
                c.set_gear(gear)
            elif cmd == "drive":
                fields = {}
                with st.lock:
                    if "throttle" in msg:
                        st.drive["throttle"] = float(max(0, min(100, _num(msg["throttle"]))))
                        fields["throttle"] = st.drive["throttle"]
                    if "brake" in msg:
                        st.drive["brake"] = float(max(0, min(100, _num(msg["brake"]))))
                        fields["brake"] = st.drive["brake"]
                    if "steer" in msg:
                        st.drive["steer"] = _num(msg["steer"])
                        fields["steer"] = st.drive["steer"]
                # Analog values are streamed at ~12 Hz; "commit" (pedal / wheel
                # released) also sends them right away, like the apps'
                # ButtonRelease handlers.
                if msg.get("commit"):
                    label = "drive " + " ".join(
                        f"{k}={v:.0f}" if k != "steer" else f"{k}={v:+.1f}"
                        for k, v in fields.items()
                    )
                    if "throttle" in fields:
                        c.set_throttle(fields["throttle"])
                    if "brake" in fields:
                        c.set_brake(fields["brake"])
                    if "steer" in fields:
                        c.set_steering(fields["steer"])
                    return self._ack(True, label), False
                return None, False
            elif cmd == "release_all":
                label = "release all"
                with st.lock:
                    st.drive.update(throttle=0.0, brake=0.0, steer=0.0)
                c.release_all()
            elif cmd == "emergency_brake":
                label = "EMERGENCY BRAKE"
                with st.lock:
                    st.drive.update(throttle=0.0, brake=100.0)
                c.emergency_brake()
            else:
                return self._ack(False, f"unknown command {cmd!r}", "unknown command"), False
        except grpc.RpcError as exc:
            err = f"{exc.code().name}: {exc.details()}"
            return self._ack(False, label, err), True
        except Exception as exc:  # noqa: BLE001
            return self._ack(False, label, str(exc)), True
        return self._ack(True, label), True


class DriveStreamer(threading.Thread):
    """Streams the full drive state to the HCP at a fixed rate (~12 Hz).

    Same loop as drive_app.py `_stream_loop`: the vehicle keeps the last
    command without it being re-sent manually, and it brakes by itself when the
    stream stops (ECU1 / controller watchdog).
    """

    def __init__(self, bridge, hub, rate=12.0):
        super().__init__(name="sdv-command-stream", daemon=True)
        self.bridge = bridge
        self.hub = hub
        self.rate = rate
        self._stop_evt = threading.Event()

    def run(self):
        failures = 0
        client, state = self.bridge.client, self.bridge.state
        while not self._stop_evt.is_set():
            if self.hub.count() > 0:
                snap = state.drive_snapshot()
                try:
                    client.set_mode(snap["mode"])
                    client.set_throttle(snap["throttle"])
                    client.set_brake(snap["brake"])
                    client.set_steering(snap["steer"])
                    client.set_gear(snap["gear"])
                    failures = 0
                except grpc.RpcError:
                    failures += 1
                    if failures in (1, 10, 30):
                        print(f"[command-bridge] HCP injoignable (stream x{failures}) - "
                              "verifie hcp_orchestre.py", file=sys.stderr, flush=True)
            else:
                failures = 0
            self._stop_evt.wait(1.0 / self.rate)

    def stop(self):
        self._stop_evt.set()


class HcpMonitor(threading.Thread):
    """Pings the HCP (GetServerInfo) and tells the dashboards if it is reachable."""

    def __init__(self, bridge, hub, interval=2.0):
        super().__init__(name="sdv-command-hcp", daemon=True)
        self.bridge = bridge
        self.hub = hub
        self.interval = interval
        self._stop_evt = threading.Event()

    def run(self):
        while not self._stop_evt.is_set():
            status = self.bridge.hcp_status
            try:
                status["info"] = self.bridge.client.server_info()
                status["connected"] = True
            except grpc.RpcError:
                status["connected"] = False
            except Exception:  # noqa: BLE001
                status["connected"] = False
            self.hub.broadcast({"hcp": dict(status)})
            self._stop_evt.wait(self.interval)


# --------------------------------------------------------------------------
# Minimal RFC 6455 WebSocket handler (client frames are masked)
# --------------------------------------------------------------------------
LOCAL_HOSTS = ("localhost", "127.0.0.1", "[::1]")


def _origin_allowed(origin):
    """Only local pages (file:// -> 'null', or localhost) may drive the vehicle."""
    if not origin or origin == "null":
        return True
    host = origin.split("://", 1)[-1].split("/", 1)[0]
    host = host.rsplit(":", 1)[0] if not host.endswith("]") else host
    return host in LOCAL_HOSTS


class CommandHandler(socketserver.BaseRequestHandler):
    hub = None
    bridge = None
    stream_hz = 12.0
    any_origin = False

    def setup(self):
        self.request.settimeout(30)
        self.buf = b""
        self.send_lock = threading.Lock()
        self.handshake_ok = False
        data = b""
        while b"\r\n\r\n" not in data:
            chunk = self.request.recv(4096)
            if not chunk:
                return
            data += chunk
        head = data.decode("latin-1")
        key = origin = ""
        for line in head.split("\r\n"):
            name, _, value = line.partition(":")
            lname = name.strip().lower()
            if lname == "sec-websocket-key":
                key = value.strip()
            elif lname == "origin":
                origin = value.strip()
        if not key:
            self.request.sendall(b"HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n")
            return
        if not self.any_origin and not _origin_allowed(origin):
            print(f"[command-bridge] refused origin {origin!r}", file=sys.stderr, flush=True)
            self.request.sendall(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\n\r\n")
            return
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
                continue  # an idle dashboard is normal
            except (ConnectionResetError, OSError):
                return None
            if not chunk:
                return None
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def _read_frame(self):
        header = self._read_exact(2)
        if header is None:
            return None
        fin = bool(header[0] & 0x80)
        opcode = header[0] & 0x0F
        masked = bool(header[1] & 0x80)
        length = header[1] & 0x7F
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
        if length > 1 << 20:
            return None
        mask = b"\x00\x00\x00\x00"
        if masked:
            mask = self._read_exact(4)
            if mask is None:
                return None
        payload = self._read_exact(length) if length else b""
        if payload is None:
            return None
        if masked:
            payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        return fin, opcode, payload

    def _send_frame(self, opcode, payload):
        n = len(payload)
        if n < 126:
            frame = bytes([0x80 | opcode, n]) + payload
        elif n < 65536:
            frame = bytes([0x80 | opcode, 126]) + struct.pack(">H", n) + payload
        else:
            frame = bytes([0x80 | opcode, 127]) + struct.pack(">Q", n) + payload
        with self.send_lock:
            self.request.sendall(frame)

    def send_text(self, text):
        self._send_frame(0x1, text.encode("utf-8"))

    def send_json(self, obj):
        self.send_text(json.dumps(obj))

    def _on_message(self, text):
        try:
            msg = json.loads(text)
        except ValueError:
            return
        if not isinstance(msg, dict):
            return
        ack, state_changed = self.bridge.execute(msg)
        if ack is not None:
            self.hub.broadcast(ack)
            if not ack["ack"]["ok"]:
                print(f"[command-bridge] {ack['ack']['label']}: {ack['ack']['error']}",
                      file=sys.stderr, flush=True)
        if state_changed:
            if msg.get("cmd") == "sync":
                self.send_json(self.bridge._state_msg(sync=True))
            else:
                self.hub.broadcast(self.bridge._state_msg(sync=False))

    def handle(self):
        if not self.handshake_ok:
            return
        self.hub.add(self)
        try:
            self.send_json({"hello": {"hcp": self.bridge.client.target, "stream_hz": self.stream_hz}})
            self.send_json(self.bridge._state_msg(sync=True))
            self.send_json({"hcp": dict(self.bridge.hcp_status)})
            frag = b""
            while True:
                frame = self._read_frame()
                if frame is None:
                    break
                fin, opcode, payload = frame
                if opcode == 0x8:
                    break
                if opcode == 0x9:
                    self._send_frame(0xA, payload)
                    continue
                if opcode in (0x1, 0x0):
                    frag += payload
                    if fin:
                        self._on_message(frag.decode("utf-8", "replace"))
                        frag = b""
        except OSError:
            pass
        finally:
            self.hub.discard(self)


class CommandServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


# --------------------------------------------------------------------------
# Headless self-test: same sequences as the two apps' --test modes.
# --------------------------------------------------------------------------
def run_test(client, pause=0.4):
    print(f"[command-bridge] HCP: {client.server_info()}")
    steps = [
        ("dipped ON", lambda: client.set_dipped(True)),
        ("antifog ON", lambda: client.set_antifog(True)),
        ("hazard ON", lambda: client.set_hazard(True)),
        ("indicator LEFT", lambda: client.set_indicator("left")),
        ("wiper SLOW", lambda: client.set_wiper(1)),
        ("indicator RIGHT", lambda: client.set_indicator("right")),
        ("wiper FAST", lambda: client.set_wiper(3)),
        ("door FL open", lambda: client.set_door("fl", True)),
        ("window FL fully open", lambda: client.set_window("fl", 100)),
        ("rear dumper open", lambda: client.set_rear_dumper(True)),
        ("body all OFF", client.all_off),
        ("mode MANUAL", lambda: client.set_mode(1)),
        ("gear 1", lambda: client.set_gear(1)),
        ("throttle 30%", lambda: client.set_throttle(30)),
        ("steer +5 deg", lambda: client.set_steering(5.0)),
        ("throttle 0%", lambda: client.set_throttle(0)),
        ("brake 100%", lambda: client.set_brake(100)),
        ("steer 0 deg", lambda: client.set_steering(0.0)),
        ("mode AUTO", lambda: client.set_mode(0)),
    ]
    for desc, fn in steps:
        fn()
        print(f"[command-bridge] sent: {desc}")
        time.sleep(pause)
    print("[command-bridge] self-test done")


def main():
    parser = argparse.ArgumentParser(description="SDV command WebSocket bridge (dashboard -> HCP)")
    parser.add_argument("--listen", default="127.0.0.1:8766", help="WebSocket listen address")
    parser.add_argument("--hcp", default="127.0.0.1:50052", help="HCP gRPC address")
    parser.add_argument("--timeout", type=float, default=1.0, help="gRPC timeout (s)")
    parser.add_argument("--rate", type=float, default=12.0, help="drive stream rate (Hz)")
    parser.add_argument("--brake-on-disconnect", action="store_true",
                        help="send an emergency brake when the last dashboard disconnects "
                             "(default: just stop streaming and let the watchdog brake)")
    parser.add_argument("--any-origin", action="store_true",
                        help="accept WebSocket connections from non-local web pages")
    parser.add_argument("--test", action="store_true",
                        help="headless self-test: send a command sequence then exit")
    args = parser.parse_args()

    client = VehicleClient(args.hcp, timeout=args.timeout)
    if args.test:
        try:
            run_test(client)
            return 0
        except grpc.RpcError as exc:
            print(f"[command-bridge] gRPC error: {exc.code().name}: {exc.details()}", file=sys.stderr)
            return 1
        finally:
            client.close()

    bridge = Bridge(client)

    def on_empty():
        if args.brake_on_disconnect:
            try:
                bridge.state.drive.update(throttle=0.0, brake=100.0)
                client.emergency_brake()
                print("[command-bridge] dashboard disconnected: emergency brake sent", flush=True)
            except grpc.RpcError:
                pass

    hub = Hub(on_empty=on_empty)
    bridge.hub = hub
    CommandHandler.hub = hub
    CommandHandler.bridge = bridge
    CommandHandler.stream_hz = args.rate
    CommandHandler.any_origin = args.any_origin

    streamer = DriveStreamer(bridge, hub, rate=args.rate)
    monitor = HcpMonitor(bridge, hub)
    streamer.start()
    monitor.start()

    host, port_str = args.listen.rsplit(":", 1)
    server = CommandServer((host, int(port_str)), CommandHandler)
    print(f"[command-bridge] listening on ws://{host}:{port_str} (hcp={args.hcp}, stream={args.rate:g} Hz)",
          flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        streamer.stop()
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
