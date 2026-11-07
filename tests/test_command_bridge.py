"""Headless check of the command dashboard bridge (apps/sdv_command_bridge.py):
val.v2 Actuate is routed to a recording fake HCP, and a raw WebSocket client
exercises the full dashboard -> bridge -> HCP path on an ephemeral port."""
import json
import os
import socket
import struct
import sys
import threading
from concurrent import futures

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "gen"))
sys.path.insert(0, os.path.join(ROOT, "apps"))

import grpc

import sdv_command_bridge as cb
from kuksa.val.v2 import val_pb2, val_pb2_grpc, types_pb2


class FakeHcp(val_pb2_grpc.VALServicer):
    def __init__(self):
        self.calls = []

    def Actuate(self, request, context):
        path = request.signal_id.path
        tv = request.value.WhichOneof("typed_value")
        self.calls.append((path, tv, getattr(request.value, tv)))
        return val_pb2.ActuateResponse()

    def GetServerInfo(self, request, context):
        return val_pb2.GetServerInfoResponse(name="SDV-HCP-TEST", version="0.1")

    def GetValue(self, request, context):
        return val_pb2.GetValueResponse(
            data_point=val_pb2.Datapoint(value=types_pb2.Value(bool=False))
        )

    def PublishValue(self, request, context):
        return val_pb2.PublishValueResponse()


class WsClient:
    """Minimal buffered WebSocket client (server frames are unmasked)."""

    def __init__(self, sock):
        self.sock = sock
        self.buf = b""

    def recv_exact(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(65536)
            if not chunk:
                return None
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def read_frame(self):
        header = self.recv_exact(2)
        if header is None:
            return None
        fin = bool(header[0] & 0x80)
        opcode = header[0] & 0x0F
        length = header[1] & 0x7F
        if length == 126:
            length = struct.unpack(">H", self.recv_exact(2))[0]
        elif length == 127:
            length = struct.unpack(">Q", self.recv_exact(8))[0]
        payload = self.recv_exact(length) if length else b""
        return fin, opcode, payload

    def read_json(self):
        while True:
            frame = self.read_frame()
            if frame is None:
                return None
            fin, opcode, payload = frame
            if opcode == 0x1:
                return json.loads(payload.decode("utf-8"))

    def send_text(self, text):
        payload = text.encode("utf-8")
        n = len(payload)
        if n < 126:
            frame = bytes([0x81, n]) + payload
        elif n < 65536:
            frame = bytes([0x81, 126]) + struct.pack(">H", n) + payload
        else:
            frame = bytes([0x81, 127]) + struct.pack(">Q", n) + payload
        self.sock.sendall(frame)

    def handshake(self, origin="null"):
        key = "dGhlIHNhbXBsZSBub25jZQ=="
        req = (
            "GET / HTTP/1.1\r\n"
            "Host: 127.0.0.1\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Origin: {origin}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(req.encode("latin-1"))
        data = b""
        while b"\r\n\r\n" not in data:
            data += self.sock.recv(4096)
        head, self.buf = data.split(b"\r\n\r\n", 1)
        return head.split(b"\r\n", 1)[0].decode()


def test_command_bridge():
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
    fake = FakeHcp()
    val_pb2_grpc.add_VALServicer_to_server(fake, server)
    grpc_port = server.add_insecure_port("127.0.0.1:0")
    server.start()

    client = cb.VehicleClient(f"127.0.0.1:{grpc_port}")
    hub = cb.Hub()
    bridge = cb.Bridge(client, hub)

    # --- direct execute() checks (what the dashboard sends over WebSocket) ---
    ack, changed = bridge.execute({"cmd": "dipped", "value": True})
    assert ack["ack"]["ok"] and changed
    ack, changed = bridge.execute({"cmd": "mode", "value": 1})
    assert ack["ack"]["ok"] and bridge.state.drive["mode"] == 1
    ack, changed = bridge.execute(
        {"cmd": "drive", "throttle": 30, "brake": 0, "steer": 5.0, "commit": True}
    )
    assert ack["ack"]["ok"] and changed is False  # analog: ack only when commit
    ack, changed = bridge.execute({"cmd": "drive", "throttle": 30})
    assert ack is None  # analog change without commit: streamed, no ack
    ack, changed = bridge.execute({"cmd": "unknown_thing"})
    assert not ack["ack"]["ok"]  # unknown command is reported, not fatal
    ack, changed = bridge.execute({"cmd": "door", "name": "wk", "value": True})
    assert not ack["ack"]["ok"]  # unknown door is rejected
    ack, changed = bridge.execute({"cmd": "window", "name": "fl", "value": 130})
    assert ack["ack"]["ok"] and bridge.state.body["windows"]["fl"] == 100  # clamped

    paths = [call[0] for call in fake.calls]
    assert "Vehicle.Body.Lights.Dipped.IsOn" in paths
    assert "Vehicle.DriveMode" in paths
    assert "Vehicle.Chassis.Accelerator.PedalPosition" in paths

    bridge.execute({"cmd": "gear", "value": 40})
    gear_calls = [c for c in fake.calls if c[0] == "Vehicle.Powertrain.Transmission.SelectedGear"]
    assert gear_calls[-1][1] == "int32"

    snapshot = bridge._state_msg(sync=True)
    assert snapshot["sync"] is True
    assert set(snapshot["state"]) == {"drive", "body"}

    # --- WebSocket round trip: handshake, sync, mode command -----------------
    # HcpMonitor would set this after a successful GetServerInfo ping.
    bridge.hcp_status.update({"connected": True, "info": "SDV-HCP-TEST 0.1"})

    cb.CommandHandler.hub = hub
    cb.CommandHandler.bridge = bridge
    cb.CommandHandler.stream_hz = 12.0
    cb.CommandHandler.any_origin = False
    ws_server = cb.CommandServer(("127.0.0.1", 0), cb.CommandHandler)
    threading.Thread(target=ws_server.serve_forever, daemon=True).start()
    ws_port = ws_server.server_address[1]

    sock = socket.create_connection(("127.0.0.1", ws_port), timeout=5)
    ws = WsClient(sock)
    status = ws.handshake()
    assert status.startswith("HTTP/1.1 101"), status

    hello = ws.read_json()
    assert hello["hello"]["stream_hz"] == 12.0
    state = ws.read_json()
    assert state["sync"] is True and state["state"]["drive"]["mode"] == 1
    hcp = ws.read_json()
    assert hcp["hcp"]["connected"] is True

    ws.send_text(json.dumps({"cmd": "mode", "value": 0}))
    ack = ws.read_json()
    assert ack["ack"]["ok"] and "AUTO" in ack["ack"]["label"]
    state = ws.read_json()
    assert state["state"]["drive"]["mode"] == 0

    # ping -> pong (opcode 0xA)
    sock.sendall(bytes([0x89, 0x00]))
    while True:
        frame = ws.read_frame()
        if frame and frame[1] == 0xA:
            break

    sock.close()

    # --- origin filtering: foreign origins are refused ------------------------
    sock = socket.create_connection(("127.0.0.1", ws_port), timeout=5)
    status = WsClient(sock).handshake(origin="https://evil.example.com")
    assert status.startswith("HTTP/1.1 403"), status
    sock.close()

    ws_server.shutdown()
    ws_server.server_close()
    server.stop(None)
    client.close()


if __name__ == "__main__":
    test_command_bridge()
    print("command bridge OK")
