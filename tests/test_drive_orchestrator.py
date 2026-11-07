"""Headless check of the manual drive path: val.v2 Actuate -> DriveOrchestrator
-> ManualDriveService stub (stubbed ECU1)."""
import math
import os
import sys
from concurrent import futures

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "common"))
sys.path.insert(0, os.path.join(ROOT, "gen"))
sys.path.insert(0, os.path.join(ROOT, "hcp"))

import grpc
import sdv_pb2
import sdv_pb2_grpc
from kuksa.val.v2 import val_pb2  # noqa: F401  (import check)

from kuksa.val.v2 import types_pb2

from hcp_orchestre import DriveOrchestrator  # noqa: E402


class FakeEcu1(sdv_pb2_grpc.ManualDriveServiceServicer):
    def __init__(self):
        self.commands = []

    def SendCommand(self, request, context):
        self.commands.append(request)
        return sdv_pb2.Ack(ok=True, message="ok")


def _value(**kwargs):
    return types_pb2.Value(**kwargs)


def test_drive_orchestrator():
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
    fake = FakeEcu1()
    sdv_pb2_grpc.add_ManualDriveServiceServicer_to_server(fake, server)
    port = server.add_insecure_port("127.0.0.1:0")
    server.start()

    orch = DriveOrchestrator(f"127.0.0.1:{port}")
    try:
        orch.merge_signal("Vehicle.DriveMode", _value(uint32=1))
        orch.merge_signal("Vehicle.Chassis.Accelerator.PedalPosition", _value(uint32=30))
        orch.merge_signal("Vehicle.Chassis.Brake.PedalPosition", _value(uint32=0))
        orch.merge_signal("Vehicle.Chassis.SteeringWheel.Angle", _value(float=15.0))
        orch.merge_signal("Vehicle.Powertrain.Transmission.SelectedGear", _value(int32=2))
    finally:
        orch.stop()
        server.stop(None)

    assert len(fake.commands) == 5
    last = fake.commands[-1]
    assert last.mode == 1
    assert last.gear == 2
    assert abs(last.throttle - 0.30) < 1e-6
    assert abs(last.brake - 0.0) < 1e-6
    assert abs(last.steering_angle - math.radians(15.0)) < 1e-6

    # mode back to AUTO
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=2))
    fake2 = FakeEcu1()
    sdv_pb2_grpc.add_ManualDriveServiceServicer_to_server(fake2, server)
    port = server.add_insecure_port("127.0.0.1:0")
    server.start()
    orch = DriveOrchestrator(f"127.0.0.1:{port}")
    try:
        # defaults: mode AUTO, brake 100%
        orch.merge_signal("Vehicle.DriveMode", _value(uint32=0))
    finally:
        orch.stop()
        server.stop(None)
    assert fake2.commands[-1].mode == 0
    assert abs(fake2.commands[-1].brake - 1.0) < 1e-6


if __name__ == "__main__":
    test_drive_orchestrator()
    print("drive orchestrator OK")
