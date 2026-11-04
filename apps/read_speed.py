#!/usr/bin/env python3
import sys
sys.path.insert(0, '/home/slaoui/sdv-kuksa/gen')

import grpc
from kuksa.val.v2 import val_pb2, val_pb2_grpc

PATHS = ["Vehicle.Speed", "Vehicle.AngularVelocity.Yaw"]

channel = grpc.insecure_channel('127.0.0.1:55555')
stub = val_pb2_grpc.VALStub(channel)


def val_str(val):
    for field in ('float', 'double', 'int32', 'int64', 'uint32', 'uint64',
                  'bool', 'string'):
        if val.HasField(field):
            return getattr(val, field)
    return "n/a"


for path in PATHS:
    req = val_pb2.GetValueRequest()
    req.signal_id.path = path
    try:
        resp = stub.GetValue(req)
        print(f"{path} = {val_str(resp.data_point.value)}")
    except Exception as e:
        print(f"{path} : ERREUR {e}")

channel.close()
