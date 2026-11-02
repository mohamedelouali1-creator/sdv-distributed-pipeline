#!/usr/bin/env python3
import sys
sys.path.insert(0, '/home/slaoui/sdv-kuksa/gen')

import grpc
from kuksa.val.v2 import val_pb2, val_pb2_grpc

channel = grpc.insecure_channel('127.0.0.1:55555')
stub = val_pb2_grpc.VALStub(channel)

# Publier Vehicle.Speed = 65.5 (comme un provider)
req_pub = val_pb2.PublishValueRequest()
req_pub.signal_id.path = "Vehicle.Speed"
req_pub.data_point.value.float = 65.5

try:
    stub.PublishValue(req_pub)
    print("[PUBLISH] Vehicle.Speed = 65.5 km/h publié avec succès")
except Exception as e:
    print("[PUBLISH_ERR]", e)
    channel.close()
    sys.exit(1)

# Relire Vehicle.Speed (comme une application)
req_get = val_pb2.GetValueRequest()
req_get.signal_id.path = "Vehicle.Speed"

try:
    resp_get = stub.GetValue(req_get)
    dp = resp_get.data_point
    if dp and dp.value.HasField('float'):
        print(f"[GET] Valeur courante depuis Databroker : {dp.value.float} km/h")
    else:
        print("[GET]", resp_get)
except Exception as e:
    print("[GET_ERR]", e)
finally:
    channel.close()
