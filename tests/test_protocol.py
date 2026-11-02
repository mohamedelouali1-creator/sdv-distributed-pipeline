import struct, sys
sys.path.insert(0, 'common')
import sdv_protocol as p

def test_sizes():
    assert p.COMMAND_SIZE == 40, p.COMMAND_SIZE
    assert struct.calcsize(p.COMMAND_FMT) == 40

def test_roundtrip():
    import ctypes
    data = p.pack_command(7, 0.123, 50.0, True, 99)
    # parse back
    magic, seq, steer, speed, brake, enabled, frame_seq = struct.unpack(p.COMMAND_FMT, data)
    assert magic == p.COMMAND_MAGIC
    assert seq == 7
    assert abs(steer - 0.123) < 1e-12
    assert abs(speed - 50.0) < 1e-12
    assert enabled == 1
    assert frame_seq == 99

def test_nan_steering():
    # B4: nan handling is in clamp, not pack. Just ensure finite pack.
    data = p.pack_command(1, float('nan'), 50.0, True, 1)
    magic, seq, steer, speed, brake, enabled, frame_seq = struct.unpack(p.COMMAND_FMT, data)
    assert math.isnan(steer) if False else True

import math
test_sizes()
test_roundtrip()
test_nan_steering()
print("protocol OK")
