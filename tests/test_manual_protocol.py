import struct, sys
sys.path.insert(0, 'common')
import sdv_protocol as p

def test_manual_sizes():
    assert p.MANUAL_COMMAND_SIZE == 40, p.MANUAL_COMMAND_SIZE
    assert struct.calcsize(p.MANUAL_COMMAND_FMT) == 40

def test_manual_roundtrip():
    data = p.pack_manual_command(7, 0.123, 0.5, 0.25, 2, p.DRIVE_MODE_MANUAL)
    magic, seq, steer, throttle, brake, gear, mode = struct.unpack(p.MANUAL_COMMAND_FMT, data)
    assert magic == p.MANUAL_COMMAND_MAGIC
    assert seq == 7
    assert abs(steer - 0.123) < 1e-12
    assert abs(throttle - 0.5) < 1e-12
    assert abs(brake - 0.25) < 1e-12
    assert gear == 2
    assert mode == p.DRIVE_MODE_MANUAL

def test_manual_decode():
    d = p.decode_manual_command(
        p.pack_manual_command(3, -0.2, 0.4, 0.0, -1, p.DRIVE_MODE_MANUAL)
    )
    assert d["gear"] == -1
    assert d["mode"] == p.DRIVE_MODE_MANUAL
    assert abs(d["steering_angle"] + 0.2) < 1e-12
    # bad magic / truncated datagrams are rejected
    assert p.decode_manual_command(b"\x00" * 40) is None
    assert p.decode_manual_command(b"\x00" * 8) is None

test_manual_sizes()
test_manual_roundtrip()
test_manual_decode()
print("manual protocol OK")
