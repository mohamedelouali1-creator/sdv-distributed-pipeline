#!/usr/bin/env python3
"""Shared definitions for the SDV ECU UDP bus.

Mirrors the packed C structures defined in
`webots/controllers/sdv_vehicle/ecu_bus.h`.

Each ECU listens on its own loopback UDP port:

    ECU 1 Dynamics   -> 127.0.0.1:6001
    ECU 2 Powertrain -> 127.0.0.1:6002
    ECU 3 ADAS       -> 127.0.0.1:6003
    ECU 4 Body       -> 127.0.0.1:6004
    View camera 3P   -> 127.0.0.1:6005
"""

import socket
import struct
import time

MAGIC = 0x53445631  # "SDV1"

HOST = "127.0.0.1"
BASE_PORT = 6001

DOMAIN_DYNAMICS = 0
DOMAIN_POWERTRAIN = 1
DOMAIN_ADAS = 2
DOMAIN_BODY = 3
DOMAIN_CAMERA3P = 4
# Domains 5..8 unused/obsolete (ports 6006-6009)

DOMAIN_NAMES = {
    DOMAIN_DYNAMICS: "ECU1-Dynamics",
    DOMAIN_POWERTRAIN: "ECU2-Powertrain",
    DOMAIN_ADAS: "ECU3-ADAS",
    DOMAIN_BODY: "ECU4-Body",
    DOMAIN_CAMERA3P: "View-Camera3P",
}

DOMAIN_PORTS = {domain: BASE_PORT + domain for domain in DOMAIN_NAMES}

KIND_STATE = 0
KIND_CAMERA = 1
KIND_LIDAR = 2
KIND_RADAR = 3
KIND_CALIBRATION = 4
KIND_CAMERA_CHASE = 5

ENC_BGRA8 = 0
ENC_FLOAT32 = 1
ENC_RADAR = 2
ENC_JPEG = 3

COMMAND_PORT = 6010
FEEDBACK_PORT = 6011
COMMAND_MAGIC = 0x53445643  # "SDVC"
FEEDBACK_MAGIC = 0x53445646  # "SDVF"
MANUAL_COMMAND_MAGIC = 0x5344564D  # "SDVM"

# Packed C structures, little-endian, no padding.
# magic, domain, kind, seq, sim_time, payload_len, frag_index, frag_count, frag_offset
HEADER_FMT = "<IHHIdIHHI"
HEADER_SIZE = struct.calcsize(HEADER_FMT)

DYNAMICS_FMT = "<13d"       # pos[3], rpy[3], vel[3], omega[3], speed
POWERTRAIN_FMT = "<di4dddd"  # rpm, gear, wheel[4] rad/s, throttle, brake, torque
SENSOR_FMT = "<4HIIf"        # sensor, width, height, channels, encoding, len, fov
SENSOR_HEADER_SIZE = struct.calcsize(SENSOR_FMT)
BODY_FMT = "<4Bi13B"         # indicator, hazard, dipped, antifog, wiper,
                             # door_open[4], window_position[4], door_locked[4],
                             # rear_dumper
RADAR_TARGET_FMT = "<4d"     # distance, received_power, speed, azimuth
RADAR_TARGET_SIZE = struct.calcsize(RADAR_TARGET_FMT)
CALIB_FMT = "<3d9ddII3d9ddI3d9dd"
CALIB_SIZE = struct.calcsize(CALIB_FMT)

# Control plane (UDP between ECU1 / ECU4 and the Webots controller).
COMMAND_FMT = "<IIdddiI"  # magic, seq, steering_angle, target_speed_kmh, brake, enabled, frame_seq
COMMAND_SIZE = struct.calcsize(COMMAND_FMT)
MANUAL_COMMAND_FMT = "<IIdddii"  # magic, seq, steering_angle, throttle, brake, gear, mode
MANUAL_COMMAND_SIZE = struct.calcsize(MANUAL_COMMAND_FMT)
DRIVE_MODE_AUTO = 0
DRIVE_MODE_MANUAL = 1
FEEDBACK_FMT = "<IIdddid"  # magic, seq, sim_time, speed, rpm, gear, steering
FEEDBACK_SIZE = struct.calcsize(FEEDBACK_FMT)
BODY_COMMAND_FMT = "<II4Bi4B4BB"  # magic, seq, indicator, hazard, dipped,
                                 # antifog, wiper, door_open[4],
                                 # window_position[4], rear_dumper
BODY_COMMAND_SIZE = struct.calcsize(BODY_COMMAND_FMT)
BODY_COMMAND_MAGIC = 0x53445642  # "SDVB"



def open_socket(domain):
    """Create and bind the UDP socket associated with an ECU domain."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    # Sensor frames are fragmented into several datagrams; a larger receive
    # buffer avoids dropping a fragment while the previous frame is processed.
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind((HOST, DOMAIN_PORTS[domain]))
    return sock


def open_port(port):
    """Create and bind a raw UDP socket on an explicit loopback port."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
    sock.bind((HOST, port))
    return sock


def pack_command(seq, steering_angle, target_speed_kmh, enabled, frame_seq=0):
    return struct.pack(
        COMMAND_FMT,
        COMMAND_MAGIC,
        seq & 0xFFFFFFFF,
        float(steering_angle),
        float(target_speed_kmh),
        0.0,  # brake (controller derives from enabled)
        1 if enabled else 0,
        int(frame_seq) & 0xFFFFFFFF,
    )


def pack_manual_command(seq, steering_angle, throttle, brake, gear, mode):
    return struct.pack(
        MANUAL_COMMAND_FMT,
        MANUAL_COMMAND_MAGIC,
        seq & 0xFFFFFFFF,
        float(steering_angle),
        float(throttle),
        float(brake),
        int(gear),
        int(mode),
    )


def decode_manual_command(data):
    if len(data) != MANUAL_COMMAND_SIZE:
        return None
    magic, seq, steer, throttle, brake, gear, mode = struct.unpack(
        MANUAL_COMMAND_FMT, data
    )
    if magic != MANUAL_COMMAND_MAGIC:
        return None
    return {
        "seq": seq,
        "steering_angle": steer,
        "throttle": throttle,
        "brake": brake,
        "gear": gear,
        "mode": mode,
    }


def _four(values):
    """Return a 4-tuple of clamped bytes from an optional sequence."""
    if values is None:
        values = ()
    out = []
    for i in range(4):
        value = values[i] if i < len(values) else 0
        out.append(max(0, min(255, int(value))))
    return out


def pack_body_command(
    seq,
    indicator,
    hazard,
    dipped,
    antifog,
    wiper,
    door_open=None,
    window_position=None,
    rear_dumper=0,
):
    doors = _four(door_open)
    windows = _four(window_position)
    return struct.pack(
        BODY_COMMAND_FMT,
        BODY_COMMAND_MAGIC,
        seq & 0xFFFFFFFF,
        int(indicator) & 0xFF,
        1 if hazard else 0,
        1 if dipped else 0,
        1 if antifog else 0,
        int(wiper),
        *doors,
        *windows,
        max(0, min(255, int(rear_dumper))),
    )



def decode_feedback(data):
    if len(data) != FEEDBACK_SIZE:
        return None
    magic, seq, sim_time, speed, rpm, gear, steering = struct.unpack(
        FEEDBACK_FMT, data
    )
    if magic != FEEDBACK_MAGIC:
        return None
    return {
        "seq": seq,
        "time": sim_time,
        "speed_kmh": speed,
        "rpm": rpm,
        "gear": gear,
        "steering_angle": steering,
    }


def _split(message):
    """Return (header dict, fragment bytes) or None if malformed."""
    if len(message) < HEADER_SIZE:
        return None

    (
        magic,
        domain,
        kind,
        seq,
        sim_time,
        payload_len,
        frag_index,
        frag_count,
        frag_offset,
    ) = struct.unpack_from(HEADER_FMT, message, 0)
    if magic != MAGIC:
        return None

    header = {
        "domain": domain,
        "kind": kind,
        "seq": seq,
        "time": sim_time,
        "payload_len": payload_len,
        "frag_index": frag_index,
        "frag_count": frag_count,
        "frag_offset": frag_offset,
    }
    return header, message[HEADER_SIZE:]


def _decode(header, payload):
    """Decode a complete logical payload according to its domain."""
    domain = header["domain"]
    kind = header["kind"]
    msg = {
        "domain": domain,
        "kind": kind,
        "seq": header["seq"],
        "time": header["time"],
    }

    if domain == DOMAIN_DYNAMICS:
        v = struct.unpack_from(DYNAMICS_FMT, payload, 0)
        msg.update(
            position=v[0:3],
            orientation=v[3:6],
            velocity=v[6:9],
            angular_velocity=v[9:12],
            speed_kmh=v[12],
        )
    elif domain == DOMAIN_POWERTRAIN:
        rpm, gear, *rest = struct.unpack_from(POWERTRAIN_FMT, payload, 0)
        msg.update(
            rpm=rpm,
            gear=gear,
            wheel_speed=rest[0:4],
            throttle=rest[4],
            brake=rest[5],
            torque_nm=rest[6],
        )
    elif domain in (DOMAIN_ADAS, DOMAIN_CAMERA3P):
        if kind in (KIND_CAMERA, KIND_CAMERA_CHASE, KIND_LIDAR):
            sensor, width, height, channels, encoding, data_len, fov = (
                struct.unpack_from(SENSOR_FMT, payload, 0)
            )
            msg.update(
                sensor=sensor,
                width=width,
                height=height,
                channels=channels,
                encoding=encoding,
                fov=fov,
                data=payload[SENSOR_HEADER_SIZE : SENSOR_HEADER_SIZE + data_len],
            )
        elif kind == KIND_RADAR:
            count = len(payload) // RADAR_TARGET_SIZE
            targets = []
            for i in range(count):
                distance, power, speed, azimuth = struct.unpack_from(
                    RADAR_TARGET_FMT, payload, i * RADAR_TARGET_SIZE
                )
                targets.append(
                    {
                        "distance": distance,
                        "power": power,
                        "speed": speed,
                        "azimuth": azimuth,
                    }
                )
            msg.update(targets=targets, count=count)
        elif kind == KIND_CALIBRATION:
            c = struct.unpack_from(CALIB_FMT, payload, 0)
            msg.update(
                camera_position=c[0:3],
                camera_orientation=c[3:12],
                camera_fov=c[12],
                camera_width=c[13],
                camera_height=c[14],
                lidar_position=c[15:18],
                lidar_orientation=c[18:27],
                lidar_fov=c[27],
                lidar_width=c[28],
                radar_position=c[29:32],
                radar_orientation=c[32:41],
                radar_fov=c[41],
            )
    elif domain == DOMAIN_BODY:
        values = struct.unpack_from(BODY_FMT, payload, 0)
        msg.update(
            indicator=values[0],
            hazard=values[1],
            dipped=values[2],
            antifog=values[3],
            wiper=values[4],
            door_open=list(values[5:9]),
            window_position=list(values[9:13]),
            door_locked=list(values[13:17]),
            rear_dumper=values[17],
        )

    return msg


def parse(message):
    """Decode a single-datagram message (no fragmentation), else None."""
    split = _split(message)
    if split is None:
        return None
    header, fragment = split
    if header["frag_count"] != 1:
        return None
    return _decode(header, fragment[: header["payload_len"]])


class Reassembler:
    """Reassemble logical messages split over several UDP datagrams.

    Incomplete messages (lost fragment) are discarded after `timeout` seconds
    and the next frame of the same stream is used instead: a lost fragment
    drops that frame, it does not stall the stream.
    """

    def __init__(self, timeout=2.0):
        self._pending = {}
        self._timeout = timeout
        self.dropped_frames = 0

    def _evict(self, now):
        stale = [
            key
            for key, entry in self._pending.items()
            if now - entry["last"] > self._timeout
        ]
        for key in stale:
            del self._pending[key]
            self.dropped_frames += 1

    def feed(self, message):
        """Feed one datagram; return a decoded message dict when complete."""
        now = time.monotonic()
        self._evict(now)

        split = _split(message)
        if split is None:
            return None
        header, fragment = split

        if header["frag_count"] <= 1:
            return _decode(header, fragment[: header["payload_len"]])

        key = (header["domain"], header["kind"], header["seq"])
        entry = self._pending.get(key)
        if entry is None or entry["length"] != header["payload_len"]:
            entry = {
                "parts": {},
                "length": header["payload_len"],
                "count": header["frag_count"],
                "last": now,
            }
            self._pending[key] = entry

        entry["parts"][header["frag_index"]] = (
            header["frag_offset"],
            fragment,
        )
        entry["last"] = now

        if len(entry["parts"]) < entry["count"]:
            return None

        payload = bytearray(entry["length"])
        for offset, chunk in entry["parts"].values():
            payload[offset : offset + len(chunk)] = chunk
        del self._pending[key]
        return _decode(header, bytes(payload))

