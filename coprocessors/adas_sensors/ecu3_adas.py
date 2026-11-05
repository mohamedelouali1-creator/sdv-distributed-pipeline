#!/usr/bin/env python3
"""ECU 3 - ADAS perception.

Binds 127.0.0.1:6003 and performs the perception processing that used to be
inside the Webots controller:

    front camera -> yellow line angle (filtered)
    LiDAR        -> obstacle angle + distance
    radar        -> nearest target + time-to-collision

    It sends the processed signals directly to the Decision Maker over gRPC at
    a fixed 20 Hz, publishes ADAS telemetry to the abstraction gateway, and
    optionally keeps raw frames available to monitoring applications.

The receiver/publisher runs in its own thread so the camera/LiDAR/radar
ingestion and the gRPC publication never depend on how fast matplotlib draws.
The UI thread only reads the latest snapshot.
"""

import argparse
import math
import os
import queue
import select
import sys
import threading
import time

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

import grpc

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "common")))

import sdv_pb2
import sdv_pb2_grpc
import sdv_protocol as p
from telemetry import TelemetryPublisher
from log import print, enable

LINE_REF_BGR = (95, 187, 203)  # same reference as the former C controller
LINE_COLOR_TOLERANCE = 30
OBSTACLE_MAX_RANGE = 20.0
PUBLISH_PERIOD = 0.05  # 20 Hz, same cadence as the former camera loop
DATA_TIMEOUT = 0.5


def decode_bgr(msg):
    """Decode a camera message (BGRA8 or JPEG) to a BGR uint8 array."""
    width, height = int(msg["width"]), int(msg["height"])
    channels = int(msg["channels"])
    encoding = int(msg.get("encoding", p.ENC_BGRA8))

    if encoding == p.ENC_JPEG:
        raw = np.frombuffer(msg["data"], dtype=np.uint8)
        try:
            import cv2

            image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if image is not None:
                return image
        except ImportError:
            pass
        try:
            from PIL import Image
            import io

            rgb = np.array(Image.open(io.BytesIO(msg["data"])).convert("RGB"))
            return rgb[:, :, ::-1]
        except ImportError:
            return None

    raw = np.frombuffer(msg["data"], dtype=np.uint8)
    if channels == 4:
        return raw.reshape(height, width, 4)[:, :, :3]
    if channels == 3:
        return raw.reshape(height, width, 3)
    return raw.reshape(height, width)


def decode_camera(msg):
    """Camera message (BGRA8 or JPEG) -> RGB numpy array (height, width, 3)."""
    image = decode_bgr(msg)
    if image is None:
        return np.zeros((int(msg["height"]), int(msg["width"]), 3), dtype=np.uint8)
    if image.ndim == 3:
        return image[:, :, ::-1].copy()
    return image


def decode_lidar(msg):
    """float32 ranges -> (angles_rad, ranges_m) with NaN for invalid points."""
    width = msg["width"]
    fov = float(msg["fov"]) or np.pi
    ranges = np.frombuffer(msg["data"], dtype=np.float32).astype(np.float64)
    ranges[~np.isfinite(ranges)] = np.nan
    angles = np.linspace(-fov / 2.0, fov / 2.0, width)
    return angles, ranges


def process_camera_image(image, fov):
    """Return the yellow-line angle (rad), or None (port of the C code)."""
    if image is None or image.ndim < 3:
        return None
    height, width = image.shape[:2]
    b = image[:, :, 0].astype(np.int16)
    g = image[:, :, 1].astype(np.int16)
    r = image[:, :, 2].astype(np.int16)
    ref_b, ref_g, ref_r = LINE_REF_BGR
    diff = np.abs(b - ref_b) + np.abs(g - ref_g) + np.abs(r - ref_r)
    cols = np.nonzero(diff < LINE_COLOR_TOLERANCE)[1]
    if cols.size == 0:
        return None
    return (float(cols.mean()) / width - 0.5) * fov


def process_sick_data(ranges, width, fov):
    """Return (obstacle_angle, obstacle_distance) or (None, None)."""
    if fov <= 0.0 or width <= 0:
        return None, None
    half = 20  # original autonomous_vehicle.c uses HALF_AREA = 20 indices
    half = max(1, min(half, width // 2))
    center = width // 2
    window = ranges[center - half : center + half]
    valid = np.isfinite(window) & (window < OBSTACLE_MAX_RANGE)
    if not valid.any():
        return None, None
    indices = np.nonzero(valid)[0] + (center - half)
    angle = (float(indices.mean()) / width - 0.5) * fov
    distance = float(window[valid].mean())
    return angle, distance


class AngleFilter:
    """3-sample moving average, same behaviour as the former C filter."""

    def __init__(self):
        self.values = [0.0, 0.0, 0.0]
        self.first = True

    def update(self, value):
        if self.first or value is None:
            self.first = False
            self.values = [0.0, 0.0, 0.0]
        else:
            self.values.pop(0)
            self.values.append(value)
        if value is None:
            return None
        self.values[-1] = value
        return sum(self.values) / len(self.values)


class DecisionPublisher(threading.Thread):
    def __init__(self, target):
        super().__init__(daemon=True)
        self._queue = queue.Queue(maxsize=2)
        self._stub = sdv_pb2_grpc.DecisionIngestStub(
            grpc.insecure_channel(target)
        )
        self._last_error = 0.0
        self.sent = 0
        self.failed = 0

    def submit(self, frame):
        try:
            self._queue.put_nowait(frame)
        except queue.Full:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self._queue.put_nowait(frame)
            except queue.Full:
                pass

    def run(self):
        while True:
            frame = self._queue.get()
            try:
                self._stub.Ingest(frame, timeout=0.5)
                self.sent += 1
            except grpc.RpcError as exc:
                self.failed += 1
                now = time.monotonic()
                if now - self._last_error >= 1.0:
                    self._last_error = now
                    print(
                        f"[ECU3-ADAS] decision publish failed: {exc.code().name}",
                        file=sys.stderr,
                        flush=True,
                    )


class MonitoringPublisher(threading.Thread):
    def __init__(self, target):
        super().__init__(daemon=True)
        self._queue = queue.Queue(maxsize=1)
        self._stub = sdv_pb2_grpc.MonitoringIngestStub(
            grpc.insecure_channel(target)
        )
        self._last_error = 0.0
        self.sent = 0
        self.failed = 0

    def submit(self, bundle):
        try:
            self._queue.put_nowait(bundle)
        except queue.Full:
            # drop if queue full
            pass

    def run(self):
        while True:
            bundle = self._queue.get()
            try:
                self._stub.Publish(bundle, timeout=0.5)
                self.sent += 1
            except grpc.RpcError as exc:
                self.failed += 1
                now = time.monotonic()
                if now - self._last_error >= 1.0:
                    self._last_error = now
                    print(
                        f"[ECU3-ADAS] monitoring publish failed: {exc.code().name}",
                        file=sys.stderr,
                        flush=True,
                    )


def build_perception_frame(state, seq, include_front, include_chase, include_lidar):
    line = state["line_angle"]
    obs_angle = state["obstacle_angle"]
    obs_dist = state["obstacle_distance"]

    processed = sdv_pb2.ProcessedPerception(
        yellow_line_angle=line if line is not None else float("nan"),
        line_detected=line is not None,
        obstacle_angle=obs_angle if obs_angle is not None else float("nan"),
        obstacle_distance=obs_dist if obs_dist is not None else float("nan"),
        obstacle_detected=obs_angle is not None,
        radar_count=0,
        radar_nearest_distance=float("nan"),
        radar_nearest_speed=float("nan"),
        radar_nearest_azimuth=float("nan"),
        radar_ttc=float("nan"),
        camera_seq=state["camera_seq"],
        lidar_seq=state["lidar_seq"],
        frame_seq=state["frame_seq"],
    )
    frame = sdv_pb2.PerceptionFrame(
        seq=seq, sim_time=state["time"], processed=processed
    )

    if include_front and state["front_raw"] is not None:
        data, width, height, fov, encoding = state["front_raw"]
        frame.front_camera.CopyFrom(
            sdv_pb2.RawFrame(
                width=width,
                height=height,
                channels=4 if encoding == p.ENC_BGRA8 else 3,
                fov=fov,
                data=data,
                encoding=encoding,
            )
        )
    if include_chase and state["chase_raw"] is not None:
        data, width, height, fov, encoding = state["chase_raw"]
        frame.chase_camera.CopyFrom(
            sdv_pb2.RawFrame(
                width=width,
                height=height,
                channels=4 if encoding == p.ENC_BGRA8 else 3,
                fov=fov,
                data=data,
                encoding=encoding,
            )
        )
    if include_lidar and state["lidar_raw"] is not None:
        data, width, fov = state["lidar_raw"]
        frame.lidar.CopyFrom(
            sdv_pb2.RawFrame(
                width=width,
                height=1,
                channels=1,
                fov=fov,
                data=data,
                encoding=p.ENC_FLOAT32,
            )
        )

    return frame


def build_adas_telemetry(state, seq):
    line = state["line_angle"]
    obs_angle = state["obstacle_angle"]
    obs_dist = state["obstacle_distance"]
    return sdv_pb2.TelemetryFrame(
        adas=sdv_pb2.AdasTelemetry(
            seq=seq,
            sim_time=state["time"],
            yellow_line_angle=line if line is not None else float("nan"),
            line_detected=line is not None,
            obstacle_angle=obs_angle if obs_angle is not None else float("nan"),
            obstacle_distance=obs_dist if obs_dist is not None else float("nan"),
            obstacle_detected=obs_angle is not None,
            radar_count=0,
            radar_nearest_distance=float("nan"),
            radar_nearest_speed=float("nan"),
            radar_nearest_azimuth=float("nan"),
            radar_ttc=float("nan"),
            camera_seq=state["camera_seq"],
            lidar_seq=state["lidar_seq"],
            frame_seq=state["frame_seq"],
        )
    )


class AdasReceiver(threading.Thread):
    """UDP ingestion + perception processing + fixed-rate gRPC publication."""

    def __init__(self, publisher, print_interval, monitoring_publisher=None,
                 raw_rate=0.0, telemetry_publisher=None):
        super().__init__(name="ecu3-receiver", daemon=True)
        self.publisher = publisher
        self.print_interval = print_interval
        self.monitoring_publisher = monitoring_publisher
        self.telemetry_publisher = telemetry_publisher
        self._telemetry_seq = 0
        self.raw_rate = float(raw_rate) if raw_rate else 0.0
        self._raw_seq = 0
        self._last_raw_publish = 0.0
        self.sock = p.open_socket(p.DOMAIN_ADAS)
        self.sock.setblocking(False)
        self.reassembler = p.Reassembler(timeout=1.0)
        self.angle_filter = AngleFilter()
        self.lock = threading.RLock()
        self.stop_event = threading.Event()

        self.state = {
            "camera": None,
            "camera_raw": None,
            "camera_shape": None,
            "chase": None,
            "lidar": None,
            "front_raw": None,
            "chase_raw": None,
            "lidar_raw": None,
            "line_angle": None,
            "obstacle_angle": None,
            "obstacle_distance": None,
            "camera_seq": 0,
            "lidar_seq": 0,
            "calibration": None,
            "time": 0.0,
            "camera_shape": None,
            "chase_shape": None,
        }
        self.versions = {"camera": 0, "chase": 0, "lidar": 0, "radar": 0}
        self.last_print = {"camera": 0.0, "chase": 0.0, "lidar": 0.0, "radar": 0.0}
        self._publish_index = 0
        self._publish_seq = 0
        self._pending_frame_seq = 0
        self._camera_received_at = 0.0
        self._published_frame_seq = 0
        self._lidar_frame_seq = 0
        self._last_data = 0.0

    def stop(self):
        self.stop_event.set()
        self.join(timeout=1.0)

    def snapshot(self):
        with self.lock:
            return {
                "state": dict(self.state),
                "versions": dict(self.versions),
                "published": self.publisher.sent if self.publisher else 0,
                "failed": self.publisher.failed if self.publisher else 0,
            }

    def run(self):
        while not self.stop_event.is_set():
            try:
                ready, _, _ = select.select([self.sock], [], [], 0.02)
            except (OSError, ValueError):
                break
            if ready:
                self._drain()
            self._maybe_publish()
            self._maybe_publish_raw()
            now = time.monotonic()
            if not hasattr(self, "_last_df_log"):
                self._last_df_log = now
                self._cam_count = 0
                self._lidar_count = 0
                self._camera_recv_time = 0.0
            # counts
            self._cam_count = self.state.get("camera_seq", 0)
            self._lidar_count = self.state.get("lidar_seq", 0)
            if now - self._last_df_log >= 1.0:
                self._last_df_log = now
                latency_ms = 0.0
                if getattr(self, "_camera_received_at", 0.0):
                    latency_ms = (now - self._camera_received_at) * 1000.0
                print(
                    f"[ECU3-ADAS] dropped_frames={self.reassembler.dropped_frames} "
                    f"camera_received={self._cam_count} "
                    f"lidar_received={self._lidar_count} "
                    f"camera_seq={self.state.get('camera_seq')} "
                    f"lidar_seq={self.state.get('lidar_seq')} "
                    f"frame_seq={self.state.get('frame_seq')} "
                    f"udp_to_publish_ms={latency_ms:.1f}",
                    flush=True,
                )

    def _drain(self):
        while True:
            try:
                message, _ = self.sock.recvfrom(65535)
            except BlockingIOError:
                break
            msg = self.reassembler.feed(message)
            if msg is None or msg["domain"] != p.DOMAIN_ADAS:
                continue
            self._handle(msg)

    def _rate_ok(self, kind, now):
        if not self.print_interval:
            return True
        if now - self.last_print[kind] >= self.print_interval:
            self.last_print[kind] = now
            return True
        return False

    def _handle(self, msg):
        now = time.monotonic()
        with self.lock:
            self.state["time"] = msg["time"]
            self._last_data = now

            if msg["kind"] == p.KIND_CAMERA:
                width, height, fov = msg["width"], msg["height"], msg["fov"]
                encoding = int(msg.get("encoding", p.ENC_BGRA8))
                image = decode_bgr(msg)
                self.state["camera_raw"] = image
                self.state["camera_shape"] = (height, width, 3)
                self.state["front_raw"] = (msg["data"], width, height, fov, encoding)
                self.state["line_angle"] = self.angle_filter.update(
                    process_camera_image(image, fov)
                )
                self.state["camera_seq"] += 1
                self.state["frame_seq"] = int(msg["seq"])
                self._pending_frame_seq = int(msg["seq"])
                self._camera_received_at = time.monotonic()
                self.versions["camera"] += 1
                # publish immediately if lidar already arrived for this frame
                if self._lidar_frame_seq == self._pending_frame_seq and self._published_frame_seq != self._pending_frame_seq:
                    self._publish_now()
                if self._rate_ok("camera", now):
                    line_text = (
                        "none"
                        if self.state["line_angle"] is None
                        else f"{math.degrees(self.state['line_angle']):+.1f}deg"
                    )
                    enc_name = "jpeg" if encoding == p.ENC_JPEG else "bgra"
                    print(
                        f"[ECU3-ADAS] t={msg['time']:.2f}s camera "
                        f"{width}x{height}x{msg['channels']} {enc_name} "
                        f"{len(msg['data'])}B fov={fov:.2f}rad line={line_text}",
                        flush=True,
                    )

            elif msg["kind"] == p.KIND_CAMERA_CHASE:
                self.state["chase"] = decode_camera(msg)
                self.state["chase_shape"] = self.state["chase"].shape
                self.state["chase_raw"] = (
                    msg["data"],
                    msg["width"],
                    msg["height"],
                    msg["fov"],
                    int(msg.get("encoding", p.ENC_BGRA8)),
                )
                self.versions["chase"] += 1
                if self._rate_ok("chase", now):
                    print(
                        f"[ECU3-ADAS] t={msg['time']:.2f}s chase camera "
                        f"{msg['width']}x{msg['height']}x{msg['channels']} "
                        f"{len(msg['data'])}B fov={msg['fov']:.2f}rad",
                        flush=True,
                    )

            elif msg["kind"] == p.KIND_LIDAR:
                ranges = np.frombuffer(msg["data"], dtype=np.float32).astype(
                    np.float64
                )
                self.state["lidar"] = decode_lidar(msg)
                self.state["lidar_raw"] = (msg["data"], msg["width"], msg["fov"])
                angle, distance = process_sick_data(ranges, msg["width"], msg["fov"])
                self.state["obstacle_angle"] = angle
                self.state["obstacle_distance"] = distance
                self.state["lidar_seq"] += 1
                self.state["frame_seq"] = int(msg["seq"])
                self._lidar_frame_seq = int(msg["seq"])
                self.versions["lidar"] += 1
                if self._pending_frame_seq == int(msg["seq"]) and self._published_frame_seq != int(msg["seq"]):
                    self._publish_now()
                if self._rate_ok("lidar", now):
                    if angle is None:
                        obstacle_text = "none"
                    else:
                        obstacle_text = (
                            f"dist={distance:.1f}m "
                            f"angle={math.degrees(angle):+.1f}deg"
                        )
                    print(
                        f"[ECU3-ADAS] t={msg['time']:.2f}s lidar "
                        f"{msg['width']}x{msg['height']} float32 "
                        f"{len(msg['data'])}B obstacle={obstacle_text}",
                        flush=True,
                    )


            elif msg["kind"] == p.KIND_CALIBRATION:
                if self.state["calibration"] is None:
                    self.state["calibration"] = msg
                    print(
                        "[ECU3-ADAS] calibration "
                        f"camera={msg['camera_width']}x{msg['camera_height']} "
                        f"fov={msg['camera_fov']:.2f} "
                        f"pos=({msg['camera_position'][0]:.2f},"
                        f"{msg['camera_position'][1]:.2f},"
                        f"{msg['camera_position'][2]:.2f})m "
                        f"lidar(radar) pos="
                        f"({msg['lidar_position'][0]:.2f},"
                        f"{msg['lidar_position'][1]:.2f},"
                        f"{msg['lidar_position'][2]:.2f})/"
                        f"({msg['radar_position'][0]:.2f},"
                        f"{msg['radar_position'][1]:.2f},"
                        f"{msg['radar_position'][2]:.2f})m",
                        flush=True,
                    )

    def _publish_now(self):
        if self.publisher is None:
            return
        now = time.monotonic()
        if self._last_data == 0.0 or now - self._last_data > DATA_TIMEOUT:
            self._last_data = now
        with self.lock:
            self._publish_seq += 1
            frame = build_perception_frame(
                self.state,
                self._publish_seq,
                include_front=False,
                include_chase=False,
                include_lidar=False,
            )
            self._publish_index += 1
            self._published_frame_seq = self.state["frame_seq"]
            telemetry_frame = None
            if self.telemetry_publisher is not None:
                self._telemetry_seq += 1
                telemetry_frame = build_adas_telemetry(self.state, self._telemetry_seq)
        self.publisher.submit(frame)
        if telemetry_frame is not None:
            self.telemetry_publisher.submit(telemetry_frame)

    def _maybe_publish(self):
        # fallback: if lidar missing for a frame, publish after ~15 ms
        now = time.monotonic()
        if self._pending_frame_seq == 0 or self._published_frame_seq == self._pending_frame_seq:
            return
        if now - self._camera_received_at < 0.015:
            return
        if self.publisher is None:
            return
        if self._last_data == 0.0 or now - self._last_data > DATA_TIMEOUT:
            self._last_data = now
        self._publish_now()
    def _maybe_publish_raw(self):
        if self.monitoring_publisher is None or self.raw_rate <= 0.0:
            return
        now = time.monotonic()
        if now - self._last_raw_publish < 1.0 / self.raw_rate:
            return
        with self.lock:
            front = self.state.get("front_raw")
            lidar = self.state.get("lidar_raw")
            if front is None and lidar is None:
                return
            self._raw_seq += 1
            bundle = sdv_pb2.RawBundle(seq=self._raw_seq, sim_time=self.state.get("time", 0.0))
            if front is not None:
                data, width, height, fov, encoding = front
                bundle.front_camera.CopyFrom(
                    sdv_pb2.RawFrame(
                        width=width,
                        height=height,
                        channels=4 if encoding == p.ENC_BGRA8 else 3,
                        fov=fov,
                        data=data,
                        encoding=encoding,
                    )
                )
            if lidar is not None:
                data, width, fov = lidar
                bundle.lidar.CopyFrom(
                    sdv_pb2.RawFrame(
                        width=width,
                        height=1,
                        channels=1,
                        fov=fov,
                        data=data,
                        encoding=p.ENC_FLOAT32,
                    )
                )
            self._last_raw_publish = now
        self.monitoring_publisher.submit(bundle)



def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass

    parser = argparse.ArgumentParser(description="SDV ECU3 - ADAS")
    parser.add_argument(
        "--rate",
        type=float,
        default=1.0,
        help="console print rate in Hz (0 = print every frame)",
    )
    parser.add_argument(
        "--save",
        metavar="PATH",
        help="headless mode: run for --seconds then save the figure to PATH",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=5.0,
        help="duration of the --save headless capture",
    )
    parser.add_argument("--dm", default="127.0.0.1:50052")
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument(
        "--no-grpc", action="store_true", help="disable control and telemetry publication"
    )
    parser.add_argument(
        "--raw-rate", type=float, default=0.0, help="monitoring raw publish rate Hz (0=disabled)"
    )
    parser.add_argument(
        "--no-ui", action="store_true", help="disable matplotlib UI"
    )
    parser.add_argument(
        "--logs", action="store_true", help="enable logs"
    )
    args = parser.parse_args()
    enable(args.logs)
    print_interval = 1.0 / args.rate if args.rate > 0 else 0.0

    if not args.save and plt.get_backend().lower() in {
        "agg",
        "pdf",
        "ps",
        "svg",
        "cairo",
        "template",
    }:
        print(
            "Warning: matplotlib backend is not interactive "
            f"('{plt.get_backend()}'). Use a desktop session or set "
            "MPLBACKEND=QtAgg to see the live window.",
            file=sys.stderr,
        )

    for name, path in (("rmem_max", "/proc/sys/net/core/rmem_max"), ("wmem_max", "/proc/sys/net/core/wmem_max")):
        try:
            with open(path) as f:
                val = int(f.read().strip())
            if val < 320 * 180 * 4:
                print(
                    f"[ECU3-ADAS] WARNING: net.core.{name}={val} < image size; "
                    f"UDP fragments may be dropped. Run: sudo sysctl -w net.core.{name}=4194304",
                    file=sys.stderr,
                )
            else:
                print(f"[ECU3-ADAS] net.core.{name}={val}")
        except Exception:
            pass

    publisher = None
    telemetry_publisher = None
    if not args.no_grpc:
        publisher = DecisionPublisher(args.dm)
        publisher.start()
        telemetry_publisher = TelemetryPublisher(args.gateway, "ECU3")
        telemetry_publisher.start()
        print(
            f"ECU3 decisions -> {args.dm} | telemetry -> {args.gateway}",
            flush=True,
        )

    monitoring_publisher = None
    if not args.no_grpc and args.raw_rate and args.raw_rate > 0:
        monitoring_publisher = MonitoringPublisher(args.gateway)
        monitoring_publisher.start()
        print(f"ECU3 publishing monitoring at {args.raw_rate}Hz")

    receiver = AdasReceiver(
        publisher, print_interval, monitoring_publisher, args.raw_rate,
        telemetry_publisher,
    )
    receiver.start()
    print(f"ECU3 ADAS listening on {p.HOST}:{p.DOMAIN_PORTS[p.DOMAIN_ADAS]}")

    if args.no_ui:
        try:
            while True:
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        receiver.stop()
        if monitoring_publisher is not None:
            monitoring_publisher.join(timeout=1.0)
        return 0

    fig, ((ax_cam, ax_chase), (ax_lidar, ax_radar)) = plt.subplots(
        2, 2, figsize=(12, 8)
    )
    if hasattr(fig.canvas, "manager") and hasattr(fig.canvas.manager, "set_window_title"):
        fig.canvas.manager.set_window_title("SDV ECU3 - ADAS")
    ax_cam.set_title("Front camera")
    ax_cam.axis("off")
    ax_chase.set_title("Chase camera (3rd person)")
    ax_chase.axis("off")
    ax_lidar.set_title("LiDAR (top view, obstacle window)")
    ax_lidar.set_xlabel("x (m)")
    ax_lidar.set_ylabel("y (m)")
    ax_lidar.set_aspect("equal", adjustable="box")
    ax_lidar.grid(True, alpha=0.3)
    (lidar_line,) = ax_lidar.plot([], [], ".", ms=3, color="tab:red")
    ax_lidar.plot([0], [0], marker=">", color="tab:blue", ms=9, linestyle="None")
    lidar_rings = [
        plt.Circle((0, 0), radius, fill=False, ls="--", lw=0.8, color="0.6")
        for radius in (10.0, 20.0, 30.0)
    ]
    for ring in lidar_rings:
        ax_lidar.add_patch(ring)
    ax_lidar.set_xlim(-30, 30)
    ax_lidar.set_ylim(-30, 30)

    ax_radar.set_title("Radar raw targets")
    ax_radar.set_xlabel("azimuth (deg)")
    ax_radar.set_ylabel("distance (m)")
    ax_radar.grid(True, alpha=0.3)
    radar_scatter = ax_radar.scatter(
        [], [], c=[], cmap="viridis", vmin=0, vmax=30, s=35, edgecolors="k"
    )
    ax_radar.set_xlim(-35, 35)
    ax_radar.set_ylim(0, 5)
    colorbar = fig.colorbar(radar_scatter, ax=ax_radar, pad=0.01)
    colorbar.set_label("received power (dBm)")

    status = fig.suptitle("SDV ECU3 - ADAS")
    cam_artist = None
    chase_artist = None
    seen_versions = {"camera": 0, "chase": 0, "lidar": 0}
    calibration_applied = False

    def update(_frame):
        nonlocal cam_artist, chase_artist, calibration_applied
        snapshot = receiver.snapshot()
        state = snapshot["state"]
        versions = snapshot["versions"]

        if versions["camera"] != seen_versions["camera"]:
            seen_versions["camera"] = versions["camera"]
            raw = state.get("camera_raw")
            image = None
            if isinstance(raw, np.ndarray):
                image = raw[:, :, ::-1].copy() if raw.ndim == 3 else raw
            elif raw is not None:
                data, width, height, channels = raw
                if channels == 4:
                    image = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 4)[:, :, [2, 1, 0]]
                elif channels == 3:
                    image = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)[:, :, ::-1]
            if image is not None:
                state["camera"] = image
                state["camera_shape"] = image.shape
                if cam_artist is None:
                    cam_artist = ax_cam.imshow(
                        image, interpolation="bilinear", aspect="auto"
                    )
                    ax_cam.set_title(f"Front camera {image.shape[1]}x{image.shape[0]}")
                else:
                    cam_artist.set_data(image)
                    cam_artist.set_clim(vmin=0, vmax=255)

        if versions["chase"] != seen_versions["chase"]:
            seen_versions["chase"] = versions["chase"]
            image = state["chase"]
            if image is not None:
                if chase_artist is None:
                    chase_artist = ax_chase.imshow(
                        image, interpolation="bilinear", aspect="auto"
                    )
                    ax_chase.set_title(
                        f"Chase camera {image.shape[1]}x{image.shape[0]}"
                    )
                else:
                    chase_artist.set_data(image)
                    chase_artist.set_clim(vmin=0, vmax=255)

        if versions["lidar"] != seen_versions["lidar"]:
            seen_versions["lidar"] = versions["lidar"]
            lidar = state["lidar"]
            if lidar is not None:
                angles, ranges = lidar
                lidar_line.set_data(
                    ranges * np.cos(angles), ranges * np.sin(angles)
                )
                finite = ranges[np.isfinite(ranges)]
                limit = 10.0
                if finite.size:
                    limit = max(limit, float(np.percentile(finite, 99)) * 1.1)
                ax_lidar.set_xlim(-limit, limit)
                ax_lidar.set_ylim(-limit, limit)
                for i, ring in enumerate(lidar_rings):
                    ring.set_radius(limit * (i + 1) / len(lidar_rings))


        calibration = state["calibration"]
        if calibration is not None and not calibration_applied:
            calibration_applied = True
            if calibration["radar_fov"] > 0.0:
                half = np.degrees(calibration["radar_fov"]) / 2.0
                ax_radar.set_xlim(-half * 1.1, half * 1.1)

        camera_text = "waiting"
        if state["camera_shape"]:
            height, width = state["camera_shape"][:2]
            camera_text = f"{width}x{height}"
        chase_text = "waiting"
        if state["chase_shape"]:
            height, width = state["chase_shape"][:2]
            chase_text = f"{width}x{height}"
        lidar_text = "ready" if state["lidar"] is not None else "waiting"
        if state["line_angle"] is None:
            line_text = "line=none"
        else:
            line_text = f"line={math.degrees(state['line_angle']):+.1f}deg"
        if state["obstacle_distance"] is None:
            obstacle_text = "obs=none"
        else:
            obstacle_text = f"obs={state['obstacle_distance']:.1f}m"
        status.set_text(
            f"SDV ECU3 - ADAS   t={state['time']:.2f}s   "
            f"camera {camera_text}   chase {chase_text}   "
            f"lidar {lidar_text}   "
            f"{line_text} {obstacle_text}   "
            f"pub {snapshot['published']} ko {snapshot['failed']}"
        )

        artists = []
        if cam_artist is not None:
            artists.append(cam_artist)
        if chase_artist is not None:
            artists.append(chase_artist)
        return tuple(artists)

    if args.save:
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            update(0)
            plt.pause(0.01)
        fig.tight_layout(rect=(0, 0, 1, 0.95))
        fig.savefig(args.save, dpi=110)
        print(
            f"saved {args.save} | published={publisher.sent if publisher else 0} "
            f"failed={publisher.failed if publisher else 0}"
        )
        receiver.stop()
        return 0

    animation = FuncAnimation(
        fig, update, interval=100, blit=False, cache_frame_data=False
    )
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    plt.show()
    del animation
    receiver.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
