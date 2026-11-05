#!/usr/bin/env python3
"""SDV Monitoring System.

Tkinter GUI with four tabs (Dynamics, Powertrain, Body, ADAS). Signals are
polled in batch from KUKSA DataBroker (val.v2). The ADAS tab additionally
displays the front camera image and a top-view LiDAR plot streamed live from
the Abstraction Gateway (MonitoringStream service).

Launch:
    python3 apps/monitoring_system_app.py [--broker ...] [--gateway ...]
"""

import argparse
import math
import os
import queue
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for path in (ROOT, os.path.join(ROOT, "gen"), os.path.join(ROOT, "common")):
    sys.path.insert(0, path)

import grpc
import numpy as np
from kuksa.val.v2 import types_pb2, val_pb2, val_pb2_grpc
import sdv_pb2
import sdv_pb2_grpc
import sdv_protocol as p

import tkinter as tk
from tkinter import ttk, font as tkfont
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.patches import Circle as MplCircle

try:
    from gateway.abstraction_gateway import VSS_SIGNALS
except Exception:
    VSS_SIGNALS = {}

TABS = ("dynamics", "powertrain", "body", "adas")
DEFAULT_VSS_SIGNALS = {
    "dynamics": [
        ("speed_kmh", "Vehicle.Speed", "float"),
        ("roll_deg", "Vehicle.AngularVelocity.Roll", "float"),
        ("pitch_deg", "Vehicle.AngularVelocity.Pitch", "float"),
        ("yaw_deg", "Vehicle.AngularVelocity.Yaw", "float"),
    ],
    "powertrain": [
        ("rpm", "Vehicle.Powertrain.CombustionEngine.Speed", "float"),
        ("torque_nm", "Vehicle.Powertrain.CombustionEngine.Torque", "float"),
        ("gear", "Vehicle.Powertrain.Transmission.SelectedGear", "int32"),
        ("wheel_fl_kmh", "Vehicle.Chassis.Axle.Row1.Wheel.Left.Speed", "float"),
        ("wheel_fr_kmh", "Vehicle.Chassis.Axle.Row1.Wheel.Right.Speed", "float"),
        ("wheel_rl_kmh", "Vehicle.Chassis.Axle.Row2.Wheel.Left.Speed", "float"),
        ("wheel_rr_kmh", "Vehicle.Chassis.Axle.Row2.Wheel.Right.Speed", "float"),
        ("throttle_pct", "Vehicle.Chassis.Accelerator.PedalPosition", "uint32"),
        ("brake_pct", "Vehicle.Chassis.Brake.PedalPosition", "uint32"),
    ],
    "body": [
        ("dipped", "Vehicle.Body.Lights.Beam.Low.IsOn", "bool"),
        ("antifog", "Vehicle.Body.Lights.Fog.Front.IsOn", "bool"),
        ("hazard", "Vehicle.Body.Lights.Hazard.IsSignaling", "bool"),
        ("turn_right", "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignaling", "bool"),
        ("turn_left", "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignaling", "bool"),
        ("wiper_mode", "Vehicle.Body.Windshield.Front.Wiping.Mode", "string"),
    ],
    "adas": [
        ("line_detected", "Vehicle.ADAS.LaneDepartureDetection.IsWarning", "bool"),
    ],
}
if not VSS_SIGNALS:
    VSS_SIGNALS = DEFAULT_VSS_SIGNALS

TITLES = {
    "dynamics": "Dynamics",
    "powertrain": "Powertrain",
    "body": "Body",
    "adas": "ADAS",
}

BG_COLOR = "#12141c"
FG_COLOR = "#d6d9e0"
ACCENT = "#4fc3f7"
WARN = "#ef5350"
OK = "#66bb6a"
POLL_MS = 200


def _vss_value(datapoint):
    typed = datapoint.value.WhichOneof("typed_value")
    if typed is None:
        return None
    return getattr(datapoint.value, typed)


class SignalPoller(threading.Thread):
    """Batch GetValues from KUKSA DataBroker on a fixed rate."""

    def __init__(self, broker, out_queue, rate_hz=5.0):
        super().__init__(name="signal-poller", daemon=True)
        self._out = out_queue
        self._period = max(0.1, 1.0 / rate_hz)
        self._stub = val_pb2_grpc.VALStub(grpc.insecure_channel(broker))
        self._stop = threading.Event()

    def run(self):
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                values = {}
                for source in TABS:
                    values.update(self._fetch_source(source))
                self._out.put(("values", values))
            except grpc.RpcError as exc:
                self._out.put(("broker_error", exc.code().name))
            elapsed = time.monotonic() - started
            self._stop.wait(max(0.01, self._period - elapsed))

    def _fetch_source(self, source):
        paths = [path for _f, path, _k in VSS_SIGNALS.get(source, ())]
        if not paths:
            return {}
        try:
            request = val_pb2.GetValuesRequest()
            for path in paths:
                request.signal_ids.add().path = path
            response = self._stub.GetValues(request, timeout=0.5)
            return {path: _vss_value(dp) for path, dp in zip(paths, response.data_points)}
        except grpc.RpcError:
            return self._fetch_individually(paths)

    def _fetch_individually(self, paths):
        values = {}
        for path in paths:
            try:
                request = val_pb2.GetValueRequest()
                request.signal_id.path = path
                values[path] = _vss_value(self._stub.GetValue(request, timeout=0.3).data_point)
            except grpc.RpcError:
                values[path] = None
        return values

    def stop(self):
        self._stop.set()


class RawStreamClient(threading.Thread):
    """Subscribes to MonitoringStream on the gateway for camera + LiDAR."""

    def __init__(self, gateway, out_queue):
        super().__init__(name="raw-stream", daemon=True)
        self._gateway = gateway
        self._out = out_queue
        self._stop = threading.Event()

    def run(self):
        while not self._stop.is_set():
            try:
                channel = grpc.insecure_channel(self._gateway)
                grpc.channel_ready_future(channel).result(timeout=2.0)
                stub = sdv_pb2_grpc.MonitoringStreamStub(channel)
                for bundle in stub.Subscribe(sdv_pb2.SubscribeRequest(), timeout=3600):
                    self._dispatch(bundle)
                self._out.put(("stream_error", "EOF"))
            except grpc.FutureTimeoutError:
                self._out.put(("stream_error", "UNAVAILABLE"))
            except grpc.RpcError as exc:
                code = exc.code().name if hasattr(exc, "code") else str(exc)
                self._out.put(("stream_error", code))
            self._stop.wait(2.0)

    def _dispatch(self, bundle):
        front = bundle.front_camera
        if front.width and front.height and front.data:
            self._out.put(("camera", _decode_camera(front), bundle.seq))
        lidar = bundle.lidar
        if lidar.width and lidar.data:
            self._out.put(("lidar", _decode_lidar(lidar), bundle.seq))

    def stop(self):
        self._stop.set()


def _decode_camera(frame):
    if int(getattr(frame, "encoding", p.ENC_BGRA8)) == p.ENC_JPEG:
        raw = np.frombuffer(frame.data, dtype=np.uint8)
        try:
            import cv2

            image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if image is not None:
                return image[:, :, ::-1]
        except ImportError:
            pass
        from PIL import Image
        import io

        return np.array(Image.open(io.BytesIO(frame.data)).convert("RGB"))
    return np.frombuffer(frame.data, dtype=np.uint8).reshape(
        frame.height, frame.width, 4
    )[:, :, [2, 1, 0]]


def _decode_lidar(frame):
    angles = np.linspace(-float(frame.fov or np.pi) / 2.0, float(frame.fov or np.pi) / 2.0, frame.width)
    ranges = np.frombuffer(frame.data, dtype=np.float32).astype(np.float64)
    ranges[~np.isfinite(ranges)] = np.nan
    return angles, ranges


class MonitoringApp:
    def __init__(self, args):
        self._args = args
        self._queues = queue.Queue()
        self._poller = SignalPoller(args.broker, self._queues, rate_hz=args.rate)
        self._stream = RawStreamClient(args.gateway, self._queues)

        self._root = tk.Tk()
        self._root.title("SDV Monitoring System")
        self._root.configure(bg=BG_COLOR)
        self._root.geometry("980x640")

        heading_font = tkfont.Font(size=13, weight="bold")
        row_font = tkfont.nametofont("TkDefaultFont").copy()
        row_font.configure(size=11, family="Menlo")

        self._value_labels = {}
        self._last_values = {}
        notebook = ttk.Notebook(self._root)
        notebook.pack(fill="both", expand=True, padx=10, pady=10)

        style = ttk.Style()
        style.theme_use("default")
        style.configure("TNotebook", background=BG_COLOR)
        style.configure("TNotebook.Tab", padding=(14, 8))
        style.configure("TFrame", background=BG_COLOR)

        for source in TABS:
            frame = ttk.Frame(notebook, padding=14)
            notebook.add(frame, text=TITLES[source])
            title = tk.Label(
                frame, text=TITLES[source].upper(), bg=BG_COLOR, fg=ACCENT,
                font=heading_font, anchor="w",
            )
            title.pack(fill="x", pady=(0, 10))
            if source == "adas":
                self._build_adas_views(frame)
                continue
            for _field, path, _kind in VSS_SIGNALS.get(source, ()):
                row = tk.Frame(frame, bg=BG_COLOR)
                label = tk.Label(
                    row, text=path, bg=BG_COLOR, fg=FG_COLOR, font=row_font,
                    anchor="w",
                )
                value = tk.Label(
                    row, text="n/a", bg=BG_COLOR, fg=FG_COLOR, font=row_font,
                    anchor="e", width=22,
                )
                label.pack(side="left", fill="both", expand=True)
                value.pack(side="right")
                row.pack(fill="x", pady=2)
                self._value_labels[path] = value

        self._status = tk.Label(
            self._root, text="connecting ...", bg="#0b0d13", fg="#9aa0aa",
            anchor="w", font=row_font, padx=10,
        )
        self._status.pack(fill="x", side="bottom")

        self._poller.start()
        self._stream.start()
        self._root.protocol("WM_DELETE_WINDOW", self._on_close)
        self._root.after(100, self._drain)

    def _build_adas_views(self, frame):
        list_frame = tk.Frame(frame, bg=BG_COLOR)
        list_frame.pack(side="top", fill="x")
        for _field, path, _kind in VSS_SIGNALS.get("adas", ()):
            row = tk.Frame(list_frame, bg=BG_COLOR)
            label = tk.Label(row, text=path, bg=BG_COLOR, fg=FG_COLOR,
                             anchor="w")
            value = tk.Label(row, text="n/a", bg=BG_COLOR, fg=FG_COLOR,
                             anchor="e", width=22)
            label.pack(side="left", fill="both", expand=True)
            value.pack(side="right")
            row.pack(fill="x", pady=1)
            self._value_labels[path] = value

        self._camera_artist = None
        self._camera_title = None
        self._adas_text = None
        self._adas_text = None
        camera_label_text = "Front camera — waiting for gateway stream"
        fig = Figure(figsize=(12, 7), constrained_layout=True)
        fig.patch.set_facecolor(BG_COLOR)
        gs = fig.add_gridspec(2, 2, height_ratios=(3, 4))
        self._ax_cam = fig.add_subplot(gs[0, :])
        self._ax_lidar = fig.add_subplot(gs[1, 0])
        self._ax_radar = fig.add_subplot(gs[1, 1])

        self._ax_cam.set_title(camera_label_text, color=FG_COLOR)
        self._ax_cam.axis("off")

        ax = self._ax_lidar
        ax.set_title("LiDAR (top view)", color=FG_COLOR)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.3)
        (self._lidar_line,) = ax.plot([], [], ".", ms=3, color="tab:red")
        ax.plot([0], [0], marker=">", color="tab:blue", ms=9, linestyle="None")
        self._lidar_rings = [
            MplCircle((0, 0), radius, fill=False, ls="--", lw=0.8, color="0.6")
            for radius in (10.0, 20.0, 30.0)
        ]
        for ring in self._lidar_rings:
            ax.add_patch(ring)
        ax.set_xlim(-30, 30)
        ax.set_ylim(-30, 30)

        ax = self._ax_radar
        ax.set_title("ADAS status", color=FG_COLOR)
        ax.axis("off")
        self._adas_text = ax.text(
            0.02, 0.98, "waiting ...", transform=ax.transAxes, va="top",
            ha="left", fontsize=10, color=FG_COLOR, family="monospace",
        )

        style_axes = (self._ax_lidar,)
        for axis in style_axes:
            axis.set_title(axis.get_title(), color=FG_COLOR)
            axis.tick_params(colors=FG_COLOR)
            for spine in axis.spines.values():
                spine.set_color("#444a55")

        canvas = FigureCanvasTkAgg(fig, master=frame)
        canvas.draw()
        canvas.get_tk_widget().pack(side="top", fill="both", expand=True)
        self._fig_canvas = canvas

    def _drain(self):
        while True:
            try:
                kind, payload, *extra = self._queues.get_nowait()
            except queue.Empty:
                break
            if kind == "values":
                self._update_values(payload)
            elif kind == "broker_error":
                self._set_status(f"broker {payload}")
            elif kind == "stream_error":
                self._set_status(f"gateway stream {payload}")
            elif kind == "camera":
                self._update_camera(payload, extra[0])
            elif kind == "lidar":
                self._draw_lidar(payload)
        self._root.after(60, self._drain)

    def _update_values(self, values):
        for path, value in values.items():
            label = self._value_labels.get(path)
            if label is None or value == self._last_values.get(path):
                continue
            self._last_values[path] = value
            text = "n/a" if value is None else str(value)
            color = FG_COLOR
            if isinstance(value, bool):
                text = "ON" if value else "OFF"
                color = OK if value else "#9aa0aa"
            label.config(text=text, fg=color)

        if self._adas_text is not None:
            lines = []
            for _field, path, _kind in VSS_SIGNALS.get("adas", ()):
                raw = self._last_values.get(path)
                if isinstance(raw, bool):
                    raw = "ON" if raw else "OFF"
                lines.append(
                    f"{path.rsplit('.', 1)[-1].replace('_', ' '):<18}"
                    f"{'n/a' if raw is None else raw}"
                )
            self._adas_text.set_text("\n".join(lines))
            self._fig_canvas.draw_idle()

    def _update_camera(self, image, seq):
        if self._camera_artist is None:
            self._camera_artist = self._ax_cam.imshow(
                image, interpolation="bilinear", aspect="auto"
            )
        else:
            self._camera_artist.set_data(image)
            self._camera_artist.set_clim(vmin=0, vmax=255)
        self._ax_cam.set_title(
            f"Front camera {image.shape[1]}x{image.shape[0]}  seq={seq}",
            color=FG_COLOR,
        )
        self._ax_cam.axis("off")
        self._fig_canvas.draw_idle()

    def _draw_lidar(self, decoded):
        angles, ranges = decoded
        finite = ranges[np.isfinite(ranges)]
        limit = 10.0
        if finite.size:
            limit = max(limit, float(np.percentile(finite, 99)) * 1.1)
        self._lidar_line.set_data(
            ranges * np.cos(angles), ranges * np.sin(angles)
        )
        self._ax_lidar.set_xlim(-limit, limit)
        self._ax_lidar.set_ylim(-limit, limit)
        for index, ring in enumerate(self._lidar_rings):
            ring.set_radius(limit * (index + 1) / len(self._lidar_rings))
        self._fig_canvas.draw_idle()

    def _set_status(self, message):
        stamp = time.strftime("%H:%M:%S")
        self._status.config(text=f"{stamp} {message}")

    def _on_close(self):
        self._poller.stop()
        self._stream.stop()
        self._root.destroy()


def main():
    parser = argparse.ArgumentParser(description="SDV monitoring GUI")
    parser.add_argument("--broker", default="127.0.0.1:55555")
    parser.add_argument("--gateway", default="127.0.0.1:50051")
    parser.add_argument("--rate", type=float, default=5.0, help="poll rate Hz")
    args = parser.parse_args()
    app = MonitoringApp(args)
    app._root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
