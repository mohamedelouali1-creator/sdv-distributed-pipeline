#!/usr/bin/env python3
"""Drive client app (App client -> HCP).

Tkinter client that sends manual driving requests to the HCP KUKSA val.v2
endpoint (`Actuate`). This completes the manual driving pipeline:

    Drive app -> HCP -> ECU1 -> sdv_vehicle.c -> Webots

The `Vehicle.DriveMode` signal selects the controller pipeline dynamically:
    0 = AUTO   : pipeline actuel (HCP -> ECU1 -> Webots, lockstep, SdvCommand)
    1 = MANUAL : commandes manuelles (throttle/brake/gear/steer, watchdog)

Exposed signals:
    Vehicle.DriveMode                             uint32 (0=AUTO, 1=MANUAL)
    Vehicle.Chassis.Accelerator.PedalPosition     uint32 percent (0..100)
    Vehicle.Chassis.Brake.PedalPosition           uint32 percent (0..100)
    Vehicle.Chassis.SteeringWheel.Angle           float   degrees (+/-180)
    Vehicle.Powertrain.Transmission.SelectedGear  int32   -1=R, 0=N, 1..=forward

The GUI streams the full state to the HCP at a fixed rate (~12 Hz), like a
joystick radio, so the vehicle keeps the last command without having to
re-send it manually. If the app dies, ECU1 and the controller watchdog stop
sending/applying commands and the vehicle brakes (fail-safe).

Usage:
    python3 apps/drive_app.py                      # GUI (default)
    python3 apps/drive_app.py --hcp 127.0.0.1:50052
    python3 apps/drive_app.py --test               # headless self-test
"""
import argparse
import os
import sys
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "gen"))

import grpc
from kuksa.val.v2 import val_pb2, val_pb2_grpc

# VSS paths expected by hcp/hcp_orchestre.py (DriveOrchestrator).
P_MODE = "Vehicle.DriveMode"
P_THROTTLE = "Vehicle.Chassis.Accelerator.PedalPosition"
P_BRAKE = "Vehicle.Chassis.Brake.PedalPosition"
P_STEER = "Vehicle.Chassis.SteeringWheel.Angle"
P_GEAR = "Vehicle.Powertrain.Transmission.SelectedGear"

MODES = {0: "AUTO", 1: "MANUAL"}
GEARS = ["-1 (R)", "0 (N)", "1", "2", "3", "4", "5", "6"]


class DriveClient:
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


def run_test(client, pause=0.4):
    print(f"[drive-app] HCP: {client.server_info()}")
    steps = [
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
        print(f"[drive-app] sent: {desc}")
        time.sleep(pause)
    print("[drive-app] self-test done")


def run_gui(client):
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("SDV Drive - App client -> HCP")
    root.minsize(420, 640)

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass

    status = tk.StringVar(value="Pret.")
    mode = tk.IntVar(value=0)
    gear = tk.StringVar(value="0 (N)")

    # Shared GUI state, streamed to the HCP at a fixed rate by a thread.
    state = {"mode": 0, "throttle": 0.0, "brake": 100.0, "steer": 0.0, "gear": 0}
    state_lock = threading.Lock()

    def set_state(**kwargs):
        with state_lock:
            state.update(kwargs)

    def snapshot():
        with state_lock:
            return dict(state)

    def send(label, fn):
        try:
            fn()
            status.set(f"{time.strftime('%H:%M:%S')}  OK  {label}")
        except grpc.RpcError as exc:
            status.set(
                f"{time.strftime('%H:%M:%S')}  ERREUR  {exc.code().name}: {exc.details()}"
            )
        except Exception as exc:  # noqa: BLE001
            status.set(f"{time.strftime('%H:%M:%S')}  ERREUR  {exc}")

    header = ttk.Frame(root, padding=(12, 10, 12, 4))
    header.pack(fill="x")
    ttk.Label(header, text="Conduite manuelle", font=("TkDefaultFont", 13, "bold")).pack(
        anchor="w"
    )
    ttk.Label(header, text=f"HCP: {client.target}", foreground="#666").pack(anchor="w")

    mode_frame = ttk.LabelFrame(root, text="Mode", padding=10)
    mode_frame.pack(fill="x", padx=12, pady=6)
    for value, text in ((0, "AUTO (pipeline actuel)"), (1, "MANUAL (app Drive)")):
        ttk.Radiobutton(
            mode_frame,
            text=text,
            value=value,
            variable=mode,
            command=lambda v=value: (
                set_state(mode=v),
                send(f"mode {MODES[v]}", lambda: client.set_mode(v)),
            ),
        ).pack(anchor="w")

    steer_frame = ttk.LabelFrame(root, text="Direction (deg, + = droite)", padding=10)
    steer_frame.pack(fill="x", padx=12, pady=6)
    steer_var = tk.DoubleVar(value=0.0)
    steer_value = ttk.Label(steer_frame, text="0.0 deg")

    def on_steer_move(_value):
        angle = steer_var.get()
        set_state(steer=angle)
        steer_value.config(text=f"{angle:+.1f} deg")

    steer_scale = ttk.Scale(
        steer_frame, from_=-30.0, to=30.0, variable=steer_var, command=on_steer_move
    )
    steer_scale.pack(fill="x")
    steer_value.pack(anchor="e")

    def on_steer_release(_evt):
        angle = steer_var.get()
        send(f"direction {angle:+.1f} deg", lambda: client.set_steering(angle))

    steer_scale.bind("<ButtonRelease-1>", on_steer_release)
    ttk.Button(
        steer_frame,
        text="Centrer",
        command=lambda: (steer_var.set(0.0), set_state(steer=0.0),
                         steer_value.config(text="0.0 deg"),
                         send("direction centree", lambda: client.set_steering(0.0))),
    ).pack(anchor="e", pady=(4, 0))

    throttle_frame = ttk.LabelFrame(root, text="Accelerateur (%)", padding=10)
    throttle_frame.pack(fill="x", padx=12, pady=6)
    throttle_var = tk.DoubleVar(value=0.0)
    throttle_value = ttk.Label(throttle_frame, text="0 %")

    def on_throttle_move(_value):
        pct = throttle_var.get()
        set_state(throttle=pct)
        throttle_value.config(text=f"{pct:.0f} %")

    throttle_scale = ttk.Scale(
        throttle_frame, from_=0.0, to=100.0, variable=throttle_var,
        command=on_throttle_move,
    )
    throttle_scale.pack(fill="x")
    throttle_value.pack(anchor="e")

    def on_throttle_release(_evt):
        pct = throttle_var.get()
        send(f"accelerateur {pct:.0f}%", lambda: client.set_throttle(pct))

    throttle_scale.bind("<ButtonRelease-1>", on_throttle_release)

    brake_frame = ttk.LabelFrame(root, text="Frein (%)", padding=10)
    brake_frame.pack(fill="x", padx=12, pady=6)
    brake_var = tk.DoubleVar(value=100.0)
    brake_value = ttk.Label(brake_frame, text="100 %")

    def on_brake_move(_value):
        pct = brake_var.get()
        set_state(brake=pct)
        brake_value.config(text=f"{pct:.0f} %")

    brake_scale = ttk.Scale(
        brake_frame, from_=0.0, to=100.0, variable=brake_var, command=on_brake_move
    )
    brake_scale.pack(fill="x")
    brake_value.pack(anchor="e")

    def on_brake_release(_evt):
        pct = brake_var.get()
        send(f"frein {pct:.0f}%", lambda: client.set_brake(pct))

    brake_scale.bind("<ButtonRelease-1>", on_brake_release)

    gear_frame = ttk.LabelFrame(root, text="Boite de vitesses", padding=10)
    gear_frame.pack(fill="x", padx=12, pady=6)

    def on_gear(_evt=None):
        text = gear.get()
        value = int(text.split(" ", 1)[0])
        set_state(gear=value)
        send(f"vitesse {text}", lambda: client.set_gear(value))

    combo = ttk.Combobox(
        gear_frame, textvariable=gear, values=GEARS, state="readonly", width=8
    )
    combo.pack(anchor="w")
    combo.bind("<<ComboboxSelected>>", on_gear)

    actions = ttk.Frame(root, padding=(12, 4, 12, 10))
    actions.pack(fill="x")

    def relacher():
        throttle_var.set(0.0)
        brake_var.set(0.0)
        steer_var.set(0.0)
        throttle_value.config(text="0 %")
        brake_value.config(text="0 %")
        steer_value.config(text="0.0 deg")
        set_state(throttle=0.0, brake=0.0, steer=0.0)
        send("tout relacher", client.release_all)

    def frein_urgence():
        throttle_var.set(0.0)
        brake_var.set(100.0)
        throttle_value.config(text="0 %")
        brake_value.config(text="100 %")
        set_state(throttle=0.0, brake=100.0)
        send("frein a fond", client.emergency_brake)

    ttk.Button(actions, text="Relacher tout", command=relacher).pack(side="left")
    ttk.Button(actions, text="FREIN A FOND", command=frein_urgence).pack(
        side="left", padx=(8, 0)
    )

    bar = ttk.Frame(root, padding=(12, 0, 12, 10))
    bar.pack(fill="x", side="bottom")
    ttk.Separator(bar).pack(fill="x", pady=(0, 6))
    ttk.Label(bar, textvariable=status, foreground="#1b5e20").pack(anchor="w")

    try:
        status.set(f"Connecte: {client.server_info()}")
    except grpc.RpcError as exc:
        status.set(f"HCP injoignable ({exc.code().name}) - les commandes echoueront")

    # Stream the full state at ~12 Hz so the vehicle holds the last command
    # without re-sending it. If the app dies, ECU1/controller watchdog cuts
    # the commands and the vehicle brakes (fail-safe).
    stop_stream = threading.Event()

    def _stream_loop():
        failures = 0
        while not stop_stream.is_set():
            snap = snapshot()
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
                    print(
                        f"[drive-app] HCP injoignable (stream x{failures}) - "
                        "verifie hcp_orchestre.py",
                        file=sys.stderr,
                        flush=True,
                    )
            stop_stream.wait(1.0 / 12.0)

    threading.Thread(
        target=_stream_loop, name="drive-stream", daemon=True
    ).start()

    def on_close():
        stop_stream.set()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="SDV drive app (App -> HCP)")
    parser.add_argument("--hcp", default="127.0.0.1:50052", help="HCP gRPC address")
    parser.add_argument("--timeout", type=float, default=1.0, help="gRPC timeout (s)")
    parser.add_argument(
        "--test",
        action="store_true",
        help="headless self-test: send a manual command sequence then exit",
    )
    args = parser.parse_args()

    client = DriveClient(args.hcp, timeout=args.timeout)
    try:
        if args.test:
            run_test(client)
            return 0
        run_gui(client)
        return 0
    except grpc.RpcError as exc:
        print(f"[drive-app] gRPC error: {exc.code().name}: {exc.details()}", file=sys.stderr)
        return 1
    finally:
        client.close()


if __name__ == "__main__":
    sys.exit(main())
