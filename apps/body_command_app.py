#!/usr/bin/env python3
"""Body command client app (App client -> HCP).

Tkinter client that sends body actuation requests to the HCP KUKSA val.v2
endpoint (`Actuate`). This completes the control pipeline:

    App client -> HCP -> ECU4 -> sdv_vehicle.c -> Webots

Exposed signals: dipped beam, front anti-fog lights, hazard flashers,
left/right indicators, front wiper mode, the four doors, the four windows
and the rear trunk/tailgate (rear dumper).

Usage:
    python3 apps/body_command_app.py                      # GUI (default)
    python3 apps/body_command_app.py --hcp 127.0.0.1:50052
    python3 apps/body_command_app.py --test               # headless self-test
"""
import argparse
import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "gen"))

import grpc
from kuksa.val.v2 import val_pb2, val_pb2_grpc

# VSS paths expected by hcp/hcp_orchestre.py (BodyCommandOrchestrator).
P_DIPPED = "Vehicle.Body.Lights.Dipped.IsOn"
P_ANTIFOG = "Vehicle.Body.Lights.AntiFog.IsOn"
P_HAZARD = "Vehicle.Body.Lights.Hazard.IsSignalling"
P_LEFT = "Vehicle.Body.Lights.DirectionIndicator.Left.IsSignalling"
P_RIGHT = "Vehicle.Body.Lights.DirectionIndicator.Right.IsSignalling"
P_WIPER = "Vehicle.Body.Windshield.Wiping.Sweep.Type"
P_DUMPER = "Vehicle.Body.Trunk.Rear.IsOpen"

DOOR_NAMES = ("fl", "fr", "rl", "rr")
DOOR_PATHS = {
    "fl": "Vehicle.Cabin.Door.Row1.DriverSide",
    "fr": "Vehicle.Cabin.Door.Row1.PassengerSide",
    "rl": "Vehicle.Cabin.Door.Row2.DriverSide",
    "rr": "Vehicle.Cabin.Door.Row2.PassengerSide",
}
P_DOOR = {name: f"{path}.IsOpen" for name, path in DOOR_PATHS.items()}
P_WINDOW = {name: f"{path}.Window.Position" for name, path in DOOR_PATHS.items()}
DOOR_LABELS = {
    "fl": "Avant gauche",
    "fr": "Avant droit",
    "rl": "Arriere gauche",
    "rr": "Arriere droit",
}

WIPER_MODES = {0: "OFF", 1: "SLOW", 2: "MEDIUM", 3: "FAST"}
WINDOW_POSITIONS = ("0", "25", "50", "75", "100")


class BodyClient:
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

    def set_dipped(self, on):
        self.actuate(P_DIPPED, bool=on)

    def set_antifog(self, on):
        self.actuate(P_ANTIFOG, bool=on)

    def set_hazard(self, on):
        self.actuate(P_HAZARD, bool=on)

    def set_left(self, on):
        self.actuate(P_LEFT, bool=on)

    def set_right(self, on):
        self.actuate(P_RIGHT, bool=on)

    def set_wiper(self, mode):
        self.actuate(P_WIPER, uint32=int(mode))

    def set_door(self, name, on):
        self.actuate(P_DOOR[name], bool=on)

    def set_window(self, name, position):
        self.actuate(P_WINDOW[name], uint32=max(0, min(100, int(position))))

    def set_rear_dumper(self, on):
        self.actuate(P_DUMPER, bool=on)

    def set_indicator(self, side):
        if side == "left":
            self.set_left(True)
        elif side == "right":
            self.set_right(True)
        else:
            self.set_left(False)
            self.set_right(False)

    def all_off(self):
        self.set_dipped(False)
        self.set_antifog(False)
        self.set_hazard(False)
        self.set_indicator("off")
        self.set_wiper(0)
        for name in DOOR_NAMES:
            self.set_door(name, False)
            self.set_window(name, 0)
        self.set_rear_dumper(False)


def run_test(client, pause=0.4):
    print(f"[body-app] HCP: {client.server_info()}")
    steps = [
        ("dipped ON", lambda: client.set_dipped(True)),
        ("antifog ON", lambda: client.set_antifog(True)),
        ("hazard ON", lambda: client.set_hazard(True)),
        ("indicator LEFT", lambda: client.set_indicator("left")),
        ("wiper SLOW", lambda: client.set_wiper(1)),
        ("indicator RIGHT", lambda: client.set_indicator("right")),
        ("wiper FAST", lambda: client.set_wiper(3)),
        ("door FL open", lambda: client.set_door("fl", True)),
        ("window FL fully open", lambda: client.set_window("fl", 100)),
        ("rear dumper open", lambda: client.set_rear_dumper(True)),
        ("all OFF", client.all_off),
    ]
    for desc, fn in steps:
        fn()
        print(f"[body-app] sent: {desc}")
        time.sleep(pause)
    print("[body-app] self-test done")


def run_gui(client):
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("SDV Body Control - App client -> HCP")
    root.minsize(360, 720)

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass

    status = tk.StringVar(value="Pret.")
    side = tk.StringVar(value="off")
    wiper = tk.IntVar(value=0)
    dipped = tk.BooleanVar(value=False)
    antifog = tk.BooleanVar(value=False)
    hazard = tk.BooleanVar(value=False)
    doors = {name: tk.BooleanVar(value=False) for name in DOOR_NAMES}
    windows = {name: tk.StringVar(value="0") for name in DOOR_NAMES}
    dumper = tk.BooleanVar(value=False)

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
    ttk.Label(header, text="Commande body", font=("TkDefaultFont", 13, "bold")).pack(
        anchor="w"
    )
    ttk.Label(header, text=f"HCP: {client.target}", foreground="#666").pack(anchor="w")

    lights = ttk.LabelFrame(root, text="Feux", padding=10)
    lights.pack(fill="x", padx=12, pady=6)
    ttk.Checkbutton(
        lights,
        text="Feux de croisement (dipped)",
        variable=dipped,
        command=lambda: send("dipped", lambda: client.set_dipped(dipped.get())),
    ).pack(anchor="w")
    ttk.Checkbutton(
        lights,
        text="Feux anti-brouillard avant",
        variable=antifog,
        command=lambda: send("antifog", lambda: client.set_antifog(antifog.get())),
    ).pack(anchor="w")
    ttk.Checkbutton(
        lights,
        text="Feux de detresse (hazard)",
        variable=hazard,
        command=lambda: send("hazard", lambda: client.set_hazard(hazard.get())),
    ).pack(anchor="w")

    indicators = ttk.LabelFrame(root, text="Clignotants", padding=10)
    indicators.pack(fill="x", padx=12, pady=6)
    for value, text in (("off", "Off"), ("left", "Gauche"), ("right", "Droite")):
        ttk.Radiobutton(
            indicators,
            text=text,
            value=value,
            variable=side,
            command=lambda v=value: send(
                f"clignotant {v}", lambda: client.set_indicator(v)
            ),
        ).pack(anchor="w")

    wipers = ttk.LabelFrame(root, text="Essuie-glaces", padding=10)
    wipers.pack(fill="x", padx=12, pady=6)
    for value in (0, 1, 2, 3):
        ttk.Radiobutton(
            wipers,
            text=WIPER_MODES[value],
            value=value,
            variable=wiper,
            command=lambda v=value: send(
                f"essuie-glace {WIPER_MODES[v]}", lambda: client.set_wiper(v)
            ),
        ).pack(anchor="w")

    door_frame = ttk.LabelFrame(root, text="Portes", padding=10)
    door_frame.pack(fill="x", padx=12, pady=6)
    for name in DOOR_NAMES:
        ttk.Checkbutton(
            door_frame,
            text=DOOR_LABELS[name],
            variable=doors[name],
            command=lambda n=name: send(
                f"porte {n}", lambda: client.set_door(n, doors[n].get())
            ),
        ).pack(anchor="w")

    window_frame = ttk.LabelFrame(root, text="Fenetres (% ouvert)", padding=10)
    window_frame.pack(fill="x", padx=12, pady=6)
    for name in DOOR_NAMES:
        row = ttk.Frame(window_frame)
        row.pack(fill="x")
        ttk.Label(row, text=DOOR_LABELS[name], width=18).pack(side="left")
        combo = ttk.Combobox(
            row,
            textvariable=windows[name],
            values=WINDOW_POSITIONS,
            state="readonly",
            width=6,
        )
        combo.pack(side="left")
        combo.bind(
            "<<ComboboxSelected>>",
            lambda _evt, n=name: send(
                f"fenetre {n} {windows[n].get()}%",
                lambda: client.set_window(n, int(windows[n].get())),
            ),
        )

    dumper_frame = ttk.LabelFrame(root, text="Hayon / coffre", padding=10)
    dumper_frame.pack(fill="x", padx=12, pady=6)
    ttk.Checkbutton(
        dumper_frame,
        text="Ouvrir le hayon (rear dumper)",
        variable=dumper,
        command=lambda: send(
            "hayon", lambda: client.set_rear_dumper(dumper.get())
        ),
    ).pack(anchor="w")

    actions = ttk.Frame(root, padding=(12, 4, 12, 10))
    actions.pack(fill="x")

    def turn_off():
        dipped.set(False)
        antifog.set(False)
        hazard.set(False)
        side.set("off")
        wiper.set(0)
        for name in DOOR_NAMES:
            doors[name].set(False)
            windows[name].set("0")
        dumper.set(False)
        send("tout eteindre", client.all_off)

    ttk.Button(actions, text="Tout eteindre", command=turn_off).pack(anchor="w")

    bar = ttk.Frame(root, padding=(12, 0, 12, 10))
    bar.pack(fill="x", side="bottom")
    ttk.Separator(bar).pack(fill="x", pady=(0, 6))
    ttk.Label(bar, textvariable=status, foreground="#1b5e20").pack(anchor="w")

    try:
        status.set(f"Connecte: {client.server_info()}")
    except grpc.RpcError as exc:
        status.set(f"HCP injoignable ({exc.code().name}) - les commandes echoueront")

    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="SDV body command app (App -> HCP)")
    parser.add_argument("--hcp", default="127.0.0.1:50052", help="HCP gRPC address")
    parser.add_argument("--timeout", type=float, default=1.0, help="gRPC timeout (s)")
    parser.add_argument(
        "--test",
        action="store_true",
        help="headless self-test: send a command sequence then exit",
    )
    args = parser.parse_args()

    client = BodyClient(args.hcp, timeout=args.timeout)
    try:
        if args.test:
            run_test(client)
            return 0
        run_gui(client)
        return 0
    except grpc.RpcError as exc:
        print(f"[body-app] gRPC error: {exc.code().name}: {exc.details()}", file=sys.stderr)
        return 1
    finally:
        client.close()


if __name__ == "__main__":
    sys.exit(main())
