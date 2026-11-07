#!/usr/bin/env python3
"""Body command client app (App client -> HCP).

Tkinter client that sends body actuation requests to the HCP KUKSA val.v2
endpoint (`Actuate`). This completes the control pipeline:

    App client -> HCP -> ECU4 -> sdv_vehicle.c -> Webots

Only the body signals currently supported by the pipeline are exposed here:
dipped beam, front anti-fog lights, hazard flashers, left/right indicators
and the front wiper mode. Doors and windows are *not* part of the
`BodyCommand` protocol yet, so they are not proposed by this app.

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

WIPER_MODES = {0: "OFF", 1: "SLOW", 2: "MEDIUM", 3: "FAST"}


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
    root.minsize(360, 380)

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

    actions = ttk.Frame(root, padding=(12, 4, 12, 10))
    actions.pack(fill="x")

    def turn_off():
        dipped.set(False)
        antifog.set(False)
        hazard.set(False)
        side.set("off")
        wiper.set(0)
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
