#!/usr/bin/env python3
"""Reads all VSS-normalized values from KUKSA DataBroker.

Runs in a curses-like terminal refresh loop; unchanged values are not
reprinted, only the fields that change are updated.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "gen")))

import curses
import grpc

from kuksa.val.v2 import types_pb2, val_pb2, val_pb2_grpc

try:
    from gateway.abstraction_gateway import SOURCES, VSS_SIGNALS
except ImportError as exc:
    print("ERROR: could not import gateway VSS mapping:", exc)
    sys.exit(1)


SECTIONS = SOURCES


def _format_value(value):
    typed = value.WhichOneof("typed_value")
    if typed is None:
        return "n/a"
    return str(getattr(value, typed))


def fetch_values(stub):
    request = val_pb2.GetValuesRequest()
    for _source in SECTIONS:
        for _field, path, _kind in VSS_SIGNALS[_source]:
            request.signal_ids.add().path = path
    response = stub.GetValues(request, timeout=0.5)
    values = {}
    index = 0
    for source in SECTIONS:
        for _field, path, _kind in VSS_SIGNALS[source]:
            datapoint = response.data_points[index]
            values[path] = _format_value(datapoint.value)
            index += 1
    return values


def render(stdscr):
    stdscr.clear()
    y = 0
    positions = {}
    for source in SECTIONS:
        stdscr.addstr(y, 0, f"************ {source.capitalize()} ************")
        y += 1
        for _field, path, _kind in VSS_SIGNALS[source]:
            stdscr.addstr(y, 2, path)
            positions[path] = y
            y += 1
        y += 1
    stdscr.refresh()
    return positions, y


def main_loop(stdscr, stub, rate):
    last_values = {}
    positions, _ = render(stdscr)
    while True:
        try:
            values = fetch_values(stub)
        except grpc.RpcError as exc:
            stdscr.addstr(0, 0, f"broker error: {exc.code().name}")
            stdscr.refresh()
            curses.napms(max(1, int(rate * 1000)))
            continue
        for path, value in values.items():
            if path not in last_values or last_values[path] != value:
                last_values[path] = value
                stdscr.addstr(positions[path], 32, value.rjust(24))
        stdscr.refresh()
        curses.napms(max(1, int(rate * 1000)))


def run(args):
    stub = val_pb2_grpc.VALStub(grpc.insecure_channel(args.broker))
    return curses.wrapper(main_loop, stub, args.rate)


def main():
    parser = argparse.ArgumentParser(description="SDV VSS value reader")
    parser.add_argument("--broker", default="127.0.0.1:55555")
    parser.add_argument("--rate", type=float, default=1.0, help="refresh rate in Hz")
    args = parser.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
