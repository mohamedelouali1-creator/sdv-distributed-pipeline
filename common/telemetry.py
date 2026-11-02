#!/usr/bin/env python3
"""Asynchronous telemetry publisher shared by all ECUs and the DM.

Telemetry is scalar-only and never on the control path. If the gateway is slow
or unavailable, only the oldest pending sample is dropped.
"""

import queue
import sys
import threading
import time

import grpc

import sdv_pb2_grpc


class TelemetryPublisher(threading.Thread):
    def __init__(self, target, name, maxsize=2):
        super().__init__(name=f"{name}-telemetry", daemon=True)
        self._target = target
        self._name = name
        self._queue = queue.Queue(maxsize=maxsize)
        self._stub = sdv_pb2_grpc.TelemetryIngestStub(grpc.insecure_channel(target))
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
                self._stub.Publish(frame, timeout=0.2)
                self.sent += 1
            except grpc.RpcError as exc:
                self.failed += 1
                now = time.monotonic()
                if now - self._last_error >= 1.0:
                    self._last_error = now
                    print(
                        f"[{self._name}-TELEMETRY] gateway {self._target} "
                        f"failed: {exc.code().name}",
                        file=sys.stderr,
                        flush=True,
                    )
