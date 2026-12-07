"""Continuously receive JPEGs into one replaceable slot. No decoding in worker."""
from __future__ import annotations

from dataclasses import dataclass
import json
import os
from select import PIPE_BUF
import threading
import time


def open_pose_pipe():
    # Linux packet mode preserves one frame per read, even with two readers
    # when the camera discards a superseded packet on overflow.
    return os.pipe2(os.O_DIRECT | os.O_NONBLOCK | os.O_CLOEXEC)


def publish_pose(writer, reader, row):
    """Publish one screened pose, replacing queued poses if the pipe fills."""
    payload = json.dumps(row, allow_nan=False, separators=(",", ":")).encode()
    if len(payload) > PIPE_BUF:
        raise ValueError("camera pose packet is too large")
    superseded = 0
    while True:
        try:
            os.write(writer, payload)
            return superseded
        except BlockingIOError:
            # The receiver may have drained the queue since send() failed.
            try:
                os.read(reader, PIPE_BUF)
            except BlockingIOError:
                continue
            superseded += 1


def take_latest_pose(reader):
    """Coalesce pending packets before feeding the estimator."""
    latest = None
    while True:
        try:
            packet = os.read(reader, PIPE_BUF)
        except BlockingIOError:
            return json.loads(latest) if latest is not None else None
        if not packet:
            raise RuntimeError("camera pose channel closed")
        latest = packet


@dataclass(frozen=True)
class ReceivedJPEG:
    index: int
    payload: bytes
    read_started_s: float
    received_s: float


class LatestJPEG:
    def __init__(self, reader, interrupt, clock=time.monotonic):
        self.reader, self.interrupt, self.clock = reader, interrupt, clock
        self.condition = threading.Condition()
        self.stopping = threading.Event()
        self.slot = None
        self.error = None
        self.received = self.taken = self.superseded = self.bytes = 0
        self.first_s = self.last_s = None
        self.gaps_ms = []
        self.thread = threading.Thread(target=self._run, name="iphone-jpeg-receiver", daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        try:
            while not self.stopping.is_set():
                started = self.clock()
                payload = self.reader.frame()
                received = self.clock()
                with self.condition:
                    if self.stopping.is_set():
                        break
                    if self.slot is not None:
                        self.superseded += 1
                    self.slot = ReceivedJPEG(self.received, payload, started, received)
                    self.received += 1
                    self.bytes += len(payload)
                    if self.first_s is None:
                        self.first_s = received
                    if self.last_s is not None:
                        self.gaps_ms.append((received-self.last_s)*1000)
                    self.last_s = received
                    self.condition.notify_all()
        except Exception as error:
            with self.condition:
                if not self.stopping.is_set():
                    self.error = error
                self.condition.notify_all()

    def take(self, timeout=.1):
        deadline = time.monotonic()+timeout
        with self.condition:
            while self.slot is None and self.error is None and not self.stopping.is_set():
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(remaining)
            # Fail closed even if a frame remains after a stream error.
            if self.error is not None:
                raise RuntimeError(f"JPEG receiver failed: {type(self.error).__name__}: {self.error}") from self.error
            if self.stopping.is_set():
                return None
            frame, self.slot = self.slot, None
            if frame is not None:
                self.taken += 1
            return frame

    def snapshot(self):
        with self.condition:
            span = (self.last_s-self.first_s) if self.first_s is not None and self.last_s is not None else 0
            return {"capture_received_frames": self.received, "capture_taken_frames": self.taken,
                    "capture_superseded_frames": self.superseded,
                    "capture_pending_frames": int(self.slot is not None),
                    "capture_payload_bytes": self.bytes,
                    "first_capture_received_s": self.first_s, "last_capture_received_s": self.last_s,
                    "capture_received_fps": (self.received-1)/span if span > 0 else None,
                    "capture_receive_gaps_ms": list(self.gaps_ms),
                    "capture_error": (f"{type(self.error).__name__}: {self.error}"
                                      if self.error is not None else None)}

    def stop(self):
        self.stopping.set()
        with self.condition:
            self.condition.notify_all()
        # Interrupt the socket before joining. Closing a buffered response while
        # its read holds an internal lock can deadlock the consumer.
        try:
            self.interrupt()
        finally:
            self.thread.join(timeout=6)
        if self.thread.is_alive():
            raise RuntimeError("JPEG receiver did not stop within its socket timeout")
