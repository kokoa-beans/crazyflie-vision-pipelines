"""Receive stationary AI Deck images/results; log proposals without flight APIs."""
from __future__ import annotations
import argparse
import hashlib
import json
import socket
import struct
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

from PIL import Image
if __package__:
    from .crazysim_frame import stage_grayscale_frame
    from .follow_policy import decode, command_for_detection
else:
    from crazysim_frame import stage_grayscale_frame
    from follow_policy import decode, command_for_detection

HEADER = struct.Struct("<8I")
MAGIC = 0x31564650
SIZES = {1: 324 * 244, 2: 128 * 128, 3: 14 * 4}


def fnv1a32(data: bytes) -> int:
    value = 2166136261
    for byte in data:
        value = ((value ^ byte) * 16777619) & 0xffffffff
    return value


class Receiver:
    def __init__(self, sock, deadline, on_record=None):
        self.sock, self.deadline = sock, deadline
        self.on_record = on_record
        self.current_record = None
        self.bytes_received = self.packets_received = 0
        self.last_byte_received_s = self.last_packet_received_s = None
        self.read_progress = None

    def diagnostics(self, now_s):
        return {"bytes_received": self.bytes_received,
                "packets_received": self.packets_received,
                "last_byte_age_s": None if self.last_byte_received_s is None else now_s-self.last_byte_received_s,
                "last_packet_age_s": None if self.last_packet_received_s is None else now_s-self.last_packet_received_s,
                "current_read": None if self.read_progress is None else dict(self.read_progress),
                "current_record": None if self.current_record is None else dict(self.current_record)}

    def exact(self, count):
        data = bytearray()
        self.read_progress = {"expected_bytes": count, "received_bytes": 0}
        while len(data) < count:
            if time.monotonic() > self.deadline:
                raise TimeoutError("stationary capture deadline exceeded")
            try:
                fragment = self.sock.recv(count - len(data))
            except socket.timeout:
                continue
            if not fragment:
                raise EOFError("AI Deck stream closed")
            data.extend(fragment)
            self.bytes_received += len(fragment)
            self.last_byte_received_s = time.monotonic()
            self.read_progress["received_bytes"] = len(data)
        return bytes(data)

    def packet(self):
        while True:
            length, route, function = struct.unpack("<HBB", self.exact(4))
            if not 2 <= length <= 1024:
                raise ValueError(f"invalid CPX length {length}")
            payload = self.exact(length - 2)
            self.packets_received += 1
            self.last_packet_received_s = time.monotonic()
            if (route & 7, (route >> 3) & 7, function & 63, function >> 6) == (3, 4, 5, 0):
                return payload

    def record(self):
        while True:
            payload = self.packet()
            if len(payload) != HEADER.size:
                continue
            fields = HEADER.unpack(payload)
            if fields[0] == MAGIC and fields[2] in SIZES and fields[3] == SIZES[fields[2]]:
                break
        _, frame, kind, size, expected, capture, preprocess, inference = fields
        self.current_record = {"frame_id": frame, "kind": kind, "expected_bytes": size,
                               "received_bytes": 0, "complete": False}
        data = bytearray()
        while len(data) < size:
            data.extend(self.packet())
            self.current_record["received_bytes"] = len(data)
        if len(data) != size or fnv1a32(data) != expected:
            raise ValueError("record payload size/hash mismatch")
        self.current_record["complete"] = True
        result = {"frame_id": frame, "kind": kind, "fnv1a32": f"{expected:08x}",
                "host_record_received_s": time.monotonic(),
                "capture_us": capture, "preprocess_us": preprocess,
                "inference_us": inference, "data": bytes(data)}
        if self.on_record is not None:
            self.on_record(result)
        return result


def collect_frame(receiver):
    records = {}
    while True:
        record = receiver.record()
        kind = record["kind"]
        if kind == 1:
            records = {1: record}
        elif records and record["frame_id"] == records[1]["frame_id"]:
            if kind in records:
                raise ValueError("duplicate record in camera frame")
            records[kind] = record
        if len(records) == 3:
            break
    raw, staged, result = (records[i] for i in (1, 2, 3))
    expected = stage_grayscale_frame(raw["data"], 324, 244)
    if staged["data"] != expected:
        raise ValueError("board preprocessing differs from Pillow reference")
    if raw["capture_us"] != result["capture_us"] or staged["preprocess_us"] != result["preprocess_us"]:
        raise ValueError("timing records do not match")
    return raw, staged, result


def save_frame(output, raw, staged, result, elapsed):
    frame_id = raw["frame_id"]
    tensor = list(struct.unpack("<14i", result["data"]))
    detection = decode(tensor)
    command = command_for_detection(detection)
    stem = f"{frame_id:06d}"
    for suffix, data in (("raw.bin", raw["data"]), ("input.bin", staged["data"])):
        (output / (stem + "." + suffix)).write_bytes(data)
    Image.frombytes("L", (324, 244), raw["data"]).save(output / (stem + ".raw.png"))
    Image.frombytes("L", (128, 128), staged["data"]).save(output / (stem + ".input.png"))
    event = {"frame_id": frame_id, "received_utc": datetime.now(timezone.utc).isoformat(),
             "proposed_only": True, "preprocessing_exact": True,
             "raw_sha256": hashlib.sha256(raw["data"]).hexdigest(),
             "input_sha256": hashlib.sha256(staged["data"]).hexdigest(),
             "input_fnv1a32": staged["fnv1a32"], "tensor": tensor,
             "detection": detection, "proposed_command": command,
             "capture_us": result["capture_us"], "preprocess_us": result["preprocess_us"],
             "inference_us": result["inference_us"], "host_receive_elapsed_s": elapsed,
             "raw_image": stem + ".raw.png", "input_image": stem + ".input.png"}
    (output / (stem + ".json")).write_text(json.dumps(event, indent=2) + "\n")
    return event


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--frames", type=int, default=10)
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--interface", default="wlp0s20f3")
    args = parser.parse_args()
    if args.frames <= 0 or args.seconds <= 0:
        parser.error("frames and seconds must be positive")
    if args.output.exists() and any(args.output.iterdir()):
        parser.error("choose a new or empty output directory")
    args.output.mkdir(parents=True, exist_ok=True)
    summary = {"proposed_only": True, "status": "started", "frames": 0}
    receiver = None
    try:
        route = json.loads(subprocess.check_output(
            ["ip", "-j", "-4", "route", "get", args.host], text=True))[0]
        if route.get("dev") != args.interface or route.get("gateway"):
            raise RuntimeError("AI Deck must be directly reachable on the selected Wi-Fi interface")
        summary["route"] = route
        with socket.create_connection((args.host, 5000), timeout=8,
                                      source_address=(route["prefsrc"], 0)) as sock:
            sock.settimeout(2)
            last_id = -1
            with (args.output / "events.jsonl").open("w") as events, \
                 (args.output / "records.jsonl").open("w") as records:
                def record_received(record):
                    item = {k: v for k, v in record.items() if k != "data"}
                    item["received_utc"] = datetime.now(timezone.utc).isoformat()
                    records.write(json.dumps(item) + "\n")
                    records.flush()
                    if record["kind"] in (1, 2):
                        suffix = "raw" if record["kind"] == 1 else "input"
                        shape = (324, 244) if record["kind"] == 1 else (128, 128)
                        stem = f'{record["frame_id"]:06d}.{suffix}'
                        (args.output / (stem + ".bin")).write_bytes(record["data"])
                        Image.frombytes("L", shape, record["data"]).save(args.output / (stem + ".png"))
                receiver = Receiver(sock, time.monotonic() + args.seconds, record_received)
                for _ in range(args.frames):
                    started = time.monotonic()
                    raw, staged, result = collect_frame(receiver)
                    if raw["frame_id"] <= last_id:
                        raise ValueError("non-increasing frame ID; possible board restart")
                    if last_id >= 0:
                        summary["skipped_frame_ids"] = summary.get("skipped_frame_ids", 0) + raw["frame_id"] - last_id - 1
                    last_id = raw["frame_id"]
                    event = save_frame(args.output, raw, staged, result, time.monotonic() - started)
                    events.write(json.dumps(event) + "\n")
                    events.flush()
                    summary["frames"] += 1
                    print(f'frame={last_id} proposed={event["proposed_command"]["reason"]} '
                          f'inference_ms={result["inference_us"] / 1000:.1f} preprocessing=exact', flush=True)
        summary["status"] = "passed"
    except Exception as error:
        summary.update(status="failed", error=f"{type(error).__name__}: {error}")
        if receiver is not None:
            summary["pending_record"] = receiver.current_record
        raise
    finally:
        (args.output / "capture.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    main()
