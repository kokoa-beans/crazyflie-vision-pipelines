"""Receive CrazySim FPV frames and stage them for plain_follow."""

from __future__ import annotations

import argparse
import socket
import struct
import time
from pathlib import Path

from PIL import Image


def stage_grayscale_frame(pixels: bytes, width: int, height: int) -> bytes:
    if width <= 0 or height <= 0 or len(pixels) != width * height:
        raise ValueError("invalid CrazySim grayscale frame")
    image = Image.frombytes("L", (width, height), pixels)
    side = min(width, height)
    left = (width - side) // 2
    top = (height - side) // 2
    image = image.crop((left, top, left + side, top + side))
    return image.resize((128, 128), Image.Resampling.BILINEAR).tobytes()


def receive_frame(port: int = 5200, timeout: float = 30.0) -> tuple[bytes, int, int]:
    """Read one complete UDP frame; reject partial or inconsistent chunks."""
    end = time.monotonic() + timeout
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", port))
        sock.settimeout(min(timeout, 1.0))
        chunks: dict[int, bytes] = {}
        total = width = height = 0
        while time.monotonic() < end:
            try:
                packet, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            if len(packet) < 8:
                continue
            seq, new_total, new_width, new_height = struct.unpack("<HHHH", packet[:8])
            if seq == 0:
                chunks = {}
                total, width, height = new_total, new_width, new_height
            if not (1 <= total <= 16 and seq < total and
                    new_total == total and new_width == width and new_height == height):
                continue
            chunks[seq] = packet[8:]
            if len(chunks) == total:
                frame = b"".join(chunks[index] for index in range(total))
                if len(frame) == width * height:
                    return frame, width, height
                chunks = {}
    raise TimeoutError(f"no complete CrazySim camera frame on UDP {port}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=5200)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--frame-png", type=Path, required=True)
    parser.add_argument("--input-raw", type=Path, required=True)
    args = parser.parse_args()
    frame, width, height = receive_frame(args.port, args.timeout)
    Image.frombytes("L", (width, height), frame).save(args.frame_png)
    staged = stage_grayscale_frame(frame, width, height)
    args.input_raw.write_bytes(staged)
    print(f"captured {width}x{height}; staged {len(staged)} bytes")


if __name__ == "__main__":
    main()
