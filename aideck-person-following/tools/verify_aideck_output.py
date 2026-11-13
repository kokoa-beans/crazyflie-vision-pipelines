"""Compare a GAP8 console transcript with the input and expected 14 outputs."""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path


INPUT = re.compile(r"PF_INPUT count=(\d+) fnv1a32=([0-9a-fA-F]{8})")
BEGIN = re.compile(r"PF_TENSOR_BEGIN count=(\d+)")
VALUE = re.compile(r"PF_TENSOR index=(\d+) value=(-?\d+)")
END = re.compile(r"PF_TENSOR_END")


def parse(path: Path) -> tuple[int, str, list[int]]:
    input_count = None
    input_hash = None
    tensor: dict[int, int] | None = None
    completed: list[int] | None = None
    completed_input = None
    tensor_input = None
    for line in path.read_text(errors="replace").splitlines():
        if "PF_ERROR" in line or re.search(r"PF_STATUS .*error=[1-9]\d*", line):
            raise ValueError(f"{path}: device reported an error: {line}")
        if match := INPUT.search(line):
            input_count, input_hash = int(match[1]), match[2].lower()
        if match := BEGIN.search(line):
            if int(match[1]) != 14:
                raise ValueError(f"{path}: expected 14 outputs, got {match[1]}")
            tensor = {} if input_count is not None and input_hash is not None else None
            tensor_input = (input_count, input_hash)
        if match := VALUE.search(line):
            if tensor is None:
                # A buffered console may begin partway through an older report.
                continue
            index = int(match[1])
            if index not in range(14) or index in tensor:
                raise ValueError(f"{path}: invalid or duplicate tensor index {index}")
            tensor[index] = int(match[2])
        if END.search(line):
            if tensor is None or len(tensor) != 14:
                tensor = None
                continue
            values = [tensor[i] for i in range(14)]
            if completed is not None and (values != completed or tensor_input != completed_input):
                raise ValueError(f"{path}: inconsistent complete reports")
            completed, completed_input = values, tensor_input
            tensor = None
    if completed_input is None or completed is None:
        raise ValueError(f"{path}: missing input or complete tensor markers")
    return completed_input[0], completed_input[1], completed


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--build", type=Path, required=True,
                        help="build.json accompanying the exact flashed image")
    parser.add_argument("--reference-log", type=Path,
                        help="GVSOC transcript for the same staged input")
    args = parser.parse_args()
    report = json.loads(args.build.read_text())
    try:
        count, hash32, actual = parse(args.log)
    except ValueError as error:
        raise SystemExit(f"FAIL: {error}") from error
    if count != report["input_bytes"] or hash32 != report["input_fnv1a32"]:
        raise SystemExit("FAIL: board input count/hash differs from build manifest")
    expected = report["expected_golden_tensor"]
    if args.reference_log is not None:
        ref_count, ref_hash, expected = parse(args.reference_log)
        if (ref_count, ref_hash) != (count, hash32):
            raise SystemExit("FAIL: reference log used different input bytes")
    if expected is None:
        raise SystemExit("FAIL: non-golden input requires --reference-log")
    if actual != expected:
        raise SystemExit(f"FAIL: tensor differs\nexpected {expected}\nactual   {actual}")
    print(f"PASS: {count} input bytes, hash {hash32}, exact 14-value tensor")


if __name__ == "__main__":
    main()
