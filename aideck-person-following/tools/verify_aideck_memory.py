"""Verify a complete memory diagnostic report against its exact build manifest."""
import argparse
import json
import re
from pathlib import Path


def verify(build: Path, log: Path) -> int:
    manifest = json.loads(build.read_text())
    if manifest["mode"] != "memory_cpx_diagnostic" or len(manifest["files"]) != 9:
        raise ValueError("expected a memory diagnostic build with nine files")
    files = None
    capacity = False
    passed = 0
    for line in log.read_text(errors="replace").splitlines():
        if re.search(r"PF_MEM_STATUS .*error=[1-9]\d*", line):
            raise ValueError(f"device reported failure: {line}")
        if match := re.search(r"PF_MEM_BEGIN count=(\d+)", line):
            # A late connection may start in a truncated buffered report.
            if int(match[1]) != 9:
                raise ValueError("expected nine files")
            files, capacity = {}, False
        if match := re.search(r"PF_MEM_FILE index=(\d+) bytes=(\d+) flash=([0-9a-f]{8}) ram=([0-9a-f]{8})", line):
            index = int(match[1])
            if files is None:
                continue
            if index not in range(9) or index in files:
                raise ValueError("invalid, duplicate, or unframed file result")
            expected = manifest["files"][index]
            if (int(match[2]), match[3], match[4]) != (
                    expected["bytes"], expected["fnv1a32"], expected["fnv1a32"]):
                raise ValueError(f'file {index} ({expected["name"]}) differs from build manifest')
            files[index] = True
        if match := re.search(r"PF_MEM_PASS l2=(\d+) l3=(\d+)", line):
            if files is None:
                continue
            if (int(match[1]), int(match[2])) != (412000, 7016384):
                raise ValueError("missing or unexpected memory allocation result")
            capacity = True
        if "PF_MEM_END" in line:
            if files is None:
                continue
            if len(files) != 9 or not capacity:
                raise ValueError("incomplete memory/file report")
            passed += 1
            files = None
    if passed == 0:
        raise ValueError("no complete memory/file report")
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    try:
        count = verify(args.build, args.log)
    except ValueError as error:
        raise SystemExit(f"FAIL: {error}") from error
    print(f"PASS: {count} complete report(s), nine exact file hashes in flash and RAM, L2/L3 allocation checks")


if __name__ == "__main__":
    main()
