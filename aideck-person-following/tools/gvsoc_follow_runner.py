"""Run the shipped plain_follow GAP8 network on a new 128x128 uint8 frame.

The compiled program and weights remain in the prepared AI-Deck container.
`inputs.hex` is a binary file inside ReadFS, so every frame requires `make image`
before `make run`. Neither command recompiles the network.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
APP_DIR = "/module/aideck-gap8-examples/examples/other/dory_examples/application"
DEFAULT_CONTAINER = "plain-follow-app-val"
INPUT_BYTES = 128 * 128
OUTPUT_COUNT = 14
TENSOR_LINE = re.compile(r"^FINAL_TENSOR_I32 final((?: -?\d+){14})$", re.MULTILINE)


class GvsocFollowRunner:
    def __init__(self, container: str = DEFAULT_CONTAINER, timeout: int = 120):
        self.container = container
        self.timeout = timeout

    def prepare(self) -> None:
        """Build the working copy and require the shipped golden-tensor gate."""
        with tempfile.TemporaryDirectory(prefix="plain-follow-golden-") as report_dir:
            env = os.environ.copy()
            env.update({
                "CONTAINER_NAME": self.container,
                "KEEP_VALIDATION_CONTAINER": "1",
                "VALIDATION_OUTPUT_DIR": report_dir,
            })
            subprocess.run(
                ["bash", str(ROOT / "run_plain_follow_app_val.sh")],
                cwd=ROOT, env=env, check=True, timeout=600,
            )

    def run_raw(self, frame: bytes) -> list[int]:
        if len(frame) != INPUT_BYTES:
            raise ValueError(f"expected {INPUT_BYTES} uint8 bytes, got {len(frame)}")

        with tempfile.TemporaryDirectory(prefix="gvsoc-follow-frame-") as temp_dir:
            input_path = Path(temp_dir) / "inputs.hex"
            input_path.write_bytes(frame)
            subprocess.run(
                ["docker", "cp", str(input_path),
                 f"{self.container}:{APP_DIR}/hex/inputs.hex"],
                check=True, capture_output=True, text=True, timeout=self.timeout,
            )

        script = f"""
set -e
source /gap_sdk/configs/ai_deck.sh
cd '{APP_DIR}'
make image platform=gvsoc > /tmp/plain_follow_image.log 2>&1 || {{ tail -n 30 /tmp/plain_follow_image.log; exit 1; }}
make run platform=gvsoc io=host > /tmp/plain_follow_run.log 2>&1 || {{ tail -n 30 /tmp/plain_follow_run.log; exit 1; }}
grep '^FINAL_TENSOR_I32' /tmp/plain_follow_run.log
"""
        result = subprocess.run(
            ["docker", "exec", self.container, "bash", "-lc", script],
            check=True, capture_output=True, text=True, timeout=self.timeout,
        )
        match = TENSOR_LINE.search(result.stdout)
        if match is None:
            raise RuntimeError(f"GVSOC did not return {OUTPUT_COUNT} int32 values: {result.stdout[-1500:]}")
        return [int(value) for value in match.group(1).split()]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare", action="store_true", help="build and validate the working app once")
    parser.add_argument("--input", type=Path, help="raw binary 128x128 grayscale frame")
    parser.add_argument("--container", default=DEFAULT_CONTAINER)
    args = parser.parse_args()

    runner = GvsocFollowRunner(args.container)
    if args.prepare:
        runner.prepare()
    if args.input is not None:
        print(json.dumps({"tensor": runner.run_raw(args.input.read_bytes())}))
    elif not args.prepare:
        parser.error("specify --prepare, --input, or both")


if __name__ == "__main__":
    main()
