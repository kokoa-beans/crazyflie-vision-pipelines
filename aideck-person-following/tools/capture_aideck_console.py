"""Capture a propellers-off AI Deck diagnostic through Crazyradio only."""

from __future__ import annotations

import argparse
import json
import re
import threading
from datetime import datetime, timezone
from pathlib import Path

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uri", required=True, help="the detected radio:// URI")
    parser.add_argument("--log", required=True, type=Path)
    parser.add_argument("--timeout", type=float, default=40)
    parser.add_argument("--mode", choices=("golden", "alive", "memory"), default="golden",
                        help="wait for a tensor, three alive messages, or memory report")
    args = parser.parse_args()
    if not args.uri.startswith("radio://"):
        parser.error("use a radio:// URI for this diagnostic")
    if args.timeout <= 0:
        parser.error("timeout must be positive")
    if args.log.exists():
        parser.error(f"log already exists: {args.log}")

    args.log.parent.mkdir(parents=True, exist_ok=True)
    done = threading.Event()
    lock = threading.Lock()
    recent = ""
    pending = ""
    alive_samples = []
    memory_open = False
    tensor_open = False
    tensor_input = False
    cf = Crazyflie(rw_cache=str(args.log.parent / ".cf_cache"))
    with args.log.open("w") as transcript:
        def on_console(fragment: str) -> None:
            nonlocal recent, pending, memory_open, tensor_open, tensor_input
            with lock:
                transcript.write(fragment)
                transcript.flush()
                recent = (recent + fragment)[-64:]
                pending += fragment
                while "\n" in pending:
                    line, pending = pending.split("\n", 1)
                    if args.mode == "golden":
                        if "PF_INPUT count=" in line:
                            tensor_input = True
                        if "PF_TENSOR_BEGIN count=14" in line:
                            tensor_open = tensor_input
                            tensor_input = False
                        if "PF_TENSOR_END" in line and tensor_open:
                            done.set()
                            tensor_open = False
                    if args.mode == "memory":
                        if "PF_MEM_BEGIN count=9" in line:
                            memory_open = True
                        if "PF_MEM_END" in line and memory_open:
                            done.set()
                            memory_open = False
                    match = re.search(r"PF_ALIVE seq=(\d+) ticks=(\d+)", line)
                    if args.mode != "alive" or match is None:
                        continue
                    sample = {"seq": int(match[1]), "ticks": int(match[2])}
                    if alive_samples and sample == alive_samples[-1]:
                        continue
                    if alive_samples and (sample["seq"] != alive_samples[-1]["seq"] + 1
                                          or sample["ticks"] <= alive_samples[-1]["ticks"]):
                        alive_samples.clear()
                    alive_samples.append(sample)
                    if len(alive_samples) >= 3:
                        done.set()
                pending = pending[-512:]

        cf.console.receivedChar.add_callback(on_console)
        cflib.crtp.init_drivers(enable_debug_driver=False)
        with SyncCrazyflie(args.uri, cf=cf) as scf:
            info = {
                "connected_utc": datetime.now(timezone.utc).isoformat(),
                "uri": args.uri,
                "mode": args.mode,
                "protocol_version": scf.cf.platform.get_protocol_version(),
            }
            for name in ("deck.bcAI", "deck.bcFlow2", "deck.bcFlow",
                         "firmware.revision0", "firmware.revision1", "firmware.modified"):
                try:
                    info[name] = scf.cf.param.get_value(name)
                except (KeyError, ValueError):
                    info[name] = None
            passed = done.wait(args.timeout)
            with lock:
                info["capture_passed"] = passed
                info["alive_samples"] = list(alive_samples)
            (args.log.with_suffix(args.log.suffix + ".json")).write_text(
                json.dumps(info, indent=2) + "\n")
            if not passed:
                expected = {"alive": "three advancing PF_ALIVE messages",
                            "memory": "complete PF_MEM block",
                            "golden": "complete PF_TENSOR block"}[args.mode]
                raise TimeoutError(f"no {expected} within {args.timeout}s")
    print(f"Saved {args.log}; no flight setpoints were sent")


if __name__ == "__main__":
    main()
