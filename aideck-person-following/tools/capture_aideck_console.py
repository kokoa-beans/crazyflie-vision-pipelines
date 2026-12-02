"""Capture a propellers-off AI Deck diagnostic through Crazyradio only."""

from __future__ import annotations

import argparse
import json
import re
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

def parse_yaw_line(line: str) -> dict | None:
    match = re.search(r"\bPF_YAW frame=(\d+) bin=([0-8]) visible=([01]) "
                      r"yaw=(10|0|-10) inference_us=(\d+)\s*$", line)
    if match is None:
        return None
    frame, x_bin, visible, yaw, inference_us = map(int, match.groups())
    expected_yaw = 0 if not visible or x_bin == 4 else (10 if x_bin < 4 else -10)
    if frame == 0 or yaw != expected_yaw:
        return None
    return {"frame": frame, "x_bin": x_bin, "visible": bool(visible),
            "yaw_deg_s": yaw, "inference_us": inference_us}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uri", required=True, help="the detected radio:// URI")
    parser.add_argument("--log", required=True, type=Path)
    parser.add_argument("--timeout", type=float, default=40)
    parser.add_argument("--mode", choices=("golden", "alive", "memory", "yaw"), default="golden")
    parser.add_argument("--props-off", action="store_true",
                        help="confirm all four propellers are removed for the yaw diagnostic")
    args = parser.parse_args()
    if not args.uri.startswith("radio://"):
        parser.error("use a radio:// URI for this diagnostic")
    if args.timeout <= 0:
        parser.error("timeout must be positive")
    if args.log.exists():
        parser.error(f"log already exists: {args.log}")
    if args.mode == "yaw" and not args.props_off:
        parser.error("remove all four propellers and specify --props-off")

    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    args.log.parent.mkdir(parents=True, exist_ok=True)
    done = threading.Event()
    lock = threading.Lock()
    pending = ""
    alive_samples = []
    yaw_samples = []
    yaw_start = None
    memory_open = False
    tensor_open = False
    tensor_input = False
    cf = Crazyflie(rw_cache=str(args.log.parent / ".cf_cache"))
    with args.log.open("w") as transcript:
        def on_console(fragment: str) -> None:
            nonlocal pending, memory_open, tensor_open, tensor_input
            with lock:
                transcript.write(fragment)
                transcript.flush()
                pending += fragment
                while "\n" in pending:
                    line, pending = pending.split("\n", 1)
                    if args.mode == "yaw":
                        sample = parse_yaw_line(line)
                        if sample is not None and yaw_start is not None:
                            sample["received_elapsed_s"] = time.monotonic() - yaw_start
                            yaw_samples.append(sample)
                            print(f"frame {sample['frame']}  bin {sample['x_bin']}  "
                                  f"visible {int(sample['visible'])}  yaw {sample['yaw_deg_s']:+d}",
                                  flush=True)
                        continue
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
            if args.mode == "yaw":
                with lock:
                    yaw_start = time.monotonic()
                    print(f"Recording yaw for {args.timeout:g}s. Keep the drone still. "
                          "Walk left, center, right, then out of view. Repeat.", flush=True)
            passed = done.wait(args.timeout)
            with lock:
                if args.mode == "yaw":
                    yaw_start = None
                    counts = {"left_bin": 0, "center_bin": 0, "right_bin": 0, "target_absent": 0}
                    for sample in yaw_samples:
                        yaw = sample["yaw_deg_s"]
                        category = ("target_absent" if not sample["visible"] else
                                    "left_bin" if yaw > 0 else "right_bin" if yaw < 0 else "center_bin")
                        counts[category] += 1
                    ids = [sample["frame"] for sample in yaw_samples]
                    advancing = bool(ids) and all(a < b for a, b in zip(ids, ids[1:]))
                    passed = bool(yaw_samples) and advancing
                    info.update(yaw_samples=yaw_samples, yaw_counts=counts,
                                all_yaw_cases_observed=all(counts.values()),
                                frame_ids_advancing=advancing,
                                missing_frames=(ids[-1] - ids[0] + 1 - len(ids)) if advancing else None,
                                motor_commands_sent=0)
                info["capture_passed"] = passed
                info["alive_samples"] = list(alive_samples)
            (args.log.with_suffix(args.log.suffix + ".json")).write_text(
                json.dumps(info, indent=2) + "\n")
            if not passed:
                if args.mode == "yaw":
                    raise RuntimeError("missing PF_YAW records or frame IDs did not advance")
                expected = {"alive": "three advancing PF_ALIVE messages",
                            "memory": "complete PF_MEM block",
                            "golden": "complete PF_TENSOR block"}[args.mode]
                raise TimeoutError(f"no {expected} within {args.timeout}s")
    if args.mode == "yaw":
        print(f"Yaw observations {counts}")
    print(f"Saved {args.log}; no flight setpoints were sent")


if __name__ == "__main__":
    main()
