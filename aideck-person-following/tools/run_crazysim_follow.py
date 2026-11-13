"""Closed-loop CrazySim camera -> GAP8 GVSOC -> Crazyflie SITL person follow.

Run with CrazySim's Python environment after preparing the GAP8 working copy::

    $CRAZYSIM_ROOT/.venv/bin/python tools/run_crazysim_follow.py

The frame callback blocks the MuJoCo physics thread during each GVSOC run.
CrazySim's wall-clock sensor and CRTP threads continue servicing SITL.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
import warnings
from pathlib import Path

import cflib.crtp
import mujoco
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig
from cflib.positioning.motion_commander import MotionCommander
from PIL import Image

from crazysim_frame import stage_grayscale_frame
from follow_policy import decode, command_for_detection
from gvsoc_follow_runner import GvsocFollowRunner

warnings.filterwarnings("ignore", message="Using legacy TYPE_HOVER_LEGACY.*",
                        category=DeprecationWarning)


ROOT = Path(__file__).resolve().parents[1]
CRAZYSIM = Path(os.environ.get("CRAZYSIM_ROOT", ROOT.parent / "CrazySim")).expanduser().resolve()
SIM_DIR = (CRAZYSIM / "crazyflie-firmware/tools/crazyflie-simulation/"
           "simulator_files/mujoco")
FW_DIR = CRAZYSIM / "crazyflie-firmware/sitl_make/build"
sys.path.insert(0, str(SIM_DIR))
import crazysim  # noqa: E402






def wait_for_calibration(log_path: Path, deadline: float) -> None:
    while time.monotonic() < deadline:
        if log_path.exists() and "STAB: Starting stabilizer loop" in log_path.read_text(errors="replace"):
            return
        time.sleep(0.1)
    raise TimeoutError("SITL sensor calibration did not complete")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "follow_run")
    parser.add_argument("--vis", action="store_true",
                        help="show the live MuJoCo scene while following")
    parser.add_argument("--firmware-port", type=int, default=39950)
    parser.add_argument("--camera-fps", type=float, default=2.0)
    parser.add_argument("--duration", type=float, default=12.0,
                        help="active following duration in simulated seconds")
    parser.add_argument("--target-x", type=float, default=1.8)
    parser.add_argument("--target-y", type=float, default=0.0)
    parser.add_argument("--scenario", choices=("fixed", "moving", "incoming", "loss"),
                        default="fixed")
    parser.add_argument("--diagnostics", action="store_true",
                        help="record SITL velocity estimates and received velocity targets")
    parser.add_argument("--stale-seconds", type=float, default=12.0)
    parser.add_argument("--forward-speed", type=float, default=0.06,
                        help="approach setpoint [m/s], at most 0.12")
    parser.add_argument("--max-horizontal-speed", type=float, default=0.30,
                        help="stop and land if measured MuJoCo speed exceeds this [m/s]")
    args = parser.parse_args()
    if args.camera_fps <= 0 or args.duration <= 0:
        parser.error("camera-fps and duration must be positive")
    if not 0 < args.forward_speed <= 0.12 or args.max_horizontal_speed <= 0:
        parser.error("forward-speed must be in (0, 0.12] and max-horizontal-speed positive")

    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        raise FileExistsError(f"choose an empty output directory: {output}")
    frames = output / "frames"
    inputs = output / "inputs"
    frames.mkdir(parents=True, exist_ok=True)
    inputs.mkdir(parents=True, exist_ok=True)
    fw_log_path = output / "firmware.log"
    diag_log_path = output / "firmware_state.jsonl"
    event_log_path = output / "events.jsonl"
    pose_log_path = output / "pose.jsonl"
    fw_binary = FW_DIR / "cf2"
    if not fw_binary.is_file():
        raise FileNotFoundError(f"build CrazySim SITL first: {fw_binary}")
    runner = GvsocFollowRunner(timeout=30)
    # Fail before takeoff if the prepared GAP8 working copy is unavailable.
    golden = json.loads((ROOT / "application/validation/manifest.json").read_text())
    if runner.run_raw((ROOT / "application/hex/inputs.hex").read_bytes()) != golden["expected_output"]:
        raise RuntimeError("prepared GAP8 app failed the shipped golden tensor")

    stop_requested = threading.Event()
    control_ready = threading.Event()
    control_finished = threading.Event()
    inference_busy = threading.Event()
    state_lock = threading.Lock()
    state: dict = {"mc": None, "start_t": None, "last_result_wall": None,
                   "error": None, "frame_index": 0, "result_count": 0}

    fw_log = fw_log_path.open("w")
    events = event_log_path.open("w")
    diag_log = diag_log_path.open("w") if args.diagnostics else None
    firmware = subprocess.Popen(["stdbuf", "-oL", str(fw_binary), str(args.firmware_port)],
                                cwd=FW_DIR / "0", stdout=fw_log,
                                stderr=subprocess.STDOUT)
    sim = None

    def target_update(sim_time: float) -> None:
        with state_lock:
            start_t = state["start_t"]
        elapsed = max(0.0, sim_time - start_t) if start_t is not None else 0.0
        x, y = args.target_x, args.target_y
        if args.scenario == "moving" and start_t is not None:
            y += 0.5 * math.sin(0.7 * elapsed)
            x += 0.25 * math.sin(0.35 * elapsed)
        elif args.scenario == "incoming" and start_t is not None:
            x -= min(1.4, 0.4 * elapsed)
        elif args.scenario == "loss" and elapsed >= args.duration * 0.5:
            y += 4.0
        sim.data.mocap_pos[target_mocap] = [x, y, 0.65]

    def frame_callback(pixels: bytes, width: int, height: int) -> None:
        if not control_ready.is_set() or stop_requested.is_set():
            return
        pos, quat = sim.agents[0].read_pose()
        with state_lock:
            started = state["start_t"] is not None
            mc = state["mc"]
        if not started and not 0.47 <= pos[2] <= 0.58:
            return
        if started and not 0.35 <= pos[2] <= 0.75:
            with state_lock:
                state["error"] = f"unsafe flight height {pos[2]:.3f} m"
            mc.stop()
            stop_requested.set()
            return
        velocity = sim.data.qvel[sim.agents[0]._qvel_adr:sim.agents[0]._qvel_adr + 3]
        horizontal_speed = math.hypot(float(velocity[0]), float(velocity[1]))
        if started and horizontal_speed > args.max_horizontal_speed:
            with state_lock:
                state["error"] = f"unsafe horizontal speed {horizontal_speed:.3f} m/s"
            mc.stop()
            stop_requested.set()
            return
        with state_lock:
            if state["start_t"] is None:
                state["start_t"] = sim.data.time
            elapsed = sim.data.time - state["start_t"]
            index = state["frame_index"]
            mc = state["mc"]
        if elapsed >= args.duration:
            mc.stop()
            stop_requested.set()
            return
        with state_lock:
            state["frame_index"] += 1

        frame_path = frames / f"{index:05d}.png"
        raw_path = inputs / f"{index:05d}.bin"
        Image.frombytes("L", (width, height), pixels).save(frame_path)
        staged = stage_grayscale_frame(pixels, width, height)
        raw_path.write_bytes(staged)
        # Physics is frozen during GVSOC. A previously commanded velocity or
        # yaw rate would otherwise wind up the SITL controller against a fixed
        # pose for several wall-clock seconds.
        mc.stop()
        t0 = time.monotonic()
        inference_busy.set()
        try:
            tensor = runner.run_raw(staged)
            detection = decode(tensor)
            command = command_for_detection(detection, args.forward_speed)
            if stop_requested.is_set():
                mc.stop()
                return
            mc.start_linear_motion(command["forward_m_s"], 0.0, 0.0,
                                   command["yaw_deg_s"])
            with state_lock:
                state["last_result_wall"] = time.monotonic()
            event = {
                "sim_time": sim.data.time, "elapsed": elapsed,
                "wall_inference_s": time.monotonic() - t0,
                "frame": str(frame_path), "input": str(raw_path),
                "tensor": tensor, "detection": detection, "command": command,
                "pose": pos.tolist(), "quat_xyzw": quat.tolist(),
                "horizontal_speed_m_s": horizontal_speed,
                "target": sim.data.mocap_pos[target_mocap].tolist(),
            }
            events.write(json.dumps(event) + "\n")
            events.flush()
            with state_lock:
                state["result_count"] += 1
            print(f"t={elapsed:.2f}s xbin={detection['x_bin']} size={detection['size_bucket']} "
                  f"vis={detection['visibility_logit']} command={command['reason']} "
                  f"pose=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})", flush=True)
        except Exception as exc:
            mc.stop()
            with state_lock:
                state["error"] = f"GVSOC inference failed: {exc}"
            stop_requested.set()
        finally:
            inference_busy.clear()

    try:
        crazysim._SCENE_XML = str(SIM_DIR / "scene_person_follow.xml")
        sim = crazysim.CrazySimMuJoCo(
            model_path=str(SIM_DIR / crazysim.MODEL_PATHS["cf2x_T350"]),
            host="127.0.0.1", base_port=args.firmware_port,
            spawn_positions=[(0.0, 0.0)], visualize=args.vis, timestep=0.001,
            model_type="cf2x_T350", camera_enabled=True,
            cam_fps=args.camera_fps, cam_port=6200,
            pose_log=str(pose_log_path), frame_callback=frame_callback,
        )
        target_body = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY,
                                        "person_target")
        if target_body < 0:
            raise RuntimeError("person_target missing from MuJoCo scene")
        target_mocap = sim.model.body_mocapid[target_body]
        sim.target_update = target_update
        cflib.crtp.init_drivers(enable_debug_driver=False)

        def control() -> None:
            try:
                wait_for_calibration(fw_log_path, time.monotonic() + 40)
                while not sim.agents[0]._running:
                    time.sleep(0.05)
                uri = f"udp://127.0.0.1:{args.firmware_port - 100}"
                with SyncCrazyflie(uri) as scf:
                    if diag_log is not None:
                        def log_state(timestamp, data, _config):
                            velocity = sim.data.qvel[sim.agents[0]._qvel_adr]
                            diag_log.write(json.dumps({
                                "wall_time": time.monotonic(),
                                "firmware_time_ms": timestamp,
                                "sim_time": sim.data.time,
                                "true_world_vx": float(velocity),
                                **data,
                            }) + "\n")
                            diag_log.flush()
                        for label, variables in (
                            ("FollowState", ("ctrltarget.vx", "stateEstimate.vx",
                                             "kalman.statePX", "stateEstimate.x")),
                            ("FollowCtrl", ("posCtl.VXi", "posCtl.VXp",
                                            "posCtl.targetVX", "posCtl.bodyVX",
                                            "controller.pitch", "stateEstimate.pitch")),
                        ):
                            log_conf = LogConfig(name=label, period_in_ms=100)
                            for name in variables:
                                log_conf.add_variable(name, "float")
                            scf.cf.log.add_config(log_conf)
                            log_conf.data_received_cb.add_callback(log_state)
                            log_conf.start()
                    with MotionCommander(scf, default_height=0.5) as mc:
                        time.sleep(2.0)
                        with state_lock:
                            state["mc"] = mc
                            state["last_result_wall"] = time.monotonic()
                        control_ready.set()
                        while not stop_requested.wait(0.1):
                            with state_lock:
                                last = state["last_result_wall"]
                                started = state["start_t"] is not None
                            if started and time.monotonic() - last > args.stale_seconds:
                                mc.stop()
                                with state_lock:
                                    state["error"] = "GVSOC result became stale"
                                stop_requested.set()
                        # MotionCommander.land() needs advancing MuJoCo physics.
                        # A timed-out inference must return before we leave the
                        # commander context and begin the descent.
                        deadline = time.monotonic() + 35.0
                        while inference_busy.is_set() and time.monotonic() < deadline:
                            time.sleep(0.05)
                        if inference_busy.is_set():
                            raise TimeoutError("GVSOC did not release the physics thread")
                    landing_deadline = time.monotonic() + 3.0
                    while (sim.agents[0].read_pose()[0][2] > 0.03 and
                           time.monotonic() < landing_deadline):
                        time.sleep(0.05)
                control_finished.set()
            except Exception as exc:
                with state_lock:
                    state["error"] = f"SITL control failed: {exc}"
                stop_requested.set()
                control_finished.set()
            finally:
                sim._running = False

        control_thread = threading.Thread(target=control, name="follow-control", daemon=True)
        control_thread.start()
        sim.run()
        control_finished.wait(20)
        with state_lock:
            error = state["error"]
            count = state["frame_index"]
            results = state["result_count"]
        final_pos, final_quat = sim.agents[0].read_pose()
        (output / "summary.json").write_text(json.dumps({
            "scenario": args.scenario, "captured_frames": count,
            "gvsoc_results": results, "error": error,
            "final_pose": final_pos.tolist(),
            "final_quat_xyzw": final_quat.tolist(),
            "sim_time": sim.data.time,
        }, indent=2) + "\n")
        print(f"Recorded {count} camera frames and {results} GAP8 results in {output}")
        if error is not None:
            raise RuntimeError(error)
        if count == 0:
            raise RuntimeError("no GAP8 frames processed at flight height")
    finally:
        stop_requested.set()
        if sim is not None:
            sim._running = False
        firmware.terminate()
        try:
            firmware.wait(timeout=5)
        except subprocess.TimeoutExpired:
            firmware.kill()
            firmware.wait()
        fw_log.close()
        events.close()
        if diag_log is not None:
            diag_log.close()


if __name__ == "__main__":
    main()
