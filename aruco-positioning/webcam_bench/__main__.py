"""Generate an ArUco marker and run a local, camera-only screening suite."""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2

from .core import CORNER_MODES, PHASES, SCREENING, TARGET_ID, Tracker, generate_assets, phase_summary
from .files import safe_new_directory


class OperatorStopped(Exception):
    pass


def preview(frame, observation, lines, window):
    canvas = frame.copy()
    points = observation["corners_px"]
    if points:
        import numpy as np
        polygon = np.asarray(points, dtype=np.int32).reshape(-1, 1, 2)
        cv2.polylines(canvas, [polygon], True, (0, 255, 0), 2)
    for i, line in enumerate(lines):
        position = (12, 28+i*27)
        cv2.putText(canvas, line, position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(canvas, line, position, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    cv2.imshow(window, canvas)
    key = cv2.waitKey(1) & 255
    if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
        raise OperatorStopped("preview closed or Q/Escape pressed")
    return key


def observation(cap, tracker):
    started = time.monotonic()
    ok, frame = cap.read()
    read_end = time.monotonic()
    if not ok or frame is None:
        raise RuntimeError("webcam read failed; session retained as failed")
    seen = tracker.observe(frame)
    done = time.monotonic()
    return frame, dict(seen, read_start_s=started, read_end_s=read_end,
                       detect_end_s=done, read_ms=(read_end-started)*1000,
                       detect_ms=(done-read_end)*1000,
                       frame_width=frame.shape[1], frame_height=frame.shape[0],
                       exposure_host_s=None, sensor_to_host_latency_ms=None)


def fourcc_text(number):
    return "".join(chr((int(number) >> (8*i)) & 255) for i in range(4))


def run_suite(args):
    output = safe_new_directory(args.output)
    tracker = Tracker()
    report = {"schema_version": "webcam-marker-bench.v1", "created_utc": datetime.now(timezone.utc).isoformat(),
              "status": "started", "source": args.device, "opencv_version": cv2.__version__,
              "dictionary": "DICT_4X4_50", "target_id": TARGET_ID,
              "declared_black_marker_width_mm": args.marker_mm,
              "declared_near_distance_m": args.near_m, "declared_far_distance_m": args.far_m,
              "screening_targets": SCREENING, "phases": [], "flight_ready": False,
              "timing_semantics": "host read/processing times; exposure time and end-to-end latency unknown",
              "scope": "image-space detection screening, not calibrated 3D pose or flight validation",
              "device_dropped_frames": None, "images_saved": args.save_samples,
              "warnings": []}
    cap = None
    active = None
    rows = []
    phase_start = None
    window = "Webcam marker bench - Q stops"
    exit_code = 1
    try:
        if args.preview and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            raise RuntimeError("no desktop display; omit --preview for terminal-guided tests")
        cv2.setNumThreads(1)
        cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
        if not cap.isOpened():
            raise RuntimeError(f"cannot open {args.device}; close other camera apps and check device access")
        requested = ((cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")),
                     (cv2.CAP_PROP_FRAME_WIDTH, 1280), (cv2.CAP_PROP_FRAME_HEIGHT, 720),
                     (cv2.CAP_PROP_FPS, 30), (cv2.CAP_PROP_BUFFERSIZE, 1))
        report["property_set_results"] = {str(prop): bool(cap.set(prop, value)) for prop, value in requested}
        report["requested_mode"] = {"width": 1280, "height": 720, "fourcc": "MJPG", "fps": 30}
        report["driver_reported_mode"] = {"width": cap.get(cv2.CAP_PROP_FRAME_WIDTH),
            "height": cap.get(cv2.CAP_PROP_FRAME_HEIGHT), "fps": cap.get(cv2.CAP_PROP_FPS),
            "fourcc": fourcc_text(cap.get(cv2.CAP_PROP_FOURCC))}
        if report["driver_reported_mode"]["fourcc"] != "MJPG":
            report["warnings"].append("MJPEG request not reflected by driver; actual loop rate must be measured")
        print("Camera only. No network/radio/flight API. Q/Escape stops preview; Ctrl+C stops terminal mode.")
        print("Use ONE marker, ID 1. Keep the drone unpowered with propellers removed.")
        with (output / "frames.jsonl").open("x") as log:
            for name, instructions in PHASES:
                active, rows, phase_start = None, [], None
                print(f"\n{name}: {instructions}", flush=True)
                if args.preview:
                    print("Focus the preview and press SPACE when ready; a countdown follows.", flush=True)
                    while True:
                        frame, seen = observation(cap, tracker)
                        if preview(frame, seen, [name, "SPACE to begin; Q/Esc to stop", instructions], window) == 32:
                            break
                else:
                    input("Press Enter when ready; a countdown follows: ")
                countdown_end = time.monotonic() + args.countdown
                last_count = None
                # Drain/read continuously through preparation instead of retaining a backlog.
                while time.monotonic() < countdown_end:
                    frame, seen = observation(cap, tracker)
                    report.setdefault("actual_frame_size", [seen["frame_width"], seen["frame_height"]])
                    count = math.ceil(max(0, countdown_end-time.monotonic()))
                    if count != last_count:
                        print(f"Starting in {count}...", flush=True)
                        last_count = count
                    if args.preview:
                        preview(frame, seen, [name, f"Starting in {count}", instructions], window)
                active = name
                phase_start = time.monotonic()
                deadline = phase_start + args.seconds
                saved_sample = False
                print("RECORDING", name, flush=True)
                while time.monotonic() < deadline:
                    frame, seen = observation(cap, tracker)
                    report.setdefault("actual_frame_size", [seen["frame_width"], seen["frame_height"]])
                    if (seen["frame_width"], seen["frame_height"]) != (1280, 720):
                        raise RuntimeError("actual frame is not 1280x720; requested screening mode was not delivered")
                    seen["phase"] = name
                    seen["phase_elapsed_s"] = seen["read_end_s"] - phase_start
                    rows.append(seen)
                    log.write(json.dumps(seen) + "\n")
                    log.flush()
                    if args.save_samples and not saved_sample and (seen["detected"] or name == "empty"):
                        if not cv2.imwrite(str(output / f"{name}.png"), frame):
                            raise OSError("sample image could not be saved")
                        saved_sample = True
                    if args.preview:
                        edge = seen["min_edge_px"]
                        text = f"ID 1: {'detected' if seen['detected'] else 'MISSING / ambiguous'}"
                        if edge is not None:
                            text += f"  short edge {edge:.0f} px"
                        preview(frame, seen, [name, text,
                                f"{max(0, deadline-time.monotonic()):.1f}s remaining; Q/Esc stops"], window)
                result = phase_summary(name, rows, phase_start, time.monotonic(), True)
                report["phases"].append(result)
                active = None
                print(json.dumps(result, indent=2), flush=True)
        report["status"] = "completed"
        scored = [p for p in report["phases"] if p["phase"] != "occlusion"]
        report["overall_screening"] = ("candidate_pending_calibration_and_occlusion_review"
                                       if all(p["screening_candidate"] for p in scored)
                                       else "needs_review")
        exit_code = 0
    except (KeyboardInterrupt, EOFError, OperatorStopped) as error:
        report.update(status="interrupted", error=f"{type(error).__name__}: {error}")
        exit_code = 130
    except Exception as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
    finally:
        if active is not None and phase_start is not None:
            report["phases"].append(phase_summary(active, rows, phase_start, time.monotonic(), False))
        if cap is not None:
            cap.release()
        if args.preview:
            try:
                cv2.destroyAllWindows()
            except cv2.error as error:
                report["warnings"].append(f"preview cleanup failed: {error}")
        (output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print("Saved", output / "summary.json", "status=", report["status"], flush=True)
    return exit_code


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    assets = sub.add_parser("marker", help="generate SVG/PNG and an actual-size print sheet")
    assets.add_argument("--output", type=Path, required=True)
    run = sub.add_parser("run-suite", help="explicitly open the local webcam; no drone connection")
    run.add_argument("--device", default="/dev/video0")
    run.add_argument("--output", type=Path, required=True)
    run.add_argument("--seconds", type=float, default=20)
    run.add_argument("--countdown", type=float, default=5)
    run.add_argument("--marker-mm", type=float, default=40,
                     help="measured BLACK square side; metadata only, no metric pose estimated")
    run.add_argument("--near-m", type=float)
    run.add_argument("--far-m", type=float)
    run.add_argument("--preview", action="store_true", help="live overlay and Space/Q controls")
    run.add_argument("--save-samples", action="store_true", help="save at most one raw PNG per phase")
    video = sub.add_parser("analyze-video", help="analyze a LOCAL recording offline; no camera connection")
    video.add_argument("--video", type=Path, required=True)
    video.add_argument("--output", type=Path, required=True)
    video.add_argument("--phase", choices=[p[0] for p in PHASES], default="far_static")
    video.add_argument("--marker-mm", type=float, default=80,
                       help="measured black square side, metadata only; no metric pose estimation")
    video.add_argument("--distance-m", type=float, help="measured camera-to-marker distance, metadata only")
    video.add_argument("--start-s", type=float, default=0)
    video.add_argument("--max-seconds", type=float, default=60)
    video.add_argument("--save-samples", action="store_true", help="save up to four diagnostic PNGs")
    usb = sub.add_parser("usb-stream", help="read DroidCam over the existing iPhone USB tether link")
    usb.add_argument("--host", default="172.20.10.1")
    usb.add_argument("--port", type=int, default=4747)
    usb.add_argument("--width", type=int, default=1920)
    usb.add_argument("--height", type=int, default=1080)
    usb.add_argument("--seconds", type=float, default=30, help="capture duration in seconds; 0 runs until stopped")
    usb.add_argument("--output", type=Path, required=True)
    usb.add_argument("--preview", action="store_true")
    usb.add_argument("--bench-preview", action="store_true", help="share the latest camera view with the bench window")
    usb.add_argument("--track-marker", action="store_true")
    usb.add_argument("--corner-mode", choices=CORNER_MODES, default="legacy",
                     help="marker detector/corner mode; default legacy")
    usb.add_argument("--save-first-frame", action="store_true")
    usb.add_argument("--save-frame-every", type=float, default=0, metavar="SECONDS",
                     help="save original received JPEGs at this interval; 0 disables (default)")
    usb.add_argument("--rotate", type=int, choices=(0,90,180,270), default=0,
                     help="clockwise display rotation; records rotated dimensions")
    usb.add_argument("--calibration", type=Path, help="provisional camera calibration JSON; enables metric pose")
    usb.add_argument("--flex-preview", action="store_true",
                     help="compare a bent-tag position estimate in the camera preview and log")
    usb.add_argument("--underside-angles", action="store_true",
                     help="log and display yaw/pitch/roll from the first unambiguous pose of a downward-facing tag")
    usb.add_argument("--marker-mm", type=float, help="measured BLACK square side; required with --calibration")
    usb.add_argument("--pose-min-edge-px", type=float, default=30)
    usb.add_argument("--pose-max-error-px", type=float, default=2)
    usb.add_argument("--receive-mode", choices=("latest", "sequential"), default="latest",
                     help="continuous newest-frame receiver (default), or original sequential baseline")
    usb.add_argument("--opencv-threads", type=int, default=1, help="number of OpenCV worker threads")
    usb.add_argument("--pose-feed-fds", type=int, nargs=2, help=argparse.SUPPRESS)
    usb.add_argument("--grayscale-decode", action="store_true",
                     help="decode JPEGs directly to grayscale; saved originals stay unchanged")
    usb.add_argument("--max-host-frame-age-ms", type=float, default=200,
                     help="diagnostic limit since JPEG receipt; not sensor/camera latency")
    target = sub.add_parser("calibration-target", help="generate a checkerboard to display on the laptop")
    target.add_argument("--output", type=Path, required=True)
    calibrate = sub.add_parser("calibrate-camera", help="fit intrinsics OFFLINE from saved checkerboard JPEGs")
    calibrate.add_argument("--session", type=Path, required=True)
    calibrate.add_argument("--output", type=Path, required=True)
    calibrate.add_argument("--camera-label", required=True, help="record lens, zoom, focus and resolution settings")
    pose = sub.add_parser("pose-replay", help="estimate pose OFFLINE from saved original marker JPEGs")
    pose.add_argument("--session", type=Path, required=True)
    pose.add_argument("--calibration", type=Path, required=True)
    pose.add_argument("--output", type=Path, required=True)
    pose.add_argument("--marker-mm", type=float, required=True)
    pose.add_argument("--pose-min-edge-px", type=float, default=30)
    pose.add_argument("--pose-max-error-px", type=float, default=2)
    pose.add_argument("--stationary", action="store_true", help="declare whole session stationary to report jitter")
    pose.add_argument("--save-views", action="store_true", help="save axes overlays and 3D panels for offline inspection")
    pose.add_argument("--reference-depth-m", type=float, help="known CAMERA-Z distance; requires --stationary")
    args = parser.parse_args(argv)
    if args.command in ("usb-stream", "pose-replay"):
        for name in ("marker_mm", "pose_min_edge_px", "pose_max_error_px", "reference_depth_m"):
            value = getattr(args, name, None)
            if value is not None and (not math.isfinite(value) or value <= 0):
                parser.error(f"{name} must be finite and positive")
    if args.command in ("calibration-target", "calibrate-camera", "pose-replay"):
        from .pose import calibration_target, calibrate_camera, replay_pose
        if args.command == "pose-replay" and args.reference_depth_m is not None and not args.stationary:
            parser.error("reference-depth-m requires --stationary")
        try:
            if args.command == "calibration-target":
                return calibration_target(args.output)
            if args.command == "calibrate-camera":
                return calibrate_camera(args)
            return replay_pose(args)
        except (OSError, ValueError) as error:
            parser.error(str(error))
    if args.command == "usb-stream":
        if not math.isfinite(args.seconds) or not 0 <= args.seconds <= 3600:
            parser.error("seconds must be finite and between 0 and 3600; 0 runs until stopped")
        if args.opencv_threads < 1:
            parser.error("opencv-threads must be positive")
        if not math.isfinite(args.save_frame_every) or args.save_frame_every < 0:
            parser.error("save-frame-every must be finite and nonnegative")
        if not math.isfinite(args.max_host_frame_age_ms) or args.max_host_frame_age_ms <= 0:
            parser.error("max-host-frame-age-ms must be finite and positive")
        if not 1 <= args.port <= 65535 or not 160 <= args.width <= 3840 or not 120 <= args.height <= 2160:
            parser.error("invalid port or requested frame dimensions")
        if args.underside_angles and not args.calibration:
            parser.error("underside-angles requires --calibration")
        if args.calibration:
            if args.marker_mm is None or args.rotate != 0:
                parser.error("pose requires --marker-mm and --rotate 0; calibration is in original image coordinates")
            args.track_marker = True
        from .usb import stream_usb
        try:
            return stream_usb(args)
        except (FileExistsError, ValueError) as error:
            parser.error(str(error))
    if args.command == "analyze-video":
        if not math.isfinite(args.start_s) or args.start_s < 0:
            parser.error("start-s must be finite and nonnegative")
        for name in ("marker_mm", "max_seconds", "distance_m"):
            value = getattr(args, name)
            if value is not None and (not math.isfinite(value) or value <= 0):
                parser.error(f"{name} must be finite and positive")
        if args.start_s > 600 or args.max_seconds > 120:
            parser.error("use a start at most 600 s and an analysis window at most 120 s")
        from .video import analyze_video
        try:
            return analyze_video(args)
        except (FileNotFoundError, FileExistsError, ValueError) as error:
            parser.error(str(error))
    if args.command == "marker":
        # Do not generate into archived evidence or the original project either.
        project = Path(__file__).resolve().parents[1]
        destination = args.output.resolve()
        if any(p == destination or p in destination.parents for p in
               (project/"evidence", project.parent/"pytorch_ssd")):
            parser.error("marker output cannot overwrite preserved source/evidence")
        generate_assets(args.output)
        print("Marker files saved to", args.output)
        return 0
    for name in ("seconds", "countdown", "marker_mm", "near_m", "far_m"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error(f"{name} must be finite and positive")
    if args.seconds > 120 or args.countdown > 30:
        parser.error("use at most 120 seconds per phase and 30 seconds countdown")
    try:
        return run_suite(args)
    except (FileExistsError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
