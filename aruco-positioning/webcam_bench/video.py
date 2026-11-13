"""Offline marker readability analysis with media and host timing kept separate."""
from __future__ import annotations

import hashlib
import json
import math
import shutil
import subprocess
import time
from datetime import datetime, timezone
from fractions import Fraction
from pathlib import Path

import cv2
import numpy as np

from .core import DICTIONARY, SCREENING, TARGET_ID, Tracker, percentile
from .files import safe_new_directory


def number(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (ValueError, TypeError):
        return None


def local_video(path):
    path = Path(path).resolve(strict=True)
    if not path.is_file() or path.suffix.lower() not in {".mov", ".mp4", ".m4v", ".avi", ".mkv"}:
        raise ValueError("use a local MOV/MP4/M4V/AVI/MKV file, not a device, directory or stream")
    if path.stat().st_size == 0:
        raise ValueError("recording is empty (0 bytes); finish transferring the original file first")
    return path


def file_sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024*1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def display_rotation(frame, stream):
    """Apply ffprobe's counterclockwise display-matrix rotation explicitly.

    OpenCV 4.6 reported 270 degrees for this iPhone's -90 degree matrix and
    its automatic path produced an upside-down display. Disable that path;
    preserve the source file and rotate only the decoded analysis image.
    """
    angle = next((number(v.get("rotation")) for v in stream.get("side_data_list", [])
                  if number(v.get("rotation")) is not None), None)
    if angle is None:
        angle = number(stream.get("tags", {}).get("rotate", 0))
    if angle is None:
        raise ValueError("unknown video display rotation")
    rounded = round(angle)
    if abs(angle-rounded) > 0.01 or rounded % 90:
        raise ValueError("non-quarter-turn video display rotation needs explicit handling")
    turn = rounded % 360
    if turn == 90:
        return cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE), angle
    if turn == 180:
        return cv2.rotate(frame, cv2.ROTATE_180), angle
    if turn == 270:
        return cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE), angle
    return frame, angle


def probe_video(path, end_s):
    executable = shutil.which("ffprobe")
    if executable is None:
        raise RuntimeError("ffprobe is required to distinguish recorded timing from analysis speed")
    entries = ("frame=best_effort_timestamp_time,pkt_duration_time,duration_time:"
               "stream=index,codec_name,width,height,avg_frame_rate,r_frame_rate,nb_frames,duration:"
               "stream_tags=rotate:stream_side_data=rotation:format=duration")
    command = [executable, "-v", "error", "-select_streams", "v:0",
               "-read_intervals", f"%+{end_s+0.5:g}", "-show_frames", "-show_streams",
               "-show_format", "-show_entries", entries, "-of", "json", "-i", str(path)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=60)
    if result.returncode:
        raise RuntimeError("ffprobe could not read recording: " + result.stderr.strip()[-1500:])
    data = json.loads(result.stdout)
    if not data.get("streams") or not data.get("frames"):
        raise RuntimeError("no decodable video frames in requested recording window")
    return data


def summarize_video(rows, phase, analysis_seconds, completed):
    n = len(rows)
    hits = [r for r in rows if r["detected"]]
    times = [r["media_elapsed_s"] for r in rows]
    timeline_ok = bool(times) and all(t is not None for t in times)
    if timeline_ok:
        timeline_ok = all(b > a for a, b in zip(times, times[1:]))
    span = times[-1]-times[0] if timeline_ok else None
    recorded_hz = (n-1)/span if n > 1 and span is not None and span > 0 else None
    gap_ms = None
    if timeline_ok:
        boundaries = [times[0]] + [r["media_elapsed_s"] for r in hits] + [times[-1]]
        gap_ms = max((b-a)*1000 for a, b in zip(boundaries, boundaries[1:]))
    centers = np.asarray([r["center_px"] for r in hits], dtype=float)
    jitter = None
    if phase.endswith("_static") and len(hits) >= 2:
        middle = np.median(centers, axis=0)
        jitter = {"std_x_px": float(np.std(centers[:, 0])),
                  "std_y_px": float(np.std(centers[:, 1])),
                  "radial_p95_px": percentile(np.linalg.norm(centers-middle, axis=1).tolist(), 95),
                  "meaning": "image motion including any real camera or marker movement"}
    processing_hz = n/analysis_seconds if analysis_seconds > 0 else None
    result = {"decoded_frames_analyzed": n, "unique_target_frames": len(hits),
              "unique_target_fraction": len(hits)/n if n else None,
              "any_target_fraction": sum(r["target_count"] > 0 for r in rows)/n if n else None,
              "ambiguous_target_frames": sum(r["target_count"] > 1 for r in rows),
              "media_timeline_complete_and_increasing": timeline_ok,
              "analyzed_media_span_s": span, "recorded_effective_fps": recorded_hz,
              "offline_processing_fps": processing_hz,
              "offline_keeps_up_with_recorded_rate": (processing_hz >= recorded_hz
                  if processing_hz is not None and recorded_hz is not None else None),
              "min_edge_p10_px": percentile([r["min_edge_px"] for r in hits], 10),
              "min_edge_median_px": percentile([r["min_edge_px"] for r in hits], 50),
              "max_recorded_observation_gap_ms": gap_ms,
              "detection_compute_p95_ms": percentile([r["analysis_detect_ms"] for r in rows], 95),
              "center_jitter_px": jitter, "screening_reasons": [], "optical_screening_candidate": None}
    reasons = result["screening_reasons"]
    if not completed or n < 2:
        reasons.append("incomplete_analysis")
    if not timeline_ok or span is None:
        reasons.append("recorded_timing_unknown_or_nonincreasing")
    elif span < SCREENING["minimum_duration_s"]:
        reasons.append("analyzed_window_shorter_than_10_seconds")
    if phase == "occlusion":
        reasons.append("manual_occlusion_review_required")
        return result
    if phase == "empty":
        if any(r["target_count"] > 0 for r in rows):
            reasons.append("target_seen_during_expected_absence")
    else:
        if not n or len(hits)/n < SCREENING["minimum_detection_fraction"]:
            reasons.append("missing_or_ambiguous_target")
        if result["min_edge_p10_px"] is None or result["min_edge_p10_px"] < SCREENING["minimum_edge_p10_px"]:
            reasons.append("marker_below_50_pixel_screening_target")
        if gap_ms is None or gap_ms > SCREENING["maximum_detection_gap_ms"]:
            reasons.append("long_or_unknown_recorded_tracking_gap")
    # Deliberately do not equate offline processing rate or recorded FPS with
    # the FPS or latency of a future USB camera stream.
    result["optical_screening_candidate"] = not reasons
    return result


def analyze_video(args):
    source = local_video(args.video)
    output = safe_new_directory(args.output)
    report = {"schema_version": "iphone-recording-marker-bench.v1",
              "created_utc": datetime.now(timezone.utc).isoformat(), "status": "started",
              "source": str(source), "source_bytes": source.stat().st_size,
              "phase": args.phase, "dictionary": DICTIONARY, "target_id": TARGET_ID,
              "declared_black_marker_width_mm": args.marker_mm,
              "declared_distance_m": args.distance_m,
              "requested_start_s": args.start_s, "requested_max_seconds": args.max_seconds,
              "opencv_version": cv2.__version__, "screening_targets": SCREENING,
              "source_is_real_iphone_recording": "not_inferred_from_filename",
              "scope": "offline_optical_readability_not_live_stream_or_3D_position_validation",
              "timing_semantics": "ffprobe presentation timestamps are media time, not exposure/host capture time",
              "live_stream_fps": None, "live_stream_latency_ms": None,
              "flight_ready": False, "warnings": [], "sample_images": []}
    rows, cap = [], None
    started = None
    smallest_frame, smallest_edge = None, math.inf
    code = 1
    try:
        report["source_sha256"] = file_sha256(source)
        probe = probe_video(source, args.start_s+args.max_seconds)
        (output/"probe.json").write_text(json.dumps(probe, indent=2)+"\n")
        stream = probe["streams"][0]
        report["source_stream"] = stream
        report["source_format"] = probe.get("format", {})
        try:
            fps = float(Fraction(stream.get("avg_frame_rate", "0/1")))
            report["source_nominal_fps"] = fps if math.isfinite(fps) and fps > 0 else None
        except (ValueError, ZeroDivisionError):
            report["source_nominal_fps"] = None
        metadata = probe["frames"]
        pts_values = [number(f.get("best_effort_timestamp_time")) for f in metadata]
        origin = next((p for p in pts_values if p is not None), None)
        if origin is None:
            report["warnings"].append("presentation timestamps unavailable; no timing or gap eligibility inferred")
            if args.start_s > 0:
                raise RuntimeError("cannot select start-s without media timestamps")
        # Read only a validated local file with the FFmpeg backend.
        cap = cv2.VideoCapture(str(source), cv2.CAP_FFMPEG)
        if not cap.isOpened():
            raise RuntimeError("OpenCV cannot decode the recording; retain original for codec diagnosis")
        if hasattr(cv2, "CAP_PROP_ORIENTATION_AUTO"):
            disabled = bool(cap.set(cv2.CAP_PROP_ORIENTATION_AUTO, 0))
            report["decoder_auto_orientation_disabled"] = disabled
            if not disabled:
                raise RuntimeError("could not disable decoder auto-orientation; refusing ambiguous double rotation")
        tracker = Tracker()
        cv2.setNumThreads(1)
        started = time.monotonic()
        saved = set()
        with (output/"frames.jsonl").open("x") as log:
            for index, meta in enumerate(metadata):
                pts = pts_values[index]
                elapsed = pts-origin if pts is not None and origin is not None else None
                if elapsed is not None and elapsed >= args.start_s+args.max_seconds:
                    break
                read_start = time.monotonic()
                ok, frame = cap.read()
                read_end = time.monotonic()
                if not ok or frame is None:
                    raise RuntimeError(f"decode stopped before probed frame {index}; partial results retained")
                if elapsed is not None and elapsed < args.start_s:
                    continue
                frame, rotation = display_rotation(frame, stream)
                report.setdefault("applied_display_rotation_ccw_deg", rotation)
                seen = tracker.observe(frame)
                done = time.monotonic()
                row = dict(seen, source_frame_index=index, media_pts_s=pts,
                           media_elapsed_s=elapsed, analysis_read_decode_ms=(read_end-read_start)*1000,
                           analysis_detect_ms=(done-read_end)*1000,
                           frame_width=frame.shape[1], frame_height=frame.shape[0],
                           exposure_host_s=None)
                rows.append(row)
                report.setdefault("decoded_frame_size", [frame.shape[1], frame.shape[0]])
                if report["decoded_frame_size"] != [frame.shape[1], frame.shape[0]]:
                    raise RuntimeError("decoded frame dimensions changed within recording")
                log.write(json.dumps(row)+"\n")
                log.flush()
                if args.save_samples:
                    names = []
                    if len(rows) == 1:
                        names.append("first_frame.png")
                    if seen["detected"] and "first_detection.png" not in saved:
                        names.append("first_detection.png")
                    if (not seen["detected"] and elapsed is not None
                            and elapsed >= args.start_s+2 and "missing_after_2s.png" not in saved):
                        names.append("missing_after_2s.png")
                    for name in names:
                        if not cv2.imwrite(str(output/name), frame):
                            raise OSError("diagnostic sample image write failed")
                        saved.add(name)
                    if seen["detected"] and seen["min_edge_px"] < smallest_edge:
                        smallest_edge = seen["min_edge_px"]
                        smallest_frame = frame.copy()
        if not rows:
            raise RuntimeError("no frames in selected time window; check start-s and clip duration")
        if smallest_frame is not None:
            if not cv2.imwrite(str(output/"smallest_detected.png"), smallest_frame):
                raise OSError("diagnostic sample image write failed")
            saved.add("smallest_detected.png")
        report["sample_images"] = sorted(saved)
        report["status"] = "completed_window"
        code = 0
    except KeyboardInterrupt:
        report.update(status="interrupted", error="analysis interrupted; partial results retained")
        code = 130
    except Exception as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
    finally:
        processing_seconds = time.monotonic()-started if started is not None else 0
        if cap is not None:
            cap.release()
        report["analysis_wall_seconds"] = processing_seconds
        report["measurements"] = summarize_video(rows, args.phase, processing_seconds, code == 0)
        (output/"summary.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps({"status": report["status"], "summary": str(output/"summary.json"),
                      "measurements": report["measurements"], "flight_ready": False}, indent=2))
    return code
