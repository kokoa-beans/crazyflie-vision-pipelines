"""Read DroidCam MJPEG through the existing iPhone USB tether interface.

No virtual-camera driver, desktop client, audio, drone or cloud connection.
The route and Linux ipheth driver are checked, and the socket is source-bound
to the USB interface address. Exposure timestamps and true frame age are unknown.
"""
from __future__ import annotations

import hashlib
import http.client
import ipaddress
import json
import os
import socket
import time
from datetime import datetime, timezone
from email.message import Message
from pathlib import Path
import subprocess

import cv2
import numpy as np

from .core import CORNER_MODES, Tracker, percentile
from .files import safe_new_directory
from .latest import LatestJPEG, publish_pose


def marker_tracker(corner_mode):
    """Explicit opt-in for experimental refinement; preserve legacy default."""
    if corner_mode == "legacy":
        return Tracker()
    if corner_mode == "scale-aware-v2":
        from .corner_probe import ScaleAwareTracker
        return ScaleAwareTracker()
    if corner_mode in ("fast", "fast-two-windows"):
        from .corner_probe import FastTracker
        return FastTracker(two_windows=corner_mode == "fast-two-windows")
    if corner_mode == "fast-close":
        from .corner_probe import CloseRangeTracker
        return CloseRangeTracker()
    raise ValueError("unknown marker corner mode")


def usb_route(host):
    address = ipaddress.IPv4Address(host)
    if not address.is_private or address.is_loopback:
        raise ValueError("use the private iPhone USB tether gateway address")
    routes = json.loads(subprocess.check_output(
        ["ip", "-j", "-4", "route", "get", str(address)], text=True))
    if len(routes) != 1:
        raise RuntimeError("expected one route to the iPhone")
    route = routes[0]
    device, source = route.get("dev"), route.get("prefsrc")
    if not device or not source or route.get("gateway"):
        raise RuntimeError("iPhone must be directly reachable on its USB tether interface")
    driver_path = Path("/sys/class/net")/device/"device/driver"
    if not driver_path.exists() or driver_path.resolve().name != "ipheth":
        raise RuntimeError("refusing non-iPhone-USB route (ipheth driver required); no Wi-Fi fallback")
    return {"interface": device, "source_address": source, "destination": str(address),
            "driver": "ipheth", "route_checked_at": "connection_start"}


class MultipartJPEG:
    def __init__(self, stream, content_type):
        header = Message()
        header["Content-Type"] = content_type or ""
        if header.get_content_type() != "multipart/x-mixed-replace":
            raise ValueError("expected multipart MJPEG camera response")
        boundary = header.get_param("boundary")
        if not boundary or len(boundary) > 200:
            raise ValueError("missing or invalid MJPEG boundary")
        self.boundary = boundary.encode("ascii")
        # DroidCam advertises a boundary already beginning with '--' and sends
        # it verbatim. Also accept the standard MIME '--' prefix convention.
        self.boundaries = {self.boundary, b"--"+self.boundary}
        self.stream = stream

    def line(self):
        value = self.stream.readline(8193)
        if not value:
            raise EOFError("camera stream closed")
        if len(value) > 8192:
            raise ValueError("MJPEG header line too long")
        return value.rstrip(b"\r\n")

    def frame(self):
        for _ in range(64):
            line = self.line()
            if line in self.boundaries:
                break
            if any(line == b+ b"--" for b in self.boundaries):
                raise EOFError("camera ended multipart stream")
            if line:
                raise ValueError("unexpected data between MJPEG frames")
        else:
            raise ValueError("MJPEG boundary not found")
        fields = {}
        for _ in range(64):
            line = self.line()
            if not line:
                break
            if b":" not in line:
                raise ValueError("invalid MJPEG part header")
            name, value = line.split(b":", 1)
            key = name.strip().lower()
            if key in fields:
                raise ValueError("duplicate MJPEG part header")
            fields[key] = value.strip()
        else:
            raise ValueError("too many MJPEG part headers")
        if fields.get(b"content-type", b"").lower() != b"image/jpeg":
            raise ValueError("camera part is not JPEG")
        try:
            size = int(fields[b"content-length"])
        except (KeyError, ValueError):
            raise ValueError("camera JPEG has no valid Content-Length") from None
        if not 4 <= size <= 16*1024*1024:
            raise ValueError("camera JPEG length outside limits")
        raw = self.stream.read(size)
        if not raw:
            raise EOFError("incomplete camera JPEG")
        if len(raw) < size:
            # Buffered HTTP reads usually return the whole payload. Assemble
            # only short reads so complete frames go straight to the decoder.
            data = bytearray(raw)
            while len(data) < size:
                block = self.stream.read(size-len(data))
                if not block:
                    raise EOFError("incomplete camera JPEG")
                data.extend(block)
            raw = bytes(data)
        if not raw.startswith(b"\xff\xd8") or not raw.endswith(b"\xff\xd9"):
            raise ValueError("invalid JPEG boundary markers")
        return raw


def stream_usb(args):
    output = safe_new_directory(args.output)
    mode = getattr(args, "receive_mode", "latest")
    max_host_age = getattr(args, "max_host_frame_age_ms", 200)
    opencv_threads = getattr(args, "opencv_threads", 1)
    grayscale_decode = getattr(args, "grayscale_decode", False)
    decode_mode = cv2.IMREAD_GRAYSCALE if grayscale_decode else cv2.IMREAD_COLOR
    corner_mode = getattr(args, "corner_mode", "legacy")
    underside_angles = getattr(args, "underside_angles", False)
    bench_preview = getattr(args, "bench_preview", False)
    preview_path = None
    angle_reference = None
    report = {"schema_version": "iphone-usb-stream.v1", "status": "started",
              "created_utc": datetime.now(timezone.utc).isoformat(),
              "transport": "HTTP MJPEG over source-bound iPhone USB tether interface",
              "host": args.host, "port": args.port,
              "requested_dimensions": [args.width, args.height], "requested_seconds": args.seconds,
              "receive_mode": mode, "max_host_frame_age_ms": max_host_age,
              "marker_corner_mode": corner_mode, "jpeg_decode_mode": "grayscale" if grayscale_decode else "color",
              "audio_requested": False, "virtual_camera_driver_used": False,
              "desktop_camera_client_used": False, "marker_tracking_enabled": args.track_marker,
              "frames": 0, "exposure_time_known": False, "end_to_end_latency_ms": None,
              "flight_ready": False, "warnings": [], "host_stale_frames_skipped": 0}
    report.update(save_frame_every_s=args.save_frame_every, periodic_frames_saved=0,
                  saved_frame_format="original received JPEG, without overlays or re-encoding",
                  analysis_rotation_clockwise_deg=args.rotate)
    connection = response = receiver = estimator = quality_tracker = flex_estimator = None
    pose_reader = pose_writer = None
    arrivals, processing_ms, sizes, hashes = [], [], [], set()
    queue_ms, residence_ms, consumer_wait_ms = [], [], []
    quality_counts = {"position_eligible_frames": 0, "orientation_eligible_frames": 0,
                      "orientation_continuity_only_frames": 0}
    marker_hits = 0
    window = "iPhone USB camera - Q stops"
    pose_window = "Marker 3D estimate - camera coordinates"
    code = 1

    def should_stop_preview():
        key = cv2.waitKey(1) & 255
        return (key in (27, ord('q'), ord('Q'))
                or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1
                or (estimator and cv2.getWindowProperty(pose_window, cv2.WND_PROP_VISIBLE) < 1))

    def clear_pose_display():
        if quality_tracker:
            quality_tracker.reset()
        if args.preview:
            canvas = np.zeros((540, 960, 3), np.uint8)
            cv2.putText(canvas, "Waiting for current video; pose cleared", (20, 80),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 210, 255), 1)
            cv2.imshow(window, canvas)
            if estimator:
                from .pose import render_pose_view
                cv2.imshow(pose_window, render_pose_view({"translation_m": None, "status": "waiting_for_video"}))

    try:
        if mode not in ("latest", "sequential") or not np.isfinite(max_host_age) or max_host_age <= 0:
            raise ValueError("invalid receive mode or host frame age limit")
        if corner_mode not in CORNER_MODES or (corner_mode != "legacy" and not args.track_marker):
            raise ValueError("experimental corner mode requires marker tracking")
        if getattr(args, "calibration", None):
            from .pose import PoseEstimator
            from .pose_quality import PoseQuality
            if args.rotate != 0 or not args.track_marker:
                raise ValueError("pose requires original orientation and marker tracking")
            estimator = PoseEstimator(args.calibration, args.marker_mm,
                                      args.pose_min_edge_px, args.pose_max_error_px)
            quality_tracker = PoseQuality(max_host_age_ms=max_host_age)
            if estimator.size != (args.width, args.height):
                raise ValueError("requested image size must match calibration")
            report["pose_configuration"] = estimator.metadata
            report["pose_quality_configuration"] = quality_tracker.metadata()
        pose_fds = getattr(args, "pose_feed_fds", None)
        if pose_fds is not None:
            if estimator is None:
                raise ValueError("pose delivery requires a calibrated pose estimator")
            pose_reader, pose_writer = pose_fds
            report.update(pose_feed_published=0, pose_feed_superseded=0)
        if getattr(args, "flex_preview", False):
            if estimator is None or bench_preview:
                raise ValueError("flex preview requires a camera-only capture with calibration")
            from .flex_pose import FlexPosePreview
            flex_estimator = FlexPosePreview(estimator)
            report["flex_preview_enabled"] = True
        if bench_preview and not underside_angles:
            raise ValueError("bench preview needs --underside-angles and camera calibration")
        if underside_angles:
            if estimator is None:
                raise ValueError("underside angles require a calibrated pose estimator")
            from .pose import relative_body_angles_deg, underside_body_in_camera
            report["underside_angle_reference_capture_index"] = None
        if args.preview and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            raise RuntimeError("no desktop display; omit --preview for a receive-only benchmark")
        if args.preview:
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(window, 960, 540)
            if estimator:
                cv2.namedWindow(pose_window, cv2.WINDOW_NORMAL)
        route = usb_route(args.host)
        report["usb_route"] = route
        connection = http.client.HTTPConnection(args.host, args.port, timeout=5,
                         source_address=(route["source_address"], 0))
        endpoint = f"/video/{args.width}x{args.height}"
        report["endpoint"] = endpoint
        connection.request("GET", endpoint, headers={"Accept": "multipart/x-mixed-replace", "Connection": "close"})
        # getresponse may detach/close the connection's ownership for a response
        # marked Connection: close. Retain the actual socket for read cancellation.
        stream_socket = connection.sock
        response = connection.getresponse()
        report["http_status"] = response.status
        if response.status != 200:
            raise RuntimeError(f"DroidCam returned HTTP {response.status}")
        reader = MultipartJPEG(response, response.getheader("Content-Type"))
        tracker = marker_tracker(corner_mode) if args.track_marker else None
        cv2.setNumThreads(opencv_threads)
        report["opencv_threads"] = cv2.getNumThreads()
        began = time.monotonic()
        report["first_frame_wait_started_monotonic_s"] = began
        if mode == "latest":
            def interrupt_read():
                if stream_socket is not None:
                    try:
                        stream_socket.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass
            receiver = LatestJPEG(reader, interrupt_read).start()
        next_sample_s, last_received = 0., began
        next_preview_s = began
        if bench_preview:
            from .preview_snapshot import PREVIEW_FILENAME, PREVIEW_PERIOD_S, write_preview_snapshot
            preview_path = output / PREVIEW_FILENAME
        if args.save_frame_every:
            (output/"samples").mkdir()
        with (output/"frames.jsonl").open("x") as log, (output/"host_rejections.jsonl").open("x") as rejected:
            while args.seconds == 0 or time.monotonic()-began < args.seconds:
                waiting_started = time.monotonic()
                if receiver:
                    packet = receiver.take(timeout=.1)
                    if packet is None:
                        now = time.monotonic()
                        if not arrivals or now-last_received > max_host_age/1000:
                            clear_pose_display()
                        if now-last_received > 5:
                            raise TimeoutError("no new complete JPEG for five seconds")
                        if args.preview and should_stop_preview():
                            report["stop_reason"] = "operator_preview_stop"
                            break
                        continue
                    raw, started, received = packet.payload, packet.read_started_s, packet.received_s
                    capture_index = packet.index
                else:
                    started = time.monotonic()
                    raw = reader.frame()
                    received = time.monotonic()
                    capture_index = report["frames"]+report["host_stale_frames_skipped"]
                processing_started = time.monotonic()
                last_received = received
                age_at_take = (processing_started-received)*1000
                if age_at_take > max_host_age:
                    report["host_stale_frames_skipped"] += 1
                    rejected.write(json.dumps({"capture_index": capture_index, "host_payload_received_s": received,
                                               "host_residence_ms": age_at_take, "reason": "host_queue_age_limit"})+"\n")
                    rejected.flush()
                    clear_pose_display()
                    if args.preview and should_stop_preview():
                        report["stop_reason"] = "operator_preview_stop"
                        break
                    continue
                decode_started = time.perf_counter()
                image = cv2.imdecode(np.frombuffer(raw, np.uint8), decode_mode)
                if image is None:
                    raise ValueError("JPEG could not be decoded")
                source_dimensions = [image.shape[1], image.shape[0]]
                if args.rotate == 90:
                    image = cv2.rotate(image, cv2.ROTATE_90_CLOCKWISE)
                elif args.rotate == 180:
                    image = cv2.rotate(image, cv2.ROTATE_180)
                elif args.rotate == 270:
                    image = cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE)
                decoded = time.perf_counter()
                observation = tracker.observe(image) if tracker is not None else None
                detected = time.perf_counter()
                pose = estimator.estimate(observation, source_dimensions) if estimator else None
                flex_pose = None
                if (flex_estimator is not None and
                        flex_estimator.can_refine(observation, pose)):
                    gray = image if grayscale_decode else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                    flex_pose = flex_estimator.estimate(gray, observation, pose)
                processed = time.perf_counter()
                done = time.monotonic()
                host_age = (done-received)*1000
                quality = quality_tracker.update(pose, received, host_age) if quality_tracker else None
                dimensions = [image.shape[1], image.shape[0]]
                if report["frames"] == 0:
                    report["actual_decoded_dimensions"] = dimensions
                    report["first_frame_wait_ms"] = (received-began)*1000
                    if dimensions != [args.width, args.height]:
                        report["warnings"].append("actual stream dimensions differ from request")
                elif dimensions != report["actual_decoded_dimensions"]:
                    raise RuntimeError("stream dimensions changed mid-session")
                digest = hashlib.sha256(raw).hexdigest()
                if pose_writer is not None:
                    # Publish the fields the controller consumes before GUI and disk work.
                    report["pose_feed_superseded"] += publish_pose(pose_writer, pose_reader, {
                        "capture_index": capture_index, "jpeg_sha256": digest,
                        "host_payload_received_s": received, "host_processing_finished_s": done,
                        "marker": {"detected": observation["detected"]},
                        "pose": {"candidates": pose.get("candidates", [])}, "pose_quality": quality,
                    })
                    report["pose_feed_published"] += 1
                if quality:
                    quality_counts["position_eligible_frames"] += quality["position_eligible"]
                    quality_counts["orientation_eligible_frames"] += quality["orientation_eligible"]
                    quality_counts["orientation_continuity_only_frames"] += quality["orientation_status"] == "continuity_only"
                angles = None
                if underside_angles and quality["orientation_eligible"]:
                    candidate = quality["orientation_candidate"]
                    current = underside_body_in_camera(candidate["rotation_vector_rad"])
                    if angle_reference is None and quality["orientation_status"] == "unambiguous_image":
                        angle_reference = current
                        report["underside_angle_reference_capture_index"] = capture_index
                    if angle_reference is not None:
                        angles = relative_body_angles_deg(angle_reference, current)
                if report["frames"] == 0 and args.save_first_frame:
                    if not cv2.imwrite(str(output/"first-frame.png"), image):
                        raise OSError("could not save verification image")
                hashes.add(digest)
                elapsed = received-(arrivals[0] if arrivals else received)
                sample_path = None
                if args.save_frame_every and elapsed >= next_sample_s:
                    sample_path = f"samples/frame-{report['frames']:08d}.jpg"
                    with (output/sample_path).open("xb") as sample:
                        sample.write(raw)
                    report["periodic_frames_saved"] += 1
                    next_sample_s = elapsed+args.save_frame_every
                wait_ms = (processing_started-waiting_started)*1000
                row = {"index": report["frames"], "capture_index": capture_index,
                       "jpeg_bytes": len(raw), "jpeg_sha256": digest,
                       "host_read_started_s": started, "host_payload_received_s": received,
                       "host_processing_started_s": processing_started, "host_processing_finished_s": done,
                       "host_queue_age_ms": age_at_take, "host_residence_at_processing_end_ms": host_age,
                       "consumer_wait_ms": wait_ms, "host_residence_eligible": host_age <= max_host_age,
                       "decode_and_detect_ms": (done-processing_started)*1000,
                       "jpeg_decode_and_rotate_ms": (decoded-decode_started)*1000,
                       "marker_detection_ms": (detected-decoded)*1000 if tracker else None,
                       "pose_estimation_ms": (processed-detected)*1000 if estimator else None,
                       "read_wait_ms": (received-started)*1000,
                       "dimensions": dimensions, "source_dimensions": source_dimensions,
                       "stream_elapsed_s": elapsed, "saved_frame": sample_path, "marker": observation,
                       "device_frame_id": None, "exposure_host_s": None}
                if estimator:
                    row.update(pose=pose, pose_quality=quality)
                if flex_estimator is not None:
                    row["flex_preview"] = flex_pose
                if underside_angles:
                    row["underside_angles_deg"] = angles
                log.write(json.dumps(row, allow_nan=False)+"\n")
                log.flush()
                arrivals.append(received)
                processing_ms.append((done-processing_started)*1000)
                queue_ms.append(age_at_take)
                residence_ms.append(host_age)
                consumer_wait_ms.append(wait_ms)
                sizes.append(len(raw))
                marker_hits += bool(observation and observation["detected"])
                report["frames"] += 1
                if bench_preview and received >= next_preview_s:
                    next_preview_s = received + PREVIEW_PERIOD_S
                    try:
                        write_preview_snapshot(preview_path, image, row)
                    except (OSError, cv2.error) as error:
                        bench_preview = False
                        report["warnings"].append(f"bench camera preview unavailable: {error}")
                if report["frames"] % 30 == 0:
                    print(f"Processed={report['frames']} capture_index={capture_index} queue={age_at_take:.1f}ms", flush=True)
                if args.preview:
                    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if grayscale_decode else image.copy()
                    if observation and observation["corners_px"]:
                        points = np.asarray(observation["corners_px"], dtype=np.int32).reshape(-1, 1, 2)
                        cv2.polylines(canvas, [points], True, (0, 255, 0), 2)
                    cv2.putText(canvas, f"t={elapsed:.1f}s | {mode} | host age {host_age:.0f} ms | sensor age unknown | Q stops",
                                (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 0), 2)
                    if estimator:
                        from .pose import draw_pose_overlay, render_pose_view
                        from .pose_quality import display_pose
                        display = display_pose(pose, quality)
                        if underside_angles:
                            display["underside_angles_deg"] = angles
                        draw_pose_overlay(canvas, display, estimator)
                        if flex_pose and flex_pose["status"] == "preview_estimate" and host_age <= max_host_age:
                            x, y, z = (100 * value for value in flex_pose["translation_m"])
                            cv2.putText(canvas, f"Bent-tag preview only: X {x:+.1f} Y {y:+.1f} Z {z:.1f} cm",
                                        (12, 232), cv2.FONT_HERSHEY_SIMPLEX, .75, (0, 220, 255), 2)
                        cv2.imshow(pose_window, render_pose_view(display))
                    cv2.imshow(window, canvas)
                    if should_stop_preview():
                        report["stop_reason"] = "operator_preview_stop"
                        break
        if not arrivals:
            raise RuntimeError("no video frame processed")
        report["status"] = "completed"
        report["route_after_capture"] = usb_route(args.host)
        code = 0
    except KeyboardInterrupt:
        report.update(status="interrupted", error="operator interrupt; partial data retained")
        code = 130
    except Exception as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
    finally:
        if pose_writer is not None:
            os.close(pose_writer)
        if pose_reader is not None:
            os.close(pose_reader)
        if receiver is not None:
            try:
                receiver.stop()
            except Exception as error:
                report.update(status="failed", error=f"receiver shutdown: {error}")
                code = 1
            snapshot = receiver.snapshot()
            capture_gaps = snapshot.pop("capture_receive_gaps_ms")
            report.update(snapshot)
            report.update(capture_receive_gap_p95_ms=percentile(capture_gaps, 95),
                          capture_max_receive_gap_ms=max(capture_gaps) if capture_gaps else None)
            if snapshot["capture_error"] and report["status"] == "completed":
                report.update(status="failed", error="receiver failed: "+snapshot["capture_error"])
                code = 1
        if response is not None and (receiver is None or not receiver.thread.is_alive()):
            response.close()
        if connection is not None:
            connection.close()
        if args.preview:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        if preview_path is not None:
            try:
                preview_path.unlink(missing_ok=True)
                preview_path.with_suffix('.tmp').unlink(missing_ok=True)
            except OSError as error:
                report['warnings'].append(f'could not clear the bench preview: {error}')
        span = arrivals[-1]-arrivals[0] if len(arrivals) > 1 else 0
        gaps = [(b-a)*1000 for a, b in zip(arrivals, arrivals[1:])]
        fps = (len(arrivals)-1)/span if span > 0 else None
        report.update(received_fps=fps, processed_fps=fps,
                      receive_gap_p95_ms=percentile(gaps, 95),
                      max_receive_gap_ms=max(gaps) if gaps else None,
                      decode_and_detect_p95_ms=percentile(processing_ms, 95),
                      host_queue_age_p95_ms=percentile(queue_ms, 95),
                      host_residence_at_processing_end_p95_ms=percentile(residence_ms, 95),
                      consumer_wait_p95_ms=percentile(consumer_wait_ms, 95),
                      jpeg_bytes_median=percentile(sizes, 50), unique_jpeg_payloads=len(hashes),
                      marker_unique_detection_fraction=marker_hits/len(arrivals) if arrivals and args.track_marker else None,
                      sensor_frame_drops=None,
                      timing_scope="received_fps is processed sample cadence; capture_received_fps is continuous JPEG receipt cadence; neither proves exposure rate or end-to-end latency")
        if estimator:
            report.update(quality_counts)
        (output/"summary.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2), flush=True)
    return code
