"""Offline camera calibration and camera-relative marker pose. No aircraft API."""
from __future__ import annotations

import hashlib
import json
import math
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from .core import Tracker
from .files import safe_new_directory


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False)+"\n")


def calibration_target(output):
    """9x6 INNER corners, 10x7 square cells; white margin outside the board."""
    output = safe_new_directory(output)
    cell, margin = 100, 100
    image = np.full((7*cell+2*margin, 10*cell+2*margin), 255, np.uint8)
    for y in range(7):
        for x in range(10):
            if (x+y) % 2 == 0:
                image[margin+y*cell:margin+(y+1)*cell,
                      margin+x*cell:margin+(x+1)*cell] = 0
    if not cv2.imwrite(str(output/"checkerboard-9x6.png"), image):
        raise OSError("could not write calibration target")
    write_json(output/"target.json", {
        "inner_corners": [9, 6], "square_cells": [10, 7],
        "square_pixels": cell, "scope": "intrinsic calibration; square physical size not required",
        "instructions": "Display flat and uncropped, preserving aspect ratio. No scene overlays."})
    print(output/"checkerboard-9x6.png")
    return 0


def session_samples(session):
    """Read only original, hash-checked samples from a completed USB capture."""
    root = Path(session).resolve()
    summary = json.loads((root/"summary.json").read_text())
    if summary.get("schema_version") != "iphone-usb-stream.v1" or summary.get("status") != "completed":
        raise ValueError("use a completed USB capture; failed/interrupted captures are not calibration evidence")
    rows = [json.loads(line) for line in (root/"frames.jsonl").read_text().splitlines()]
    if len(rows) != summary.get("frames"):
        raise ValueError("frame-log count disagrees with session summary")
    for row in rows:
        if not row.get("saved_frame"):
            continue
        path = (root/row["saved_frame"]).resolve()
        if root not in path.parents:
            raise ValueError("sample path escapes capture directory")
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != row.get("jpeg_sha256"):
            raise ValueError("saved sample checksum mismatch")
        image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("saved JPEG cannot be decoded")
        dimensions = [image.shape[1], image.shape[0]]
        if dimensions != row.get("source_dimensions", row["dimensions"]):
            raise ValueError("saved source dimensions disagree with frame log")
        yield row, image


def board_points(columns=9, rows=6):
    points = np.zeros((columns*rows, 3), np.float32)
    points[:, :2] = np.mgrid[0:columns, 0:rows].T.reshape(-1, 2)
    return points


def projection_error(objects, corners, rotation, translation, matrix, distortion):
    projected = cv2.projectPoints(objects, rotation, translation, matrix, distortion)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((projected-np.asarray(corners).reshape(-1, 2))**2, axis=1))))


def fit_calibration(corner_sets, image_size):
    """Screen a provisional calibration; fitting error is not metric accuracy."""
    if len(corner_sets) < 15:
        raise ValueError("need at least 15 distinct complete checkerboard views")
    size = tuple(map(int, image_size))
    objects = board_points()
    corners = [np.asarray(c, np.float32).reshape(-1, 1, 2) for c in corner_sets]
    if any(c.shape != (54, 1, 2) or not np.isfinite(c).all() for c in corners):
        raise ValueError("each view needs 54 finite checkerboard corners")
    test = [i for i in range(len(corners)) if i % 5 == 4]
    train = [i for i in range(len(corners)) if i not in test]
    rms, matrix, distortion, rotations, translations = cv2.calibrateCamera(
        [objects]*len(train), [corners[i] for i in train], size, None, None,
        flags=cv2.CALIB_FIX_K3)
    initial_rms = float(rms)
    # Screen whole training views, never held-out views. Keep the original split
    # fixed so refitting cannot select an easier validation set.
    initial_errors = [projection_error(objects, corners[i], r, t, matrix, distortion)
                      for i, r, t in zip(train, rotations, translations)]
    excluded = [i for i, error in zip(train, initial_errors) if error > 2]
    if excluded:
        retained = [i for i in train if i not in excluded]
        if len(excluded)*3 > len(train) or len(retained) < 12:
            raise ValueError("too many poorly fitted training views; capture sharper checkerboard views")
        train = retained
        rms, matrix, distortion, rotations, translations = cv2.calibrateCamera(
            [objects]*len(train), [corners[i] for i in train], size, None, None,
            flags=cv2.CALIB_FIX_K3)
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all() or not math.isfinite(rms):
        raise ValueError("calibration produced nonfinite parameters; capture more varied views")
    check_errors = []
    for i in test:
        ok, rotation, translation = cv2.solvePnP(objects, corners[i], matrix, distortion)
        if not ok:
            raise ValueError("held-out checkerboard pose could not be fitted")
        check_errors.append(projection_error(objects, corners[i], rotation, translation, matrix, distortion))
    centers = np.asarray([c.reshape(-1, 2).mean(axis=0) for c in corners])
    span = np.ptp(centers, axis=0)/np.asarray(size)
    all_corners = np.concatenate(corners).reshape(-1, 2)
    coverage = cv2.contourArea(cv2.convexHull(all_corners))/(size[0]*size[1])
    normals = [cv2.Rodrigues(r)[0][:, 2] for r in rotations]
    angle = max(math.degrees(math.acos(float(np.clip(np.dot(a, b), -1, 1))))
                for a in normals for b in normals)
    reasons = []
    if rms > 1.5 or max(check_errors) > 2:
        reasons.append("large training or held-out reprojection error")
    if span[0] < .15 or span[1] < .15 or coverage < .2:
        reasons.append("insufficient image coverage; move board toward image edges")
    if angle < 15:
        reasons.append("insufficient out-of-plane tilt diversity")
    if not (.2*max(size) < matrix[0, 0] < 5*max(size)
            and .2*max(size) < matrix[1, 1] < 5*max(size)
            and 0 < matrix[0, 2] < size[0] and 0 < matrix[1, 2] < size[1]):
        reasons.append("implausible intrinsic parameters")
    return {"schema_version": "camera-calibration.v1", "status": "rejected" if reasons else "provisional",
            "usable_for_preview": not reasons, "flight_ready": False,
            "image_size": list(size), "camera_matrix": matrix.tolist(),
            "distortion_coefficients": distortion.reshape(-1).tolist(),
            "model": "OpenCV pinhole; k1,k2,p1,p2 fitted; k3 fixed to zero",
            "training_views": len(train), "held_out_views": len(test),
            "training_view_indices": train, "held_out_view_indices": test,
            "excluded_training_view_indices": excluded,
            "training_view_outlier_threshold_px": 2,
            "initial_training_rms_px": initial_rms,
            "training_rms_px": float(rms), "held_out_errors_px": check_errors,
            "center_span_fraction": span.tolist(), "corner_coverage_fraction": coverage,
            "max_board_normal_separation_deg": angle, "rejection_reasons": reasons,
            "metric_accuracy_validated": False,
            "limits": "Screening thresholds are heuristics. Low reprojection error does not prove metric accuracy."}


def calibrate_camera(args):
    output = safe_new_directory(args.output)
    report = {"status": "started", "source_session": str(Path(args.session).resolve()),
              "camera_settings_label": args.camera_label, "flight_ready": False, "views": []}
    code = 1
    try:
        cv2.setNumThreads(1)
        corners, size, hashes = [], None, set()
        for row, image in session_samples(args.session):
            current_size = (image.shape[1], image.shape[0])
            if size is not None and current_size != size:
                raise ValueError("camera dimensions changed during calibration capture")
            size = current_size
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            ok, points = cv2.findChessboardCorners(gray, (9, 6), flags=(
                cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK))
            reason = "board_not_found"
            if ok:
                points = cv2.cornerSubPix(gray, points, (5, 5), (-1, -1),
                                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, .001))
                similar = any(np.sqrt(np.mean((points-c)**2)) < 5 for c in corners)
                if row["jpeg_sha256"] not in hashes and not similar:
                    corners.append(points)
                    reason = "accepted"
                else:
                    reason = "duplicate_or_nearly_identical_view"
            hashes.add(row["jpeg_sha256"])
            report["views"].append({"index": row["index"], "sample": row["saved_frame"], "result": reason})
            if len(report["views"]) % 10 == 0:
                print(f"Calibration samples checked: {len(report['views'])}; distinct complete boards: {len(corners)}", flush=True)
        write_json(output/"corners.json", {"image_size": list(size) if size else None,
                   "corners": [c.reshape(-1, 2).tolist() for c in corners],
                   "accepted_source_indices": [v["index"] for v in report["views"] if v["result"] == "accepted"]})
        calibration = fit_calibration(corners, size)
        calibration.update(created_utc=datetime.now(timezone.utc).isoformat(),
                           camera_settings_label=args.camera_label, source_session=report["source_session"],
                           source_summary_sha256=hashlib.sha256((Path(args.session)/"summary.json").read_bytes()).hexdigest(),
                           source_frame_log_sha256=hashlib.sha256((Path(args.session)/"frames.jsonl").read_bytes()).hexdigest(),
                           target="9x6 inner-corner flat checkerboard; arbitrary square units")
        write_json(output/"calibration.json", calibration)
        report.update(status=calibration["status"], accepted_views=len(corners),
                      training_rms_px=calibration["training_rms_px"],
                      rejection_reasons=calibration["rejection_reasons"])
        code = 0 if calibration["usable_for_preview"] else 2
    except Exception as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
    write_json(output/"summary.json", report)
    print(json.dumps(report, indent=2))
    return code


def load_preview_calibration(calibration_path):
    raw = Path(calibration_path).read_bytes()
    profile = json.loads(raw)
    if profile.get("schema_version") != "camera-calibration.v1" or not profile.get("usable_for_preview"):
        raise ValueError("need a calibration that passed screening for provisional preview")
    matrix = np.asarray(profile["camera_matrix"], np.float64)
    distortion = np.asarray(profile["distortion_coefficients"], np.float64)
    size = tuple(profile["image_size"])
    if (matrix.shape != (3, 3) or distortion.shape not in [(4,), (5,), (8,), (12,), (14,)]
            or not np.isfinite(matrix).all() or not np.isfinite(distortion).all()
            or len(size) != 2 or any(not isinstance(v, int) or v <= 0 for v in size)
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0
            or not np.allclose(matrix[2], [0, 0, 1])):
        raise ValueError("invalid calibration matrix, distortion, or dimensions")
    return matrix, distortion, size, {
        "calibration_sha256": hashlib.sha256(raw).hexdigest(),
        "camera_settings_label": profile.get("camera_settings_label"),
    }


class PoseEstimator:
    def __init__(self, calibration_path, marker_mm, min_edge_px=30, max_error_px=2):
        self.matrix, self.distortion, self.size, calibration_metadata = load_preview_calibration(calibration_path)
        if any(not math.isfinite(v) or v <= 0 for v in (marker_mm, min_edge_px, max_error_px)):
            raise ValueError("marker size and pose screening thresholds must be finite and positive")
        self.marker_m = marker_mm/1000
        h = self.marker_m/2
        # Required IPPE_SQUARE order, matching ArUco's logical TL, TR, BR, BL.
        self.objects = np.asarray([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
        self.min_edge_px, self.max_error_px = min_edge_px, max_error_px
        self.metadata = {**calibration_metadata,
                         "marker_black_side_m": self.marker_m, "image_size": list(self.size),
                         "frame": "OpenCV camera: X right, Y down, Z forward; marker center; metres",
                         "metric_accuracy_validated": False, "valid_for_control": False,
                         "min_edge_px": min_edge_px, "max_error_px": max_error_px}

    def estimate(self, observation, image_size):
        if tuple(image_size) != self.size:
            raise ValueError("image dimensions differ from calibration; scaling/rotation is not inferred")
        result = {"status": "missing_marker", "translation_m": None, "valid_for_control": False,
                  "exposure_time_known": False, "warnings": []}
        if observation["target_count"] != 1:
            result["status"] = "ambiguous_marker" if observation["target_count"] > 1 else "missing_marker"
            return result
        points = np.asarray(observation["corners_px"], np.float64).reshape(4, 2)
        if not np.isfinite(points).all() or abs(cv2.contourArea(points.astype(np.float32))) < 1:
            result["status"] = "invalid_corners"
            return result
        _, rotations, translations, _ = cv2.solvePnPGeneric(
            self.objects, points, self.matrix, self.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        for rotation, translation in zip(rotations, translations):
            rotation = np.asarray(rotation).reshape(3)
            translation = np.asarray(translation).reshape(3)
            if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
                continue
            matrix = cv2.Rodrigues(rotation)[0]
            if np.min((matrix@self.objects.T).T[:, 2]+translation[2]) <= 0:
                continue
            error = projection_error(self.objects, points, rotation, translation, self.matrix, self.distortion)
            if math.isfinite(error):
                candidates.append({"translation_m": translation.tolist(), "rotation_vector_rad": rotation.tolist(),
                                   "reprojection_rms_px": error})
        candidates.sort(key=lambda x: x["reprojection_rms_px"])
        if not candidates:
            result["status"] = "no_physical_pose"
            return result
        best = candidates[0]
        result.update(best, status="provisional_estimate", candidates=candidates,
                      depth_m=best["translation_m"][2], range_m=float(np.linalg.norm(best["translation_m"])))
        if observation["min_edge_px"] < self.min_edge_px:
            result["warnings"].append("marker_too_small")
        if best["reprojection_rms_px"] > self.max_error_px:
            result["warnings"].append("large_reprojection_error")
        ambiguous = len(candidates) > 1 and candidates[1]["reprojection_rms_px"]-best["reprojection_rms_px"] < .25
        result["orientation_ambiguous"] = ambiguous
        if ambiguous:
            result["warnings"].append("planar_pose_ambiguity")
        result["passes_geometric_screen"] = not result["warnings"]
        return result


def underside_body_in_camera(rotation_vector):
    """Convert a printed face pointing down, with its top edge toward the nose."""
    # Body forward = tag up, body left = tag right, body up = inward tag normal.
    tag_from_body = np.array(((0, 1, 0), (1, 0, 0), (0, 0, -1)))
    return cv2.Rodrigues(np.asarray(rotation_vector))[0] @ tag_from_body


def relative_body_angles_deg(reference, current):
    """ZYX angles from the fixed start pose, with positive pitch nose-up."""
    rotation = reference.T @ current
    horizontal = math.hypot(rotation[0, 0], rotation[1, 0])
    pitch = math.degrees(math.atan2(rotation[2, 0], horizontal))
    if horizontal < 1e-6:
        return dict(yaw=None, pitch=pitch, roll=None)
    return dict(yaw=math.degrees(math.atan2(rotation[1, 0], rotation[0, 0])),
                pitch=pitch,
                roll=math.degrees(math.atan2(rotation[2, 1], rotation[2, 2])))


def draw_pose_overlay(image, pose, estimator):
    text = "Pose: "+pose["status"]
    if pose["translation_m"] is not None:
        x, y, z = pose["translation_m"]
        text = f"Camera XYZ: {x:+.3f}, {y:+.3f}, {z:+.3f} m | fit {pose['reprojection_rms_px']:.2f} px"
        if pose.get("rotation_vector_rad") is not None:
            cv2.drawFrameAxes(image, estimator.matrix, estimator.distortion,
                              np.asarray(pose["rotation_vector_rad"]),
                              np.asarray(pose.get("orientation_axis_translation_m", pose["translation_m"])),
                              estimator.marker_m*.6, 2)
    lines = [text, "Estimate only | camera X right, Y down, Z forward | image age unknown"]
    if pose["warnings"]:
        lines.append("Warning: "+", ".join(pose["warnings"]))
    if pose.get("orientation_quality_status"):
        lines.append("Orientation: "+pose["orientation_quality_status"])
    if "underside_angles_deg" in pose:
        angles = pose["underside_angles_deg"]
        if angles is None:
            lines.append("Yaw / pitch / roll relative to start: unavailable")
        else:
            values = [f"{angle.capitalize()} {value:+.1f} deg" if value is not None else f"{angle.capitalize()} n/a"
                      for angle, value in angles.items()]
            lines.append(" | ".join(values) + " | relative to start")
    for i, line in enumerate(lines):
        cv2.putText(image, line, (12, 66+32*i), cv2.FONT_HERSHEY_SIMPLEX, .75, (0, 0, 0), 4)
        cv2.putText(image, line, (12, 66+32*i), cv2.FONT_HERSHEY_SIMPLEX, .75, (0, 220, 255), 1)


def render_pose_view(pose):
    """Isometric position plot plus a centered, enlarged orientation view."""
    canvas = np.full((600, 960, 3), 24, np.uint8)
    view = np.asarray([[.866, 0, -.5], [-.25, .866, -.433]])
    colors = [(70, 70, 255), (90, 235, 90), (255, 170, 60)]

    def label(text, x, y, color=(220, 220, 220), scale=.55):
        cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    def project(point, center, scale):
        return tuple(np.rint(np.asarray(center)+view@np.asarray(point)*scale).astype(int))

    label("Camera-relative position", 20, 32)
    label("Orientation (centered and enlarged)", 510, 32)
    label("Red X | Green Y | Blue Z", 510, 60)
    label("XYZ is the MARKER center, not the drone body center.", 20, 535)
    label("Depth = camera Z. Range = straight-line camera distance.", 20, 558)
    label("Provisional | no aircraft link | exposure time / frame age unknown", 20, 585, (0, 210, 255))
    if pose["translation_m"] is None:
        label("No current pose: "+pose["status"], 30, 245, (0, 210, 255))
        if pose.get("warnings"):
            label(", ".join(pose["warnings"][:2]), 30, 280, (0, 210, 255), scale=.5)
        return canvas
    translation = np.asarray(pose["translation_m"])
    rotation = (cv2.Rodrigues(np.asarray(pose["rotation_vector_rad"]))[0]
                if pose.get("rotation_vector_rad") is not None else None)
    extent = max(2, math.ceil(float(np.linalg.norm(translation))))
    scale, center = 150/extent, (255, 270)
    label(f"Grid / axes extent: {extent} m (auto scale)", 20, 60)
    for axis in range(3):
        end = np.zeros(3)
        end[axis] = extent
        a, b = project(np.zeros(3), center, scale), project(end, center, scale)
        cv2.arrowedLine(canvas, a, b, colors[axis], 2, tipLength=.06)
        label("XYZ"[axis], b[0]+4, b[1], colors[axis])
    for x in range(-extent, extent+1):
        cv2.line(canvas, project([x, 0, 0], center, scale),
                 project([x, 0, extent], center, scale), (55, 55, 55), 1)
    for z in range(extent+1):
        cv2.line(canvas, project([-extent, 0, z], center, scale),
                 project([extent, 0, z], center, scale), (55, 55, 55), 1)
    point = project(translation, center, scale)
    cv2.line(canvas, center, point, (0, 210, 255), 2)
    cv2.circle(canvas, point, 6, (0, 210, 255), -1)
    label(f"X {translation[0]:+.3f} m   Y {translation[1]:+.3f} m   Z {translation[2]:+.3f} m", 20, 435)
    label(f"Range {pose['range_m']:.3f} m | fit {pose['reprojection_rms_px']:.3f} px", 20, 464)
    origin, orientation_scale = (735, 265), 80
    square = np.asarray([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]])
    if rotation is not None:
        polygon = np.asarray([project(rotation@p, origin, orientation_scale) for p in square], np.int32)
        cv2.fillConvexPoly(canvas, polygon, (105, 105, 105), cv2.LINE_AA)
        cv2.polylines(canvas, [polygon], True, (240, 240, 240), 2, cv2.LINE_AA)
        cv2.circle(canvas, tuple(polygon[0]), 5, (240, 240, 240), -1)
        for axis in range(3):
            end = project(rotation[:, axis]*1.8, origin, orientation_scale)
            cv2.arrowedLine(canvas, origin, end, colors[axis], 3, tipLength=.1)
            label("XYZ"[axis], end[0]+5, end[1], colors[axis])
    else:
        label("Orientation uncertain", 610, 265, (0, 210, 255))
    label(pose.get("orientation_quality_status", "Dot: marker top-left corner"), 510, 435, scale=.46)
    if pose["warnings"]:
        for i, warning in enumerate(pose["warnings"][:3]):
            label(warning, 510, 465+22*i, (0, 210, 255), scale=.48)
    return canvas


def replay_pose(args):
    estimator = PoseEstimator(args.calibration, args.marker_mm, args.pose_min_edge_px, args.pose_max_error_px)
    output = safe_new_directory(args.output)
    report = {"status": "started", "scope": "offline original-JPEG pose estimates; no aircraft connection",
              "pose_configuration": estimator.metadata, "flight_ready": False,
              "end_to_end_latency_ms": None, "stationary_declared": args.stationary}
    estimates, statuses = [], Counter()
    code = 1
    try:
        tracker = Tracker()
        cv2.setNumThreads(1)
        if getattr(args, "save_views", False):
            (output/"views").mkdir()
        with (output/"poses.jsonl").open("x") as log:
            for row, image in session_samples(args.session):
                seen = tracker.observe(image)
                pose = estimator.estimate(seen, (image.shape[1], image.shape[0]))
                statuses[pose["status"]] += 1
                if pose.get("passes_geometric_screen"):
                    estimates.append(pose["translation_m"])
                if getattr(args, "save_views", False):
                    draw_pose_overlay(image, pose, estimator)
                    prefix = output/"views"/f"frame-{row['index']:08d}"
                    if (not cv2.imwrite(str(prefix)+"-axes.jpg", image)
                            or not cv2.imwrite(str(prefix)+"-3d.png", render_pose_view(pose))):
                        raise OSError("could not save pose visualization")
                log.write(json.dumps({"source_index": row["index"], "source_sample": row["saved_frame"],
                                      "stream_elapsed_s": row["stream_elapsed_s"],
                                      "host_payload_received_s": row["host_payload_received_s"],
                                      "marker": seen, "pose": pose}, allow_nan=False)+"\n")
        if not statuses:
            raise ValueError("session has no saved JPEG samples; use --save-frame-every")
        report.update(status="completed", sample_status_counts=dict(statuses),
                      geometrically_screened_samples=len(estimates))
        if estimates:
            values = np.asarray(estimates)
            report["median_camera_xyz_m"] = np.median(values, axis=0).tolist()
            if args.stationary:
                median = np.median(values, axis=0)
                report["stationary_std_xyz_m"] = values.std(axis=0).tolist()
                report["stationary_radial_deviation_p95_m"] = float(np.percentile(np.linalg.norm(values-median, axis=1), 95))
                if args.reference_depth_m is not None:
                    report["declared_reference_depth_m"] = args.reference_depth_m
                    report["median_depth_error_m"] = float(median[2]-args.reference_depth_m)
        code = 0
    except Exception as error:
        report.update(status="failed", error=f"{type(error).__name__}: {error}")
    write_json(output/"summary.json", report)
    print(json.dumps(report, indent=2))
    return code
