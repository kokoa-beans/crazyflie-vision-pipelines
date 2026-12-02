"""Check single-phone pose from hand-labeled Crazyflie motor hubs in saved JPEGs."""
from __future__ import annotations

import argparse
from collections import Counter
import math
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from webcam_bench.pose import load_preview_calibration, session_samples


HUBS = ("front left", "front right", "rear right", "rear left")
WINDOW = "iPhone drone pose bench"


def hub_geometry(diagonal_mm):
    # Body +X nose, +Y left, +Z up. The origin is in the motor-hub plane.
    half_side = diagonal_mm / (2000 * math.sqrt(2))
    return half_side * np.array([[1., 1., 0.], [1., -1., 0.],
                                 [-1., -1., 0.], [-1., 1., 0.]])


def rotation_distance_deg(first, second):
    relative = np.asarray(first).T @ np.asarray(second)
    return math.degrees(float(np.linalg.norm(cv2.Rodrigues(relative)[0])))


def solve_hubs(objects, clicks, matrix, distortion):
    pixels = np.asarray(clicks, dtype=np.float64)
    result = {"clicks_px": pixels.tolist(), "translation_m": None, "rotation": None}
    if (not cv2.isContourConvex(pixels.astype(np.float32))
            or abs(cv2.contourArea(pixels.astype(np.float32))) < 1):
        return result | {"status": "degenerate_clicks"}

    _, vectors, translations, _ = cv2.solvePnPGeneric(
        objects, pixels, matrix, distortion, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for vector, translation in zip(vectors, translations):
        rotation = cv2.Rodrigues(vector)[0]
        camera_points = objects @ rotation.T + translation.reshape(1, 3)
        if not np.isfinite(camera_points).all() or np.any(camera_points[:, 2] <= 0):
            continue
        projected = cv2.projectPoints(objects, vector, translation, matrix, distortion)[0].reshape(4, 2)
        rms = float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))))
        candidates.append((rms, rotation, translation.reshape(3)))
    if not candidates:
        return result | {"status": "no_solution"}

    candidates.sort(key=lambda candidate: candidate[0])
    rms, rotation, position = candidates[0]
    result["reprojection_rms_px"] = rms
    if rms > 3:
        return result | {"status": "poor_fit"}

    result.update(translation_m=position.tolist(), rotation=rotation.tolist())
    if len(candidates) > 1:
        next_error, next_rotation, next_position = candidates[1]
        gap = next_error - rms
        angle = rotation_distance_deg(rotation, next_rotation)
        shift = float(np.linalg.norm(position - next_position))
        result.update(second_solution_error_gap_px=gap, solution_angle_difference_deg=angle,
                      solution_position_difference_m=shift)
        if gap < 1 and shift > .02:
            return result | {"status": "ambiguous_position", "translation_m": None, "rotation": None}
        if gap < 1 and angle > 10:
            return result | {"status": "ambiguous_orientation", "rotation": None}
    return result | {"status": "pose_candidate"}


def annotate(image, elapsed):
    scale = min(1., 1200 / image.shape[1], 650 / image.shape[0])
    preview = cv2.resize(image, None, fx=scale, fy=scale)
    sx, sy = preview.shape[1] / image.shape[1], preview.shape[0] / image.shape[0]
    clicks = []

    def click(event, x, y, _flags, _user):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 4 and y < preview.shape[0]:
            clicks.append((x, y))

    cv2.setMouseCallback(WINDOW, click)
    help_band = np.zeros((64, preview.shape[1], 3), dtype=np.uint8)
    while True:
        canvas = np.vstack((preview, help_band))
        label = f"Click {HUBS[len(clicks)]} hub (drone's perspective)" if len(clicks) < 4 else "Enter accepts"
        for index, point in enumerate(clicks):
            cv2.circle(canvas, point, 5, (50, 220, 250), -1)
            cv2.putText(canvas, str(index + 1), (point[0] + 7, point[1]), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (50, 220, 250), 2)
        for offset, line in enumerate((f"{elapsed:.1f}s  {label}",
                                       "S = feature hidden/unclear   U = undo   Q = finish")):
            cv2.putText(canvas, line, (8, preview.shape[0] + 24 + offset * 26),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(WINDOW, canvas)
        key = cv2.waitKey(30) & 0xff
        if key in (ord("q"), 27) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            return "finish", None
        if key == ord("s"):
            return "feature_unavailable", None
        if key in (ord("u"), 8, 127) and clicks:
            clicks.pop()
        if key in (13, 10) and len(clicks) == 4:
            return "labeled", [(x / sx, y / sy) for x, y in clicks]


def summarize(rows, stationary):
    counts = Counter(row["status"] for row in rows)
    good = [row for row in rows if row["status"] == "pose_candidate"]
    summary = {"reviewed_samples": len(rows), "outcomes": dict(counts),
               "pose_candidate_fraction": len(good) / len(rows) if rows else None,
               "stationary_spread": None}
    if stationary and len(good) >= 2:
        xyz = np.asarray([row["translation_m"] for row in good])
        origin = np.median(xyz, axis=0)
        summary["stationary_spread"] = {
            "candidate_samples": len(good),
            "position_radial_p95_cm": float(np.percentile(np.linalg.norm(xyz-origin, axis=1), 95) * 100),
            "rotation_from_first_p95_deg": float(np.percentile([
                rotation_distance_deg(good[0]["rotation"], row["rotation"]) for row in good], 95))}
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", required=True, type=Path, help="completed usb-stream capture")
    parser.add_argument("--calibration", required=True, type=Path, help="matching DroidCam calibration JSON")
    parser.add_argument("--hub-diagonal-mm", required=True, type=float, help="measured opposite motor shaft separation")
    parser.add_argument("--sample-every-s", type=float, default=2.)
    parser.add_argument("--start-s", type=float, default=0.)
    parser.add_argument("--end-s", type=float, default=math.inf)
    parser.add_argument("--stationary", action="store_true", help="selected window held one position and heading")
    parser.add_argument("--output", required=True, type=Path, help="new JSON report file")
    args = parser.parse_args()
    if not math.isfinite(args.hub_diagonal_mm) or args.hub_diagonal_mm <= 0:
        parser.error("--hub-diagonal-mm must be a positive measured value")
    if not math.isfinite(args.sample_every_s) or args.sample_every_s <= 0:
        parser.error("--sample-every-s must be positive")
    if not math.isfinite(args.start_s) or args.start_s < 0 or not args.end_s > args.start_s:
        parser.error("choose 0 <= start-s < end-s")
    if args.output.exists():
        parser.error("--output already exists")

    matrix, distortion, size, calibration_metadata = load_preview_calibration(args.calibration)
    objects = hub_geometry(args.hub_diagonal_mm)
    reviewed = []
    next_sample = args.start_s
    completed = True
    window_open = False
    try:
        for row, image in session_samples(args.session):
            elapsed = row["stream_elapsed_s"]
            if elapsed > args.end_s:
                break
            if elapsed + 1e-6 < next_sample:
                continue
            if (image.shape[1], image.shape[0]) != size:
                parser.error("saved JPEG size differs from the calibration")
            if not window_open:
                cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
                window_open = True
            next_sample = elapsed + args.sample_every_s
            status, clicks = annotate(image, elapsed)
            if status == "finish":
                completed = False
                break
            pose = (solve_hubs(objects, clicks, matrix, distortion)
                    if clicks is not None else {"status": status})
            reviewed.append(dict(stream_elapsed_s=elapsed, saved_frame=row["saved_frame"], **pose))
    finally:
        if window_open:
            cv2.destroyAllWindows()

    if not reviewed:
        parser.error("no samples reviewed; check the requested time window and JPEG capture interval")
    first = next((row for row in reviewed if row["status"] == "pose_candidate"), None)
    if first:
        for row in reviewed:
            if row["status"] == "pose_candidate":
                relative = np.asarray(first["rotation"]).T @ np.asarray(row["rotation"])
                row["heading_about_initial_up_deg"] = math.degrees(math.atan2(relative[1, 0], relative[0, 0]))

    summary = summarize(reviewed, args.stationary)
    report = dict(completed=completed, valid_for_control=False, manual_annotations=True,
                  metric_accuracy_validated=False,
                  frame="camera X right, Y down, Z forward; XYZ is the motor-square center",
                  hub_geometry="square with equal diagonals, planar motor hubs",
                  hub_diagonal_mm=args.hub_diagonal_mm,
                  calibration=calibration_metadata,
                  stationary_window_declared=args.stationary, summary=summary, samples=reviewed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x") as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")
    print(summary)
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
