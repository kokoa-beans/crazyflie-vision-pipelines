"""ArUco detection and image-space bench measurements, without camera access."""
from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

DICTIONARY = "DICT_4X4_50"
TARGET_ID = 1
CORNER_MODES = ('legacy', 'scale-aware-v2', 'fast', 'fast-two-windows', 'fast-close')
PHASES = (
    ("near_static", "Fix the marker near the camera. Keep both camera and marker still."),
    ("far_static", "Fix the marker at the FARTHEST intended position. Keep it still."),
    ("motion", "Keep the marker visible. Move across the area and gently tilt/rotate it."),
    ("occlusion", "Show the marker, cover it for 2-3 seconds, uncover; repeat."),
    ("empty", "Remove ALL markers from the camera view for the entire test."),
)
# Screening targets, NOT flight limits or guaranteed detector operating limits.
SCREENING = {"minimum_duration_s": 10.0, "minimum_loop_hz": 20.0,
             "minimum_detection_fraction": 0.95, "minimum_edge_p10_px": 50.0,
             "maximum_detection_gap_ms": 200.0}


def dictionary():
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV with the aruco module is required")
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_image(marker_id=TARGET_ID, side=480, margin=60):
    if not 0 <= marker_id < 50 or side < 6 or margin < 0:
        raise ValueError("invalid marker id or dimensions")
    d = dictionary()
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(d, marker_id, side)
    else:
        marker = cv2.aruco.drawMarker(d, marker_id, side)
    return cv2.copyMakeBorder(marker, margin, margin, margin, margin,
                              cv2.BORDER_CONSTANT, value=255)


def generate_assets(output):
    output = Path(output)
    if output.exists():
        raise FileExistsError("choose a new marker directory")
    output.mkdir(parents=True)
    image = marker_image()
    if not cv2.imwrite(str(output / "aruco_4x4_50_id1.png"), image):
        raise OSError("could not save marker preview")
    # Six by six cells: four data cells plus the black border on each side.
    cells = marker_image(side=6, margin=0)
    for mm in (40, 80):
        rects = ['<rect width="600" height="600" fill="white"/>']
        for y in range(6):
            for x in range(6):
                if cells[y, x] == 0:
                    rects.append(f'<rect x="{60+x*80}" y="{60+y*80}" '
                                 'width="80" height="80" fill="black"/>')
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{mm*1.25:g}mm" '
               f'height="{mm*1.25:g}mm" viewBox="0 0 600 600" '
               'shape-rendering="crispEdges">' + "".join(rects) + '</svg>\n')
        (output / f"aruco_id1_{mm}mm.svg").write_text(svg)
    (output / "print_markers.html").write_text('''<!doctype html>
<html lang="en"><meta charset="utf-8"><title>ArUco tracker marker ID 1</title>
<style>@page{size:A4;margin:15mm}body{font-family:sans-serif}figure{margin:8mm 0}
img{display:block}p{max-width:170mm}@media print{button{display:none}}</style>
<h1>ArUco DICT_4X4_50 marker ID 1</h1>
<p>Print at 100 percent or Actual size. Disable Fit to page. Measure the BLACK
square, excluding the white margin. Show only ONE ID 1 marker to the camera.
Use either size as a declared test target. The current iPhone trial uses 80 mm;
airborne mounting and propeller clearance still need a separate check.</p>
<figure><img src="aruco_id1_40mm.svg" style="width:50mm;height:50mm">
<figcaption>Black square 40 by 40 mm. Outer white square 50 by 50 mm.</figcaption></figure>
<figure><img src="aruco_id1_80mm.svg" style="width:100mm;height:100mm">
<figcaption>Black square 80 by 80 mm. Outer white square 100 by 100 mm.</figcaption></figure>
<p>No printer required for an initial check: display the PNG on your existing
phone, lock screen rotation and brightness, and measure its displayed black
square. Glare and screen artifacts can affect detection. A displayed marker is
not an airborne marker. Do not attach the phone to the drone.</p></html>\n''')


class Tracker:
    def __init__(self, marker_id=TARGET_ID, *, refinement=None, adaptive_window_min=None,
                 adaptive_window_max=None):
        if not 0 <= marker_id < 50:
            raise ValueError("marker id must be in [0, 49]")
        self.marker_id = marker_id
        self.dictionary = dictionary()
        self.parameters = (cv2.aruco.DetectorParameters_create()
                           if hasattr(cv2.aruco, "DetectorParameters_create")
                           else cv2.aruco.DetectorParameters())
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX if refinement is None else refinement
        if adaptive_window_min is not None:
            self.parameters.adaptiveThreshWinSizeMin = adaptive_window_min
        if adaptive_window_max is not None:
            self.parameters.adaptiveThreshWinSizeMax = adaptive_window_max
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
                         if hasattr(cv2.aruco, "ArucoDetector") else None)

    def detect(self, gray):
        if self.detector is not None:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)

    def observe(self, frame):
        if frame is None or frame.size == 0:
            raise ValueError("empty image")
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if gray.dtype != np.uint8 or gray.ndim != 2:
            raise ValueError("uint8 grayscale or BGR image required")
        corners, ids, rejected = self.detect(gray)
        ids = [] if ids is None else [int(v) for v in ids.flatten()]
        indices = [i for i, value in enumerate(ids) if value == self.marker_id]
        result = {"ids": ids, "target_count": len(indices),
                  "detected": len(indices) == 1, "rejected_candidates": len(rejected),
                  "center_px": None, "corners_px": None, "min_edge_px": None,
                  "mean_edge_px": None,
                  "all_detections": [{"id": marker_id,
                      "corners_px": np.asarray(corners[i], dtype=float).reshape(4, 2).tolist()}
                      for i, marker_id in enumerate(ids)]}
        if len(indices) == 1:
            points = np.asarray(corners[indices[0]], dtype=float).reshape(4, 2)
            edges = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
            result.update(center_px=points.mean(axis=0).tolist(), corners_px=points.tolist(),
                          min_edge_px=float(edges.min()), mean_edge_px=float(edges.mean()))
        return result


def percentile(values, p):
    return None if not values else float(np.percentile(values, p))


def phase_summary(name, rows, start, end, completed):
    if name not in dict(PHASES) or not math.isfinite(start + end) or end < start:
        raise ValueError("invalid phase or times")
    for previous, row in zip(rows, rows[1:]):
        if row["read_end_s"] < previous["read_end_s"]:
            raise ValueError("frame observation clock moved backwards")
    n = len(rows)
    hits = [r for r in rows if r["detected"]]
    times = [r["read_end_s"] for r in hits]
    # Include leading/trailing blind spans. This measures observation gaps,
    # not sensor latency or delay from the actual physical uncover event.
    boundaries = [start] + times + [end]
    gap_ms = max((b - a) * 1000 for a, b in zip(boundaries, boundaries[1:]))
    loop_hz = ((n-1) / (rows[-1]["read_end_s"] - rows[0]["read_end_s"])
               if n > 1 and rows[-1]["read_end_s"] > rows[0]["read_end_s"] else None)
    run = longest = 0
    for r in rows:
        run = 0 if r["detected"] else run + 1
        longest = max(longest, run)
    centers = np.asarray([r["center_px"] for r in hits], dtype=float)
    jitter = None
    if name.endswith("_static") and len(hits) >= 2:
        center = np.median(centers, axis=0)
        jitter = {"std_x_px": float(np.std(centers[:, 0])),
                  "std_y_px": float(np.std(centers[:, 1])),
                  "radial_p95_px": percentile(np.linalg.norm(centers-center, axis=1).tolist(), 95),
                  "meaning": "observed image motion including any real marker/camera motion"}
    result = {"phase": name, "completed": completed, "frames": n,
              "duration_s": end-start, "detected_frames": len(hits),
              "detection_fraction": len(hits)/n if n else None,
              "target_present_fraction": sum(r["target_count"] > 0 for r in rows)/n if n else None,
              "ambiguous_target_frames": sum(r["target_count"] > 1 for r in rows),
              "other_id_frames": sum(any(i != TARGET_ID for i in r["ids"]) for r in rows),
              "effective_loop_hz": loop_hz,
              "min_edge_p10_px": percentile([r["min_edge_px"] for r in hits], 10),
              "min_edge_median_px": percentile([r["min_edge_px"] for r in hits], 50),
              "max_observation_gap_ms": gap_ms, "longest_missing_run_frames": longest,
              "detection_compute_p95_ms": percentile([r["detect_ms"] for r in rows], 95),
              "read_block_p95_ms": percentile([r["read_ms"] for r in rows], 95),
              "center_jitter_px": jitter, "screening_reasons": [],
              "screening_candidate": None, "flight_ready": False}
    reasons = result["screening_reasons"]
    if not completed or n < 2 or end-start < SCREENING["minimum_duration_s"]:
        reasons.append("incomplete_or_too_short")
    if name == "occlusion":
        reasons.append("manual_loss_and_return_review_required")
        return result
    if name == "empty":
        if any(r["target_count"] > 0 for r in rows):
            reasons.append("target_seen_during_expected_absence")
    else:
        if loop_hz is None or loop_hz < SCREENING["minimum_loop_hz"]:
            reasons.append("loop_rate_below_screening_target")
        if not n or len(hits)/n < SCREENING["minimum_detection_fraction"]:
            reasons.append("too_many_missing_or_ambiguous_detections")
        if result["min_edge_p10_px"] is None or result["min_edge_p10_px"] < SCREENING["minimum_edge_p10_px"]:
            reasons.append("marker_too_small_for_screening_target")
        if gap_ms > SCREENING["maximum_detection_gap_ms"]:
            reasons.append("long_tracking_gap")
    result["screening_candidate"] = not reasons
    return result
