from __future__ import annotations

import argparse
import json
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from webcam_bench.core import Tracker, generate_assets, marker_image, phase_summary
from webcam_bench.__main__ import run_suite, safe_new_directory


def scene(side=100, marker_id=1):
    frame = np.full((720, 1280), 255, np.uint8)
    marker = marker_image(marker_id, side, 0)
    frame[200:200+side, 400:400+side] = marker
    return frame


def records(count=600, missing=(), edge=80):
    return [dict(read_end_s=(i+1)/30, detected=i not in missing,
                 target_count=0 if i in missing else 1,
                 ids=[] if i in missing else [1], center_px=[100.0, 100.0],
                 min_edge_px=None if i in missing else edge, detect_ms=4.0, read_ms=28.0)
            for i in range(count)]


class WebcamTrackerTests(unittest.TestCase):
    def setUp(self):
        self.tracker = Tracker()

    def test_actual_detector_recognizes_multiple_marker_scales(self):
        for side in (160, 80, 40):
            seen = self.tracker.observe(scene(side))
            self.assertTrue(seen["detected"], side)
            self.assertEqual(seen["ids"], [1])
            self.assertAlmostEqual(seen["min_edge_px"], side, delta=3)

    def test_blank_image_has_no_target(self):
        result = self.tracker.observe(np.full((720, 1280), 255, np.uint8))
        self.assertFalse(result["detected"])
        self.assertIsNone(result["corners_px"])

    def test_wrong_marker_is_reported_without_becoming_target(self):
        result = self.tracker.observe(scene(marker_id=2))
        self.assertEqual(result["ids"], [2])
        self.assertFalse(result["detected"])

    def test_duplicate_target_is_ambiguous(self):
        frame = scene()
        frame[200:300, 700:800] = marker_image(side=100, margin=0)
        result = self.tracker.observe(frame)
        self.assertEqual(result["target_count"], 2)
        self.assertFalse(result["detected"])
        self.assertIsNone(result["center_px"])

    def test_perspective_and_bgr_image(self):
        marker = marker_image(side=180, margin=30)
        source = np.float32([[0, 0], [239, 0], [239, 239], [0, 239]])
        target = np.float32([[400, 160], [630, 195], [595, 420], [435, 400]])
        transform = cv2.getPerspectiveTransform(source, target)
        gray = cv2.warpPerspective(marker, transform, (1280, 720), borderValue=255)
        result = self.tracker.observe(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))
        self.assertTrue(result["detected"])
        self.assertGreater(result["min_edge_px"], 80)

    def test_physically_occluded_pattern_is_not_a_valid_target(self):
        frame = scene()
        frame[200:300, 400:450] = 255
        self.assertFalse(self.tracker.observe(frame)["detected"])

    def test_invalid_image_and_id(self):
        for image in (None, np.empty((0, 0), np.uint8), np.ones((10, 10), float)):
            with self.assertRaises(ValueError):
                self.tracker.observe(image)
        with self.assertRaises(ValueError):
            Tracker(50)

    def test_assets_are_detectable_and_physical_dimensions_match(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/"markers"
            generate_assets(output)
            preview = cv2.imread(str(output/"aruco_4x4_50_id1.png"))
            self.assertTrue(self.tracker.observe(preview)["detected"])
            for size in (40, 80):
                root = ET.parse(output/f"aruco_id1_{size}mm.svg").getroot()
                outer_mm = float(root.attrib["width"][:-2])
                rects = [v for v in root if v.attrib.get("fill") == "black"]
                x0 = min(float(v.attrib["x"]) for v in rects)
                x1 = max(float(v.attrib["x"])+float(v.attrib["width"]) for v in rects)
                self.assertAlmostEqual((x1-x0)/600*outer_mm, size)
            with self.assertRaises(FileExistsError):
                generate_assets(output)


class WebcamMeasurementTests(unittest.TestCase):
    def test_good_static_is_only_screening_candidate(self):
        result = phase_summary("near_static", records(), 0, 20, True)
        self.assertTrue(result["screening_candidate"])
        self.assertFalse(result["flight_ready"])
        self.assertAlmostEqual(result["effective_loop_hz"], 30)
        self.assertEqual(result["center_jitter_px"]["std_x_px"], 0)

    def test_small_marker_is_flagged_despite_perfect_detection(self):
        result = phase_summary("far_static", records(edge=25), 0, 20, True)
        self.assertEqual(result["detection_fraction"], 1)
        self.assertFalse(result["screening_candidate"])
        self.assertIn("marker_too_small_for_screening_target", result["screening_reasons"])

    def test_long_gap_fails_even_with_high_detection_fraction(self):
        result = phase_summary("motion", records(missing=range(100, 115)), 0, 20, True)
        self.assertGreater(result["detection_fraction"], 0.95)
        self.assertIn("long_tracking_gap", result["screening_reasons"])
        self.assertEqual(result["longest_missing_run_frames"], 15)

    def test_complete_tracking_failure_and_empty_session(self):
        result = phase_summary("far_static", records(missing=range(600)), 0, 20, True)
        self.assertEqual(result["detection_fraction"], 0)
        self.assertIsNone(result["min_edge_p10_px"])
        self.assertFalse(result["screening_candidate"])
        empty = phase_summary("near_static", [], 0, 0, False)
        self.assertIsNone(empty["detection_fraction"])
        self.assertFalse(empty["screening_candidate"])

    def test_missing_frame_and_short_recordings_do_not_pass(self):
        result = phase_summary("near_static", records(10), 0, 0.4, True)
        self.assertIn("incomplete_or_too_short", result["screening_reasons"])
        result = phase_summary("near_static", records(), 0, 20, False)
        self.assertFalse(result["screening_candidate"])

    def test_empty_phase_counts_ambiguous_targets_as_false_presence(self):
        rows = records(missing=range(600))
        self.assertTrue(phase_summary("empty", rows, 0, 20, True)["screening_candidate"])
        rows[50].update(target_count=2, ids=[1, 1], detected=False)
        self.assertFalse(phase_summary("empty", rows, 0, 20, True)["screening_candidate"])

    def test_occlusion_is_not_given_automated_pass(self):
        result = phase_summary("occlusion", records(missing=range(150, 240)), 0, 20, True)
        self.assertIsNone(result["screening_candidate"])
        self.assertIsNone(result["center_jitter_px"])

    def test_stationary_jitter_reports_real_or_estimated_image_motion(self):
        rows = records()
        for i, row in enumerate(rows):
            row["center_px"] = [100.0 + (10 if i % 2 else 0), 100.0]
        result = phase_summary("near_static", rows, 0, 20, True)
        self.assertEqual(result["center_jitter_px"]["std_x_px"], 5)
        self.assertIsNone(phase_summary("motion", rows, 0, 20, True)["center_jitter_px"])

    def test_reversed_observation_clock_rejected(self):
        rows = records(3)
        rows[1]["read_end_s"] = -1
        with self.assertRaises(ValueError):
            phase_summary("near_static", rows, 0, 20, True)


class WebcamCaptureFailureTests(unittest.TestCase):
    def args(self, output):
        return argparse.Namespace(output=output, device="/dev/DO_NOT_OPEN", marker_mm=40,
                                  near_m=None, far_m=None, save_samples=False, preview=False,
                                  countdown=5, seconds=20)

    def test_failed_device_still_writes_failure_summary(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/"capture"
            cap = Mock()
            cap.isOpened.return_value = False
            with patch("webcam_bench.__main__.cv2.VideoCapture", return_value=cap):
                self.assertEqual(run_suite(self.args(output)), 1)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["status"], "failed")
            self.assertFalse(report["flight_ready"])
            self.assertIn("cannot open", report["error"])
            cap.read.assert_not_called()
            cap.release.assert_called_once()

    def test_failed_read_keeps_partial_record_file_and_error(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/"capture"
            cap = Mock()
            cap.isOpened.return_value = True
            cap.get.return_value = 0
            cap.read.return_value = (False, None)
            with patch("webcam_bench.__main__.cv2.VideoCapture", return_value=cap), \
                    patch("builtins.input", return_value=""):
                self.assertEqual(run_suite(self.args(output)), 1)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["status"], "failed")
            self.assertTrue((output/"frames.jsonl").is_file())
            self.assertIn("webcam read failed", report["error"])

    def test_output_protection(self):
        with tempfile.TemporaryDirectory() as temp:
            with self.assertRaises(FileExistsError):
                safe_new_directory(Path(temp))
        root = Path(__file__).resolve().parents[1]
        for path in (root/"evidence/SHOULD_NOT_EXIST", root.parent/"pytorch_ssd/SHOULD_NOT_EXIST"):
            with self.assertRaises(ValueError):
                safe_new_directory(path)
            self.assertFalse(path.exists())

    def fake_clock(self):
        tick = [100.0]
        def advance():
            tick[0] += 0.02
            return tick[0]
        return advance

    def test_guided_full_flow_with_fake_camera_and_clock(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/"capture"
            args = self.args(output)
            args.countdown, args.seconds = 0.01, 0.8
            cap = Mock()
            cap.isOpened.return_value = True
            cap.get.return_value = 0
            cap.read.return_value = (True, scene())
            with patch("webcam_bench.__main__.cv2.VideoCapture", return_value=cap), \
                    patch("webcam_bench.__main__.time.monotonic", side_effect=self.fake_clock()), \
                    patch("builtins.input", return_value=""), patch("builtins.print"):
                self.assertEqual(run_suite(args), 0)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["status"], "completed")
            self.assertEqual(len(report["phases"]), 5)
            self.assertEqual(report["actual_frame_size"], [1280, 720])
            self.assertFalse(report["flight_ready"])
            self.assertEqual(report["overall_screening"], "needs_review")
            rows = [json.loads(line) for line in (output/"frames.jsonl").read_text().splitlines()]
            self.assertEqual(sum(p["frames"] for p in report["phases"]), len(rows))
            self.assertTrue(all(row["exposure_host_s"] is None for row in rows))
            self.assertFalse(list(output.glob("*.png")))
            cap.release.assert_called_once()

    def test_mid_phase_failure_preserves_completed_observations(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp)/"capture"
            args = self.args(output)
            args.countdown = 0.01
            cap = Mock()
            cap.isOpened.return_value = True
            cap.get.return_value = 0
            cap.read.side_effect = [(True, scene()), (True, scene()), (False, None)]
            with patch("webcam_bench.__main__.cv2.VideoCapture", return_value=cap), \
                    patch("webcam_bench.__main__.time.monotonic", side_effect=self.fake_clock()), \
                    patch("builtins.input", return_value=""), patch("builtins.print"):
                self.assertEqual(run_suite(args), 1)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["status"], "failed")
            self.assertEqual(report["phases"][0]["frames"], 2)
            self.assertFalse(report["phases"][0]["completed"])
            self.assertEqual(len((output/"frames.jsonl").read_text().splitlines()), 2)


if __name__ == "__main__":
    unittest.main()
