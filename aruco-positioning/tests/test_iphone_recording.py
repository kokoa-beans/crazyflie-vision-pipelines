from __future__ import annotations

import argparse
import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from webcam_bench.core import marker_image
from webcam_bench.video import analyze_video, display_rotation, local_video, summarize_video


def frame(width=640, height=360, duplicate=False):
    image = np.full((height, width, 3), 255, np.uint8)
    tag = cv2.cvtColor(marker_image(side=80, margin=0), cv2.COLOR_GRAY2BGR)
    image[80:160, 100:180] = tag
    if duplicate:
        image[80:160, 300:380] = tag
    return image


def make_video(path, count=30, width=640, height=360, duplicate=False):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 30, (width, height))
    if not writer.isOpened():
        raise RuntimeError("test fixture encoder unavailable")
    try:
        for _ in range(count):
            writer.write(frame(width, height, duplicate))
    finally:
        writer.release()


def args(source, output, **kwargs):
    values = dict(video=source, output=output, phase="far_static", marker_mm=80,
                  distance_m=None, start_s=0.0, max_seconds=60.0, save_samples=False)
    values.update(kwargs)
    return argparse.Namespace(**values)


def rows(count=600):
    return [dict(detected=True, target_count=1, media_elapsed_s=i/30,
                 min_edge_px=80, center_px=[100, 100], analysis_detect_ms=10)
            for i in range(count)]


class RecordingTimingTests(unittest.TestCase):
    def test_iphone_negative_rotation_uses_clockwise_display(self):
        image = np.zeros((2, 3, 3), np.uint8)
        image[0, 0] = 255
        upright, angle = display_rotation(image, {"side_data_list": [{"rotation": -90}]})
        self.assertEqual(angle, -90)
        self.assertEqual(upright.shape, (3, 2, 3))
        self.assertTrue(np.all(upright[0, 1] == 255))
        self.assertTrue(np.all(image[0, 0] == 255))

    def test_unsupported_rotation_is_not_silently_ignored(self):
        with self.assertRaises(ValueError):
            display_rotation(np.zeros((2, 3, 3), np.uint8), {"side_data_list": [{"rotation": 25}]})

    def test_recorded_rate_is_not_offline_processing_rate(self):
        result = summarize_video(rows(), "far_static", 100, True)
        self.assertAlmostEqual(result["recorded_effective_fps"], 30)
        self.assertEqual(result["offline_processing_fps"], 6)
        self.assertFalse(result["offline_keeps_up_with_recorded_rate"])
        self.assertTrue(result["optical_screening_candidate"])

    def test_missing_timestamps_are_not_invented(self):
        data = rows()
        data[2]["media_elapsed_s"] = None
        result = summarize_video(data, "far_static", 1, True)
        self.assertIsNone(result["recorded_effective_fps"])
        self.assertIsNone(result["max_recorded_observation_gap_ms"])
        self.assertFalse(result["optical_screening_candidate"])

    def test_repeated_timestamps_and_interruption_do_not_pass(self):
        data = rows()
        data[5]["media_elapsed_s"] = data[4]["media_elapsed_s"]
        self.assertFalse(summarize_video(data, "far_static", 1, True)["optical_screening_candidate"])
        self.assertFalse(summarize_video(rows(), "far_static", 1, False)["optical_screening_candidate"])

    def test_motion_and_occlusion_do_not_claim_stationary_jitter(self):
        self.assertIsNone(summarize_video(rows(), "motion", 1, True)["center_jitter_px"])
        result = summarize_video(rows(), "occlusion", 1, True)
        self.assertIsNone(result["optical_screening_candidate"])


class RecordingFileTests(unittest.TestCase):
    def test_real_video_readback_hash_and_timestamp_separation(self):
        with tempfile.TemporaryDirectory() as temp:
            source, output = Path(temp)/"fixture.avi", Path(temp)/"analysis"
            make_video(source)
            original = hashlib.sha256(source.read_bytes()).hexdigest()
            with patch("builtins.print"):
                self.assertEqual(analyze_video(args(source, output, save_samples=True)), 0)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["status"], "completed_window")
            self.assertEqual(report["measurements"]["decoded_frames_analyzed"], 30)
            self.assertEqual(report["measurements"]["unique_target_fraction"], 1)
            self.assertEqual(report["decoded_frame_size"], [640, 360])
            self.assertIsNone(report["live_stream_latency_ms"])
            self.assertIsNone(report["live_stream_fps"])
            self.assertFalse(report["flight_ready"])
            self.assertEqual(report["source_sha256"], original)
            self.assertEqual(hashlib.sha256(source.read_bytes()).hexdigest(), original)
            self.assertLessEqual(len(report["sample_images"]), 4)
            self.assertTrue((output/"first_detection.png").is_file())

    def test_1080p_frames_remain_1080p(self):
        with tempfile.TemporaryDirectory() as temp:
            source, output = Path(temp)/"native.avi", Path(temp)/"analysis"
            make_video(source, count=3, width=1920, height=1080)
            with patch("builtins.print"):
                self.assertEqual(analyze_video(args(source, output)), 0)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["decoded_frame_size"], [1920, 1080])
            self.assertEqual(report["measurements"]["unique_target_fraction"], 1)

    def test_duplicate_markers_retain_both_corner_sets(self):
        with tempfile.TemporaryDirectory() as temp:
            source, output = Path(temp)/"duplicates.avi", Path(temp)/"analysis"
            make_video(source, count=3, duplicate=True)
            with patch("builtins.print"):
                self.assertEqual(analyze_video(args(source, output)), 0)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["measurements"]["ambiguous_target_frames"], 3)
            first = json.loads((output/"frames.jsonl").read_text().splitlines()[0])
            self.assertEqual(len(first["all_detections"]), 2)
            self.assertEqual(len(first["all_detections"][0]["corners_px"]), 4)

    def test_time_window_preserves_original_frame_indices(self):
        with tempfile.TemporaryDirectory() as temp:
            source, output = Path(temp)/"window.avi", Path(temp)/"analysis"
            make_video(source)
            with patch("builtins.print"):
                self.assertEqual(analyze_video(args(source, output, start_s=0.1, max_seconds=0.25)), 0)
            data = [json.loads(line) for line in (output/"frames.jsonl").read_text().splitlines()]
            self.assertGreater(data[0]["source_frame_index"], 0)
            self.assertTrue(all(0.1 <= r["media_elapsed_s"] < 0.35 for r in data))

    def test_invalid_media_keeps_failure_report(self):
        with tempfile.TemporaryDirectory() as temp:
            source, output = Path(temp)/"invalid.mov", Path(temp)/"analysis"
            source.write_bytes(b"not a video")
            with patch("builtins.print"):
                self.assertEqual(analyze_video(args(source, output)), 1)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["status"], "failed")
            self.assertFalse(report["measurements"]["optical_screening_candidate"])

    def test_mid_decode_failure_retains_partial_results(self):
        with tempfile.TemporaryDirectory() as temp:
            source, output = Path(temp)/"partial.mov", Path(temp)/"analysis"
            source.write_bytes(b"fixture with mocked decode")
            cap = Mock()
            cap.isOpened.return_value = True
            cap.read.side_effect = [(True, frame()), (True, frame()), (False, None)]
            probe = {"streams": [{"avg_frame_rate": "30/1"}],
                     "frames": [{"best_effort_timestamp_time": str(i/30)} for i in range(3)]}
            with patch("webcam_bench.video.probe_video", return_value=probe), \
                    patch("webcam_bench.video.cv2.VideoCapture", return_value=cap), patch("builtins.print"):
                self.assertEqual(analyze_video(args(source, output)), 1)
            report = json.loads((output/"summary.json").read_text())
            self.assertEqual(report["measurements"]["decoded_frames_analyzed"], 2)
            self.assertEqual(len((output/"frames.jsonl").read_text().splitlines()), 2)
            cap.release.assert_called_once()

    def test_empty_files_devices_and_missing_paths_are_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp)/"empty.mov"
            source.touch()
            with self.assertRaises(ValueError):
                local_video(source)
            with self.assertRaises(ValueError):
                local_video(Path(temp))
            with self.assertRaises(FileNotFoundError):
                local_video(Path(temp)/"missing.mov")

    def test_existing_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp)/"input.mov"
            source.write_bytes(b"fixture")
            with patch("webcam_bench.video.probe_video") as probe:
                with self.assertRaises(FileExistsError):
                    analyze_video(args(source, Path(temp)))
                probe.assert_not_called()


if __name__ == "__main__":
    unittest.main()
