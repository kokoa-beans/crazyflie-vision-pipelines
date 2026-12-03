"""Verify the height runner and processed-frame accounting without a camera."""

import contextlib
import csv
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import aruco_height_test as runner
from webcam_bench.pose import relative_body_angles_deg, underside_body_in_camera


def frame(elapsed, depth_cm=None, accepted=False):
    return dict(
        stream_elapsed_s=elapsed, capture_index=42 + elapsed,
        marker=dict(detected=depth_cm is not None, min_edge_px=42 if depth_cm is not None else None),
        pose={'depth_m': depth_cm / 100} if depth_cm is not None else {},
        pose_quality=dict(position_eligible=accepted, orientation_eligible=False,
                          translation_m=[0, 0, depth_cm / 100] if accepted else None,
                          orientation_status='unavailable',
                          reasons=[] if accepted else ['no_position']),
    )


class ArucoHeightTests(unittest.TestCase):
    def run_cli(self, output, capture, *args):
        argv = ['aruco_height_test.py', '--output', str(output), '--marker-mm', '30', *args]
        with patch.object(sys, 'argv', argv), patch.object(subprocess, 'run', side_effect=capture) as run, \
                patch.object(runner.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()):
            code = runner.main()
        return code, json.loads((output / 'height_report.json').read_text()), run.call_count

    def test_plan_only_records_repeated_heights_without_starting_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            code, report, calls = self.run_cli(Path(directory) / 'run', None, '--plan-only',
                                               '--heights-cm', '30', '75', '30')
        self.assertEqual((code, calls, report['status']), (0, 0, 'planned'))
        self.assertEqual([trial['reference_cm'] for trial in report['trials']], [30, 75, 30])
        self.assertEqual(len({trial['folder'] for trial in report['trials']}), 3)

    def test_capture_distinguishes_missed_rejected_and_screened_frames(self):
        def capture(command, **kwargs):
            folder = Path(command[command.index('--output') + 1])
            folder.mkdir()
            (folder / 'summary.json').write_text('{"status": "completed"}')
            frames = [frame(0, 99, True), frame(2, 40), frame(3, 31, True), frame(4)]
            (folder / 'frames.jsonl').write_text('\n'.join(map(json.dumps, frames)))
            return subprocess.CompletedProcess(command, 0)

        with tempfile.TemporaryDirectory() as directory:
            code, report, calls = self.run_cli(Path(directory) / 'run', capture, '--heights-cm', '30', '75', '30')
        self.assertEqual((code, calls, report['status']), (0, 3, 'completed'))
        summary = report['trials'][0]['summary']
        self.assertEqual(summary['analyzed_frames'], 3)
        self.assertEqual(summary['detected_frames'], 2)
        self.assertEqual(summary['position_eligible_frames'], 1)
        self.assertEqual(summary['screened_xyz_per_s'], .5)
        self.assertEqual(summary['longest_screened_xyz_gap_s'], 1)
        self.assertEqual(summary['raw_median_depth_cm'], 35.5)
        self.assertEqual(summary['screened_median_depth_error_cm'], 1)

    def test_default_sweep_uses_one_stream_and_keeps_gaps_in_the_trace(self):
        def capture(command, **kwargs):
            self.assertEqual(command[command.index('--seconds') + 1], '60')
            self.assertEqual(command[command.index('--save-frame-every') + 1], '2')
            self.assertIn('--underside-angles', command)
            self.assertIn('--preview', command)
            folder = Path(command[command.index('--output') + 1])
            folder.mkdir()
            (folder / 'summary.json').write_text('{"status":"completed","underside_angle_reference_capture_index":42}')
            frames = [frame(0, 30, True), frame(4, 30, True), frame(7, 54), frame(8), frame(9, 73, True)]
            frames[-1].update(underside_angles_deg=dict(yaw=90, pitch=10, roll=-5), saved_frame='samples/frame.jpg')
            frames[-1]['pose_quality'].update(orientation_status='continuity_only', orientation_eligible=True)
            (folder / 'frames.jsonl').write_text('\n'.join(map(json.dumps, frames)))
            return subprocess.CompletedProcess(command, 0)

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'run'
            code, report, calls = self.run_cli(output, capture)
            with (output / report['pose_trace']).open(newline='') as trace:
                rows = list(csv.DictReader(trace))
        self.assertEqual((code, calls, report['mode']), (0, 1, 'continuous_sweep'))
        self.assertEqual(report['angle_reference_capture_index'], 42)
        self.assertEqual([float(row['stream_elapsed_s']) for row in rows], [0, 4, 7, 8, 9])
        self.assertEqual([row['screened_height_cm'] for row in rows], ['30.0', '30.0', '', '', '73.0'])
        self.assertEqual(rows[2]['raw_height_cm'], '54.0')
        self.assertEqual(rows[3]['raw_height_cm'], '')
        self.assertEqual([row['yaw_deg'] for row in rows], ['', '', '', '', '90'])
        self.assertEqual((rows[-1]['pitch_deg'], rows[-1]['roll_deg']), ('10', '-5'))
        self.assertEqual(rows[-1]['orientation_status'], 'continuity_only')
        self.assertEqual(rows[-1]['saved_photo'], 'trial-01/samples/frame.jpg')
        summary = report['trials'][0]['summary']
        self.assertEqual(summary['screened_depth_range_cm'], [30, 73])
        self.assertIsNone(summary['screened_median_depth_error_cm'])

    def test_stationary_fast_plan_selects_one_camera_only_clip(self):
        with tempfile.TemporaryDirectory() as directory:
            code, report, calls = self.run_cli(Path(directory) / 'run', None, '--plan-only',
                                               '--heights-cm', '60', '--corner-mode', 'fast')
        self.assertEqual((code, calls, report['corner_mode']), (0, 0, 'fast'))
        self.assertEqual(len(report['trials']), 1)
        command = report['trials'][0]['command']
        self.assertEqual(command[command.index('--corner-mode') + 1], 'fast')

    def test_downward_tag_body_angles_match_known_relative_motion(self):
        tag_rotation = cv2.Rodrigues(np.array([math.pi, 0., 0.]))[0]
        reference = underside_body_in_camera(np.array([math.pi, 0., 0.]))
        np.testing.assert_allclose(reference[:, 0], [0, -1, 0], atol=1e-12)
        np.testing.assert_allclose(reference[:, 2], [0, 0, 1], atol=1e-12)
        # Positive reported pitch corresponds to a negative right-handed rotation about body-left.
        yaw = cv2.Rodrigues(np.deg2rad([0, 0, 90.]))[0]
        pitch = cv2.Rodrigues(np.deg2rad([0, -25., 0]))[0]
        roll = cv2.Rodrigues(np.deg2rad([-10., 0, 0]))[0]
        moved_tag = reference @ yaw @ pitch @ roll @ reference.T @ tag_rotation
        moved = underside_body_in_camera(cv2.Rodrigues(moved_tag)[0])
        angles = relative_body_angles_deg(reference, moved)
        np.testing.assert_allclose([angles['yaw'], angles['pitch'], angles['roll']], [90, 25, -10], atol=1e-9)

    def test_preview_stop_keeps_partial_results_without_starting_next_clip(self):
        def capture(command, **kwargs):
            folder = Path(command[command.index('--output') + 1])
            folder.mkdir()
            (folder / 'summary.json').write_text('{"status": "completed", "stop_reason": "operator_preview_stop"}')
            return subprocess.CompletedProcess(command, 0)

        with tempfile.TemporaryDirectory() as directory:
            code, report, calls = self.run_cli(Path(directory) / 'run', capture, '--heights-cm', '30', '75', '30')
        self.assertEqual((code, calls, report['status']), (1, 1, 'operator_stopped'))
        self.assertEqual([trial['status'] for trial in report['trials']], ['operator_stopped', 'planned', 'planned'])


if __name__ == '__main__':
    unittest.main()
