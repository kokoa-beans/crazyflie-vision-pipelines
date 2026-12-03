"""Verify the height runner and processed-frame accounting without a camera."""

import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import aruco_height_test as runner


def frame(elapsed, depth_cm=None, accepted=False):
    return dict(
        stream_elapsed_s=elapsed,
        marker=dict(detected=depth_cm is not None, min_edge_px=42 if depth_cm is not None else None),
        pose={'depth_m': depth_cm / 100} if depth_cm is not None else {},
        pose_quality=dict(position_eligible=accepted, orientation_eligible=False,
                          translation_m=[0, 0, depth_cm / 100] if accepted else None,
                          reasons=[] if accepted else ['no_position']),
    )


class ArucoHeightTests(unittest.TestCase):
    def run_cli(self, output, capture, *args):
        argv = ['aruco_height_test.py', '--output', str(output), '--marker-mm', '30',
                '--heights-cm', '30', '75', '30', *args]
        with patch.object(sys, 'argv', argv), patch.object(subprocess, 'run', side_effect=capture) as run, \
                patch.object(runner.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()):
            code = runner.main()
        return code, json.loads((output / 'height_report.json').read_text()), run.call_count

    def test_plan_only_records_repeated_heights_without_starting_capture(self):
        with tempfile.TemporaryDirectory() as directory:
            code, report, calls = self.run_cli(Path(directory) / 'run', None, '--plan-only')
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
            code, report, calls = self.run_cli(Path(directory) / 'run', capture)
        self.assertEqual((code, calls, report['status']), (0, 3, 'completed'))
        summary = report['trials'][0]['summary']
        self.assertEqual(summary['analyzed_frames'], 3)
        self.assertEqual(summary['detected_frames'], 2)
        self.assertEqual(summary['position_eligible_frames'], 1)
        self.assertEqual(summary['raw_median_depth_cm'], 35.5)
        self.assertEqual(summary['screened_median_depth_error_cm'], 1)

    def test_preview_stop_keeps_partial_results_without_starting_next_clip(self):
        def capture(command, **kwargs):
            folder = Path(command[command.index('--output') + 1])
            folder.mkdir()
            (folder / 'summary.json').write_text('{"status": "completed", "stop_reason": "operator_preview_stop"}')
            return subprocess.CompletedProcess(command, 0)

        with tempfile.TemporaryDirectory() as directory:
            code, report, calls = self.run_cli(Path(directory) / 'run', capture)
        self.assertEqual((code, calls, report['status']), (1, 1, 'operator_stopped'))
        self.assertEqual([trial['status'] for trial in report['trials']], ['operator_stopped', 'planned', 'planned'])


if __name__ == '__main__':
    unittest.main()
