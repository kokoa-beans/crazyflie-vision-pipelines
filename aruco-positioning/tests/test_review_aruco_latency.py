"""Test latency calculations with synthetic camera, radio and reference records."""

from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from review_aruco_latency import paired_sends, review


class LatencyReviewTests(unittest.TestCase):
    def test_pairs_camera_timestamps_and_reports_independent_telemetry_crossings(self):
        frames = [
            dict(capture_index=i, host_payload_received_s=stamp - .1, host_processing_finished_s=stamp - .01)
            for i, stamp in enumerate([10., 10.2, 10.5, 11.2])
        ]
        events = [
            dict(capture_index=i, phase='latency_sweep', world_marker_m=[0, 0, z],
                 host_send_call_started_s=stamp, host_send_call_finished_s=stamp + .002)
            for i, (stamp, z) in enumerate([(10., 0), (10.2, .2), (10.5, .2), (11.2, 0)])
        ]
        telemetry = [
            dict(host_received_s=stamp, state={'locSrv.z': raw_z, 'stateEstimate.z': estimate_z})
            for stamp, raw_z, estimate_z in [(10.05, 0, 0), (10.25, .2, .05), (10.35, .2, .13), (10.9, .2, .2)]
        ]
        report = review(paired_sends(frames, events), telemetry, [(10.05, 'up', .1), (11., 'down', .15)])
        self.assertEqual(report['timed_send_calls'], 4)
        self.assertAlmostEqual(report['host_timing_ms']['jpeg_to_send_call']['median_ms'], 100.)
        up, down = (event['crossings'] for event in report['reference_crossings'])
        self.assertEqual([event['reference_height_m'] for event in report['reference_crossings']], [.1, .15])
        self.assertAlmostEqual(up['camera_pose_forwarded']['delay_ms'], 140.)
        self.assertAlmostEqual(up['onboard_input_telemetry']['delay_ms'], 200.)
        self.assertAlmostEqual(up['onboard_estimate_telemetry']['delay_ms'], 300.)
        self.assertIsNone(down['onboard_estimate_telemetry'])
        self.assertEqual(report['reference_timing_ms']['onboard_estimate_telemetry']['count'], 1)

    def test_no_timed_sends_leave_measurements_unknown(self):
        report = review([], [], [])
        self.assertIsNone(report['host_timing_ms']['jpeg_to_send_call'])
        self.assertEqual(report['attempted_reference_crossings'], 0)
