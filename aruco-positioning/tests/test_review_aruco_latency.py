"""Test latency calculations with synthetic camera, radio and reference records."""

import json
from pathlib import Path
import sys
import tempfile
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from review_aruco_latency import compare_xy_predictions, paired_sends, review, review_hover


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

    def test_xy_prediction_is_bounded_and_requires_consecutive_frames(self):
        def sent(index, x, y):
            receipt = index / 30
            return dict(capture_index=index, camera_host_s=receipt, camera_pose_ready_s=receipt + .020,
                        host_s=receipt + .022, xyz_m=[x, y, 0])

        previous, current, later = sent(0, 0, 0), sent(1, .006, .008), sent(2, .012, .016)
        result = compare_xy_predictions([previous, current, later])
        self.assertEqual(result['scored_frames'], 1)
        self.assertAlmostEqual(result['hold_last_xy']['median_mm'], 10.)
        self.assertAlmostEqual(result['lead_capped_at_5_mm']['median_mm'], 5.)
        self.assertAlmostEqual(result['lead_capped_at_10_mm']['median_mm'], 0.)

        for unsuited in (sent(3, .012, .016), dict(later, camera_pose_ready_s=current['host_s'])):
            with self.subTest(later=unsuited):
                result = compare_xy_predictions([previous, current, unsuited])
                self.assertEqual(result['scored_frames'], 0)
                self.assertIsNone(result['hold_last_xy'])

    def test_hover_review_pairs_unique_fused_frames_and_excludes_post_cutoff_sends(self):
        def sent(stamp, index):
            return dict(kind='aruco_sent', host_s=stamp, capture_index=index, timed_xyz=True,
                        camera_host_s=stamp - .030, camera_pose_ready_s=stamp - .002,
                        xyz_m=[.010, 0, 0])

        def lift(stamp, collective, index):
            return dict(kind='liftoff', host_s=stamp, aruco_fused_index=index,
                        aruco_receipt_age_ms=35, aruco_dispatch_to_fusion_ms=4,
                        **{'stabilizer.liftCmd': collective})

        records = [lift(10.00, 0, 7), sent(10.03, (1 << 20) + 8),
                   lift(10.04, 60000, 8), lift(10.05, 60000, 8),
                   dict(kind='state', host_s=10.05, **{'stateEstimate.x': .002, 'stateEstimate.y': 0}),
                   sent(10.06, (1 << 20) + 9), lift(10.07, 0, 8), sent(10.08, (1 << 20) + 10)]
        with tempfile.TemporaryDirectory() as directory:
            session = Path(directory)
            (session / 'summary.json').write_text(json.dumps(dict(takeoff_host_s=10., stop={'host_s': 10.1})))
            (session / 'launch_telemetry.jsonl').write_text('\n'.join(json.dumps(row) for row in records))
            report = review_hover(session)
        self.assertEqual(report['timed_frames_sent'], 2)
        self.assertEqual(report['timed_fusions_observed'], 1)
        self.assertEqual(report['jpeg_receipt_to_fusion_upper_bound']['median_ms'], 39)
        self.assertAlmostEqual(report['camera_to_onboard_xy_difference']['median_mm'], 8)
        self.assertAlmostEqual(report['pose_ready_to_send_call']['median_ms'], 2)
        self.assertIsNone(report['pitch_tracking_error'])
