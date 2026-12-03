"""Run the complete demo state machine with synthetic camera and radio inputs."""

import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from aruco_hover_demo import (ASCENT_S, CAN_FLY, DESCENT_S, HIGH_LEVEL_ACTIVE, HOLD_S, IN_FLIGHT,
                              STOP_CONFIRM_S, Demo, start_frame)
from webcam_bench.extpos_bridge import ExtposBridge


def frame(index, now, altitude=0.0, eligible=True, digest=None):
    return dict(capture_index=index, host_payload_received_s=now, jpeg_sha256=digest or str(index),
                pose_quality=dict(position_eligible=eligible, translation_m=[0.0, 0.0, .4 + altitude]),
                pose=dict(candidates=[dict(rotation_vector_rad=[math.pi, 0., 0.], reprojection_rms_px=.1)]))


class HoverDemoTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.index = 0
        self.cf = Mock()
        self.frame = start_frame([frame(i, i * .15) for i in range(8)], .18)
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now)

    def tick(self, altitude=0., status=CAN_FLY, *, start=False, eligible=True, input_s=None):
        self.index += 1
        self.now = self.index * .05
        point = dict(zip(('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'), (0., 0., altitude)))
        point.update({'stateEstimate.vz': 0., 'stabilizer.yaw': 0., 'supervisor.info': status})
        self.demo.tick(frame(self.index, self.now, altitude, eligible),
                       (self.now, point), (self.now, (.001, .001, .001)),
                       self.now if input_s is None else input_s, start)

    def enter_takeoff(self):
        self.tick(start=True)
        self.cf.high_level_commander.takeoff.assert_not_called()
        for _ in range(42):
            self.tick()
        self.tick(start=True)
        self.cf.high_level_commander.takeoff.assert_called_once_with(.18, ASCENT_S)
        self.assertEqual(self.demo.phase, 'takeoff')

    def test_start_alignment_matches_upward_camera_and_body_heading(self):
        np.testing.assert_allclose(self.frame['origin_marker_camera_m'], [0, 0, .4], atol=1e-10)
        np.testing.assert_allclose(self.frame['camera_to_world_rotation'], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-10)
        tilted = frame(0, 0)
        tilted['pose']['candidates'][0]['rotation_vector_rad'] = [2.6, 0., 0.]
        with self.assertRaisesRegex(ValueError, 'level'):
            start_frame([tilted], .18)

    def enter_landing(self):
        self.enter_takeoff()
        for _ in range(round(ASCENT_S / .05) + 2):
            self.tick(.18, CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE)
        self.assertEqual(self.demo.phase, 'hold')
        for _ in range(round(HOLD_S / .05) + 2):
            self.tick(.18, CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE)
        self.assertTrue(self.demo.held)
        self.cf.high_level_commander.land.assert_called_once_with(0., DESCENT_S)
        self.cf.high_level_commander.stop.assert_not_called()

    def test_one_takeoff_hold_and_landing_uses_external_position_without_kill(self):
        self.enter_landing()
        for _ in range(round(DESCENT_S / .05) + 1):
            self.tick(0., CAN_FLY | IN_FLIGHT)
        self.cf.high_level_commander.stop.assert_called_once_with()
        self.assertEqual(self.demo.phase, 'stopping')
        self.tick(0., CAN_FLY)
        self.assertEqual(self.demo.phase, 'landed')
        self.cf.supervisor.send_emergency_stop.assert_not_called()
        self.assertGreater(self.cf.supervisor.send_emergency_stop_watchdog.call_count, 5)
        self.assertGreater(self.cf.extpos.send_extpos.call_count, 5)

    def test_landing_does_not_complete_without_fresh_idle_supervisor_state(self):
        self.enter_landing()
        for _ in range(round(DESCENT_S / .05) + 1):
            self.tick(0., CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE)
        self.assertEqual(self.demo.phase, 'stopping')
        with self.assertRaisesRegex(RuntimeError, 'did not confirm the end of flight'):
            for _ in range(round(STOP_CONFIRM_S / .05) + 1):
                self.tick(0., CAN_FLY | IN_FLIGHT)
        self.assertEqual(self.demo.phase, 'stopping')

    def test_preflight_time_does_not_span_a_stalled_loop(self):
        for _ in range(42):
            self.tick()
        self.index += 4
        self.tick(start=True)
        self.assertEqual(self.demo.healthy_since, self.now)
        self.cf.high_level_commander.takeoff.assert_not_called()

    def test_sustained_tracking_loss_never_uses_a_late_frame_to_resume(self):
        self.enter_takeoff()
        for _ in range(9):
            self.tick(.1, CAN_FLY | IN_FLIGHT, eligible=False)
        before = self.cf.extpos.send_extpos.call_count
        with self.assertRaisesRegex(RuntimeError, 'timed out'):
            self.tick(.1, CAN_FLY | IN_FLIGHT)
        self.demo.abort('tracking loss')
        self.assertEqual(self.cf.supervisor.send_emergency_stop.call_count, 3)
        self.assertEqual(self.cf.extpos.send_extpos.call_count, before)
        self.cf.high_level_commander.land.assert_not_called()

    def test_direct_kill_latches_out_further_control(self):
        self.enter_takeoff()
        watchdog_calls = self.cf.supervisor.send_emergency_stop_watchdog.call_count
        self.demo.abort('keyboard kill')
        self.assertTrue(self.demo.gate.latched)
        with self.assertRaises(RuntimeError):
            self.tick(.1, CAN_FLY | IN_FLIGHT, start=True)
        self.assertEqual(self.cf.supervisor.send_emergency_stop_watchdog.call_count, watchdog_calls)
        self.assertEqual(self.cf.high_level_commander.takeoff.call_count, 1)

    def test_identical_jpeg_does_not_refresh_the_position_lease(self):
        self.enter_takeoff()
        last_received = self.demo.last_pose_s
        duplicate = frame(self.index + 1, self.now + .05, .1, digest=self.demo.last_digest)
        self.now += .05
        self.demo.feed(duplicate)
        self.assertEqual(self.demo.last_pose_s, last_received)

    def test_stale_external_position_reception_never_enables_takeoff(self):
        for _ in range(55):
            self.tick(start=True, input_s=0.)
        self.cf.high_level_commander.takeoff.assert_not_called()
        self.cf.supervisor.send_emergency_stop_watchdog.assert_not_called()
