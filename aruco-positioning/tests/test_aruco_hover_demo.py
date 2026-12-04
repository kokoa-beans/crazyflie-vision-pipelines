"""Run the complete demo state machine with synthetic camera and radio inputs."""

import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from aruco_hover_demo import (ASCENT_S, CAN_FLY, DESCENT_S, HIGH_LEVEL_ACTIVE, HOLD_S, IN_FLIGHT,
                              LOCKED, STOP_CONFIRM_S, Demo, HoverGuide, KeyboardCut, axis_hold, collect_start,
                              parse_args, read_controls, read_key, run_axis_bench, run_motor_bench, start_frame,
                              wait_for_axis_startup)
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


class PropsOffBenchTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.cf = Mock()
        self.radio = Mock()
        self.values = dict(state=(None, {}), variance=(None, ()), motors=(None, ()), input_s=None)
        config = start_frame([frame(i, i * .15) for i in range(8)], .08)
        self.demo = Demo(self.cf, ExtposBridge(config), .08, .5, clock=lambda: self.now)

    def test_bench_cli_requires_props_off_and_excludes_flight(self):
        args = ['--marker-mm', '40', '--bench', 'tracking']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            with self.assertRaises(SystemExit):
                parse_args(args)
            with self.assertRaises(SystemExit):
                parse_args(args + ['--props-off', '--fly'])
            bench = parse_args(args + ['--props-off'])
            self.assertEqual(bench.rise_cm, 8.)
            self.assertEqual(bench.uri, 'radio://0/90/2M/E7E7E7E704')
            self.assertEqual(parse_args(args + ['--props-off', '--uri', 'radio://test']).uri, 'radio://test')

    def test_terminal_stop_wins_over_start_in_same_read(self):
        reader, writer = os.pipe()
        try:
            os.write(writer, b'tQ')
            with self.assertRaises(KeyboardCut):
                read_key(reader)
        finally:
            os.close(writer)
            os.close(reader)

    def test_cue_window_stop_wins_over_terminal_start(self):
        with TemporaryDirectory() as output, patch('aruco_hover_demo.read_key', return_value=True) as terminal:
            guide = HoverGuide(output, 'manual')
            guide.cue('READY', 'Press T in the terminal.')
            self.assertTrue(guide.current['stop_button'])
            guide.stop.touch()
            with self.assertRaisesRegex(KeyboardCut, 'cue window stop'):
                read_controls(None, guide)
            terminal.assert_not_called()
            guide.finish_bench({'status': 'bench_passed', 'zero_motor_pwm_observed': True})
            self.assertTrue(guide.current['finished'])
            self.assertEqual(guide.current['action'], 'CHECK PASSED')

    def test_start_timeout_reports_short_tracking_streak_and_shows_next_action(self):
        def read_frame():
            index = round(self.now * 10) + 1
            self.now = index / 10
            return dict(frame(index, self.now, eligible=5 <= index <= 10),
                        marker=dict(detected=4 <= index <= 10))

        reference = {}
        with (TemporaryDirectory() as output,
              patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = HoverGuide(output, 'axes')
            with patch.object(guide, 'cue', wraps=guide.cue) as cue:
                with self.assertRaisesRegex(TimeoutError, 'longest usable stretch 0.50 s'):
                    collect_start(Mock(next=read_frame), None, .08, guide, reference)
                actions = {call.args[0] for call in cue.call_args_list}
            self.assertEqual(actions, {'FIND THE TAG', 'CHECK THE TAG', 'HOLD STILL'})
            self.assertTrue(reference['timed_out'])
            self.assertEqual(reference['detected_frames'], 7)
            guide.finish_bench({'status': 'failed', 'start_reference': reference})
            self.assertEqual(guide.current['action'], 'TAG CHECK TIMED OUT')
            self.assertIn('0.50 s of 1 s needed', guide.current['feed'])

    def test_start_retries_a_moving_tag_until_it_settles(self):
        def read_frame():
            index = round(self.now * 10) + 1
            self.now = index / 10
            altitude = .1 * min(self.now, 1.5)
            return dict(frame(index, self.now, altitude=altitude), marker=dict(detected=True))

        with (TemporaryDirectory() as output,
              patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = HoverGuide(output, 'axes')
            with patch.object(guide, 'cue', wraps=guide.cue) as cue:
                config = collect_start(Mock(next=read_frame), None, .08, guide)
            self.assertTrue(any(call.args[0] == 'KEEP THE DRONE STILL' for call in cue.call_args_list))
        self.assertGreaterEqual(self.now, 2.3)
        np.testing.assert_allclose(config['origin_marker_camera_m'], [0, 0, .55])

    def test_tilt_timeout_shows_a_plain_language_fix(self):
        def read_frame():
            index = round(self.now * 10) + 1
            self.now = index / 10
            row = frame(index, self.now)
            row['marker'] = {'detected': True}
            row['pose']['candidates'][0]['rotation_vector_rad'] = [2.6, 0., 0.]
            return row

        reference = {}
        with (TemporaryDirectory() as output,
              patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = HoverGuide(output, 'axes')
            with self.assertRaisesRegex(TimeoutError, 'level check allows 12°'):
                collect_start(Mock(next=read_frame), None, .08, guide, reference)
            guide.finish_bench({'status': 'failed', 'start_reference': reference})
            self.assertEqual(guide.current['action'], 'TAG LOOKS TILTED')
            self.assertIn('Point the phone camera straight up', guide.current['instruction'])
            self.assertIn('12°', reference['last_reference_rejection'])

    def test_bench_start_waits_past_old_timeout_and_restarts_the_five_second_hold(self):
        def read_frame():
            index = round(self.now * 10) + 1
            self.now = index / 10
            visible = index >= 180 and index != 245
            row = frame(index, self.now, eligible=visible)
            row['marker'] = {'detected': visible}
            if index == 200:
                row['pose']['candidates'][0]['rotation_vector_rad'] = [2.6, 0., 0.]
            return row

        reference = {}
        with (TemporaryDirectory() as output,
              patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = HoverGuide(output, 'axes')
            with patch.object(guide, 'cue', wraps=guide.cue) as cue:
                config = collect_start(Mock(next=read_frame), None, .08, guide, reference, bench=True)
        self.assertGreaterEqual(self.now, 29.6)
        self.assertEqual(reference['required_steady_s'], 5.)
        self.assertGreaterEqual(reference['longest_usable_s'], 5.)
        self.assertTrue(all('number' not in call.kwargs for call in cue.call_args_list))
        resets = [call.args[0] for call in cue.call_args_list if call.kwargs['progress'] == (0., 5.)]
        self.assertIn('TAG LOOKS TILTED', resets)
        self.assertIn('FIND THE TAG', resets)
        np.testing.assert_allclose(config['origin_marker_camera_m'], [0, 0, .4])

    def test_axis_bench_rejects_reversed_onboard_direction_without_motion_commands(self):
        for reversed_axis in (False, True):
            with self.subTest(reversed_axis=reversed_axis):
                start = np.zeros((2, 3))
                forward = np.array([[.08, .0, .0], [-.08 if reversed_axis else .08, .0, .0]])
                left = np.array([[.0, .08, .0], [.0, .08, .0]])
                up = np.array([[.0, .0, .08], [.0, .0, .08]])
                with patch('aruco_hover_demo.axis_hold', side_effect=[start, forward, start, left, start, up, start]):
                    report = {}
                    result = run_axis_bench(self.demo, Mock(), self.radio, self.values, None, report)
                self.assertEqual(result, not reversed_axis)
                self.assertEqual(report['axis_results'][0]['passed'], not reversed_axis)
                self.cf.high_level_commander.takeoff.assert_not_called()

    def test_axis_check_stops_when_the_camera_moves_and_the_onboard_estimate_is_fixed(self):
        start = np.zeros((2, 3))
        forward = np.array([[.08, 0., 0.], [0., 0., 0.]])
        with patch('aruco_hover_demo.axis_hold', side_effect=[start, forward, start]) as hold:
            report = {}
            with self.assertRaisesRegex(RuntimeError, 'own position reading barely changed'):
                run_axis_bench(self.demo, Mock(), self.radio, self.values, None, report)
        self.assertEqual(hold.call_count, 3)
        self.assertTrue(np.allclose(report['axis_results'][0]['estimator_delta_m'], 0))

    def test_axis_startup_requires_a_fresh_nonzero_stabilizer_rate(self):
        for rate_after_delay in (0., 1000.):
            with self.subTest(rate_after_delay=rate_after_delay):
                self.now = 1.
                self.values.update(reports_stabilizer_rate=True, axes_startup=(0., {'stabilizer.rtStab': 1000.}))
                report = {'axes_startup': {}}

                def advance(seconds):
                    self.now += seconds
                    rate = rate_after_delay if self.now >= 2. else 0.
                    self.values['axes_startup'] = (self.now, {'stabilizer.rtStab': rate})

                with (patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
                      patch('aruco_hover_demo.time.sleep', side_effect=advance),
                      patch('aruco_hover_demo.read_key', return_value=False)):
                    if rate_after_delay:
                        wait_for_axis_startup(self.demo, self.radio, self.values, None, Mock(), report)
                        self.assertGreaterEqual(self.now, 2.)
                        self.assertEqual(report['axes_startup']['stabilizer_rate_hz'], 1000.)
                    else:
                        with self.assertRaisesRegex(TimeoutError, 'has not started measuring its position'):
                            wait_for_axis_startup(self.demo, self.radio, self.values, None, Mock(), report)
                        self.assertEqual(report['axes_startup']['last_reading']['stabilizer.rtStab'], 0.)
        self.cf.extpos.send_extpos.assert_not_called()
        self.cf.high_level_commander.takeoff.assert_not_called()

    def test_axis_hold_requires_onboard_reception(self):
        def sleep(seconds):
            self.now += seconds
            state = {f'stateEstimate.{axis}': 0. for axis in ('x', 'y', 'z', 'vz')}
            state.update({'supervisor.info': 0, 'stabilizer.yaw': 0.})
            self.values['state'] = (self.now, state)

        cam = Mock(next=lambda: frame(round(self.now * 100), self.now))
        sleep(0.)
        guide = Mock()
        with (patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.time.sleep', side_effect=sleep),
              patch('aruco_hover_demo.read_key', return_value=True)):
            with self.assertRaisesRegex(RuntimeError, 'Too few matching camera and drone readings'):
                axis_hold(self.demo, cam, self.radio, self.values, None, 'HOLD', 2.)
            self.cf.extpos.send_extpos.side_effect = lambda *unused: self.values.update(input_s=self.now)
            positions = axis_hold(self.demo, cam, self.radio, self.values, None, 'HOLD: Keep still.', 2.,
                                  guide=guide, step='3 of 7')
        np.testing.assert_allclose(positions, np.zeros((2, 3)))
        self.cf.high_level_commander.takeoff.assert_not_called()
        self.assertEqual(guide.cue.call_args.args[0], 'HOLD STILL')
        self.assertEqual(guide.cue.call_args.kwargs['stage'], 'Position check • 3 of 7')
        self.assertIn('receiving positions', guide.cue.call_args.kwargs['feed'])

    def exercise_motor_bench(self, test, *, watchdog_works=True):
        last_heartbeat = None
        takeoff_at = None
        cut_at = None
        cover_at = None
        report = {}

        def takeoff(*args):
            nonlocal takeoff_at
            takeoff_at = self.now

        def heartbeat():
            nonlocal last_heartbeat
            last_heartbeat = self.now

        def cut():
            nonlocal cut_at
            cut_at = self.now

        def sample_state():
            active = takeoff_at is not None and self.now - takeoff_at >= .05 and cut_at is None
            status = LOCKED if cut_at is not None else CAN_FLY
            if active:
                status |= HIGH_LEVEL_ACTIVE | IN_FLIGHT
            state = {f'stateEstimate.{axis}': 0. for axis in ('x', 'y', 'z', 'vz')}
            state.update({'supervisor.info': status, 'stabilizer.yaw': 0.})
            self.values.update(state=(self.now, state), motors=(self.now, (100,) * 4 if active else (0,) * 4),
                               variance=(self.now, (.001,) * 3))

        def sleep(seconds):
            self.now += seconds
            if watchdog_works and cut_at is None and last_heartbeat is not None and self.now - last_heartbeat >= 1:
                cut()
            sample_state()

        def key(_):
            if test == 'manual' and cut_at is None and 'motor_pwm_before_cut' in report:
                raise KeyboardCut('test keyboard cut')
            return self.now >= 2.1

        def camera_row():
            nonlocal cover_at
            if test == 'tracking' and cover_at is None and 'motor_pwm_before_cut' in report:
                cover_at = self.now
            visible = cover_at is None or (cut_at is not None and self.now - cut_at >= .15)
            row = frame(round(self.now * 100), self.now, eligible=visible)
            row['marker'] = {'detected': visible}
            return row

        self.cf.supervisor.send_emergency_stop.side_effect = cut
        self.cf.supervisor.send_emergency_stop_watchdog.side_effect = heartbeat
        self.cf.high_level_commander.takeoff.side_effect = takeoff
        self.cf.extpos.send_extpos.side_effect = lambda *unused: self.values.update(input_s=self.now)
        sample_state()
        with (patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.time.sleep', side_effect=sleep),
              patch('aruco_hover_demo.read_key', side_effect=key)):
            passed = run_motor_bench(self.demo, Mock(next=camera_row), self.radio, self.values, None, test, report)
        self.cf.high_level_commander.takeoff.assert_called_once_with(.08, ASCENT_S)
        self.cf.high_level_commander.land.assert_not_called()
        self.assertTrue(passed)
        self.assertTrue(report['supervisor_lock_observed'])
        self.assertTrue(report['zero_motor_pwm_observed'])
        return report

    def test_manual_cut_observes_zero_pwm_after_motors_started(self):
        report = self.exercise_motor_bench('manual')
        self.assertEqual(report['cut_trigger'], 'keyboard')
        self.cf.supervisor.send_emergency_stop.assert_called()

    def test_tracking_cut_stays_latched_when_tag_returns(self):
        report = self.exercise_motor_bench('tracking')
        self.assertEqual(report['cut_trigger'], 'tracking_loss')
        self.assertTrue(report['tag_visible_with_stop_latched'])
        self.cf.supervisor.send_emergency_stop.assert_called()

    def test_onboard_watchdog_stops_without_an_explicit_cut(self):
        report = self.exercise_motor_bench('watchdog')
        self.assertEqual(report['cut_trigger'], 'watchdog_keepalives_withheld')
        self.assertGreater(report['stop_observed_after_s'], .8)
        self.cf.supervisor.send_emergency_stop.assert_not_called()

    def test_watchdog_without_stop_telemetry_fails(self):
        with self.assertRaisesRegex(RuntimeError, 'watchdog stop was not confirmed'):
            self.exercise_motor_bench('watchdog', watchdog_works=False)
