import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from webcam_bench.bench_alignment import fit_diagnostic_frame, stable_center
from webcam_bench.extpos_bridge import ExtposBridge
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
import integrated_estimator_bench as bench
from follower_bench import gate_proposal


POINTS = dict(origin=[1, 2, 3], up=[1, 1.8, 3], forward=[1, 2, 3.2], left=[.8, 2, 3])


def frame(t, index=1, eligible=True):
    return dict(host_payload_received_s=t, capture_index=index,
                pose_quality=dict(position_eligible=eligible, translation_m=[1, 2, 3]))


class AlignmentTests(unittest.TestCase):
    def test_sideways_camera_fit_checks_independent_left_and_requires_confirmation(self):
        config = fit_diagnostic_frame(**POINTS)
        self.assertFalse(config['alignment_confirmed'])
        with self.assertRaises(ValueError):
            ExtposBridge(config)
        config['alignment_confirmed'] = True
        adapter = ExtposBridge(config)
        for actual, expected in zip(adapter.rotation, [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]):
            for a, b in zip(actual, expected):
                self.assertAlmostEqual(a, b)
        self.assertAlmostEqual(config['diagnostic_direction_checks']['left'][1], .2)

    def test_ambiguous_short_nonperpendicular_and_wrong_left_fail(self):
        for key, value in [('up', [1, 2, 3]), ('forward', [1, 1.8, 3]), ('left', [1.2, 2, 3])]:
            points = POINTS.copy(); points[key] = value
            with self.assertRaises(ValueError):
                fit_diagnostic_frame(**points)

    def test_stationary_samples_need_enough_points_and_bounded_spread(self):
        self.assertEqual(stable_center([[1, 2, 3]]*12), [1, 2, 3])
        for samples in ([[1, 2, 3]]*11, [[1, 2, 3]]*12+[[1.1, 2, 3]]):
            with self.assertRaises(ValueError):
                stable_center(samples)

    def test_each_direction_uses_its_measured_start_without_relaxing_angles(self):
        points = POINTS.copy()
        starts = dict(up=POINTS['origin'], forward=[1, 1.94, 3], left=[1, 2.06, 3])
        points['forward'] = [1, 1.94, 3.2]
        points['left'] = [.8, 2.06, 3]
        with self.assertRaises(bench.DirectionAlignmentError):
            fit_diagnostic_frame(**points)
        result = fit_diagnostic_frame(**points, direction_origins=starts)
        self.assertFalse(result['alignment_confirmed'])
        for name, expected in [('up', [0, 0, .2]), ('forward', [.2, 0, 0]), ('left', [0, .2, 0])]:
            for a, b in zip(result['diagnostic_direction_checks'][name], expected):
                self.assertAlmostEqual(a, b)


class SessionTests(unittest.TestCase):
    def test_plan_only_and_default_open_no_hardware_or_subprocess(self):
        for flags in ([], ['--plan-only', '--bench-radio'], ['--plan-only', '--bench-radio', '--with-follower']):
            with tempfile.TemporaryDirectory() as tmp:
                output = Path(tmp)/'run'
                with patch.object(sys, 'argv', ['bench', '--output', str(output)]+flags), \
                        patch('builtins.input', side_effect=AssertionError('prompt')), \
                        patch.object(bench, 'run_session', side_effect=AssertionError('hardware')), \
                        patch.object(bench.subprocess, 'Popen', side_effect=AssertionError('capture')), \
                        contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(bench.main(), 0)
                report = json.loads((output/'summary.json').read_text())
                self.assertEqual(report['mode'], 'plan_only')
                self.assertEqual(report['positions_sent'], 0)
                self.assertTrue(report['automatic_stages'])
                self.assertEqual(report['start_delay_seconds'], 10)
                if '--with-follower' in flags:
                    self.assertEqual(report['planned_stages'][-1], 'combined_follower')
                    self.assertEqual(report['motor_commands_sent'], 0)

    def test_live_missing_arrangement_or_uri_fails_before_hardware(self):
        with patch.object(sys, 'argv', ['bench', '--bench-radio']), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                bench.main()

    def test_mixed_motor_safety_requires_explicit_fresh_confirmation(self):
        for response in ('', 'ready', 'yes'):
            with patch('builtins.input', return_value=response), contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(KeyboardInterrupt):
                    bench.confirm_safety('mixed-two-two')
        with patch('builtins.input', return_value='disabled'), contextlib.redirect_stdout(io.StringIO()):
            self.assertIn('OTHER TWO', bench.confirm_safety('mixed-two-two'))
        with self.assertRaises(ValueError):
            bench.confirm_safety('unknown')

    def test_each_ready_needs_exact_response_and_five_second_countdown(self):
        with patch('builtins.input', side_effect=['', 'yes', 'ready']) as prompt, \
                patch.object(bench.time, 'sleep') as sleep, contextlib.redirect_stdout(io.StringIO()):
            bench.ready('test')
        self.assertEqual(prompt.call_count, 3)
        self.assertEqual(sleep.call_count, 5)
        with patch('builtins.input', return_value='q'), patch.object(bench.time, 'sleep') as sleep:
            with self.assertRaises(KeyboardInterrupt):
                bench.ready('test')
        sleep.assert_not_called()

    def test_auto_stage_skips_input_but_initial_start_still_waits(self):
        guide = Mock(); guide.automatic = True
        with patch('builtins.input', side_effect=AssertionError('routine prompt')):
            bench.ready('next test', guide, 'return to START')
        guide.countdown.assert_called_once_with('next test', 'return to START')
        with patch('builtins.input', side_effect=['ready']) as prompt:
            bench.ready('begin session', guide, force_manual=True)
        self.assertEqual(prompt.call_count, 1)

    def test_parameter_setup_is_opt_in_and_restricted(self):
        cf = Mock(); values = {'stabilizer.estimator': '1'}
        cf.param.get_value.side_effect = values.__getitem__
        cf.param.set_value.side_effect = lambda key, value: values.update({key: value})
        with self.assertRaises(RuntimeError):
            bench.configure_estimator(cf, False, [])
        cf.param.set_value.assert_not_called()
        writes = []
        bench.configure_estimator(cf, True, writes)
        with patch.object(bench.time, 'sleep'):
            bench.reset_estimator(cf, True, writes)
        self.assertEqual(writes, [['stabilizer.estimator', '2'], ['kalman.resetEstimation', '1'], ['kalman.resetEstimation', '0']])
        self.assertEqual(cf.commander.mock_calls, [])
        self.assertEqual(cf.supervisor.mock_calls, [])

    def test_feed_sends_only_current_accepted_rows_never_repeats_idle_or_stale(self):
        config = fit_diagnostic_frame(**POINTS); config['alignment_confirmed'] = True
        camera = Mock(); camera.next.side_effect = [frame(.02), None, frame(.20, 2, False), frame(-1, 3)]
        sink, events = Mock(), io.StringIO()
        # start, loop test, row clock; each loop gets explicit monotonic times.
        ticks = [0, .01, .03, .1, .11, .2, .21, .3, .31, .5]
        with patch.object(bench.time, 'monotonic', side_effect=ticks), patch.object(bench.time, 'sleep'), \
                patch('select.select', return_value=([], [], [])), contextlib.redirect_stdout(io.StringIO()):
            result = bench.feed_phase(camera, ExtposBridge(config), sink, {}, Mock(), 'test', .4, events)
        self.assertEqual(result, dict(positions_sent=1, blocked=2, idle_polls=1))
        sink.assert_called_once_with(0, 0, 0)
        self.assertEqual(len(events.getvalue().splitlines()), 3)

    def test_radio_loss_prevents_delivery(self):
        config = fit_diagnostic_frame(**POINTS); config['alignment_confirmed'] = True
        sink, camera = Mock(), Mock()
        with self.assertRaises(RuntimeError):
            bench.feed_phase(camera, ExtposBridge(config), sink, {}, Mock(side_effect=RuntimeError('link lost')),
                             'test', 1, io.StringIO())
        sink.assert_not_called(); camera.next.assert_not_called()

    def test_latency_phase_logs_send_call_only_for_delivered_frames(self):
        config = fit_diagnostic_frame(**POINTS); config['alignment_confirmed'] = True
        camera = Mock()
        camera.next.side_effect = [frame(.02), frame(.10, 2, False)]
        events = io.StringIO()
        ticks = [0., .025, .03, .031, .033, .105, .11, .111, .6]
        with patch.object(bench.time, 'monotonic', side_effect=ticks), \
                patch('select.select', return_value=([], [], [])), contextlib.redirect_stdout(io.StringIO()):
            bench.feed_phase(camera, ExtposBridge(config), Mock(), {}, Mock(), 'latency_sweep', .5, events)
        delivered, blocked = map(json.loads, events.getvalue().splitlines())
        self.assertEqual(delivered['host_send_call_started_s'], .031)
        self.assertEqual(delivered['host_send_call_finished_s'], .033)
        self.assertNotIn('host_send_call_started_s', blocked)

    def test_combined_phase_suppresses_command_on_marker_rejection_and_both_timeouts(self):
        config = fit_diagnostic_frame(**POINTS); config['alignment_confirmed'] = True
        camera = Mock()
        camera.next.side_effect = [frame(.02), frame(.1, 2, False), frame(.18, 3), None, frame(.42, 4)]
        sink, events, commands = Mock(), io.StringIO(), io.StringIO()
        follower = Mock()
        model = dict(status='model_proposal', reason='approach', forward_m_s=.06, yaw_deg_s=0., motor_commands_sent=0)
        samples = iter(zip([.03, .11, .19, .40, .43], ['model_proposal']*4+['expired']))
        def sample(position):
            now, status = next(samples)
            return gate_proposal(dict(model, status=status), position, now)
        follower.sample.side_effect = sample
        ticks = [0, .025, .03, .105, .11, .185, .19, .395, .40, .425, .43, .55]
        with patch.object(bench.time, 'monotonic', side_effect=ticks), patch.object(bench.time, 'sleep'), \
                patch('select.select', return_value=([], [], [])), contextlib.redirect_stdout(io.StringIO()):
            counts = bench.feed_phase(camera, ExtposBridge(config), sink, {}, Mock(), 'combined_follower',
                                      .5, events, follower=follower, proposal_log=commands)
        rows = [json.loads(line) for line in commands.getvalue().splitlines()]
        self.assertEqual([r['forward_m_s'] for r in rows], [.06, 0., .06, 0., 0.])
        self.assertEqual([r['position_status'] for r in rows],
                         ['position_current', 'XYZ_rejected', 'position_current', 'position_expired', 'position_current'])
        self.assertEqual(counts['positions_sent'], 3)
        self.assertEqual(counts['both_current_rows'], 2)
        self.assertEqual(counts['nonzero_proposal_rows'], 2)
        self.assertTrue(all(r['motor_commands_sent'] == 0 for r in rows))

    def test_cover_test_prints_timed_show_cover_uncover_instructions(self):
        config = fit_diagnostic_frame(**POINTS); config['alignment_confirmed'] = True
        camera, terminal = Mock(), io.StringIO()
        camera.next.side_effect = [frame(.01), frame(5.01, 2), frame(12.01, 3)]
        ticks = [0, .01, .02, 5.01, 5.02, 12.01, 12.02, 31]
        with patch.object(bench.time, 'monotonic', side_effect=ticks), \
                patch('select.select', return_value=([], [], [])), contextlib.redirect_stdout(terminal):
            bench.feed_phase(camera, ExtposBridge(config), Mock(), {}, Mock(), 'cover_recovery', 30, io.StringIO())
        actions = [line for line in terminal.getvalue().splitlines() if line.startswith('ACTION')]
        self.assertEqual(len(actions), 3)
        self.assertIn('SHOW the marker', actions[0])
        self.assertIn('COVER the marker NOW', actions[1])
        self.assertIn('UNCOVER the marker NOW', actions[2])

    def test_fresh_position_rejects_stale_future_rejected_and_nonfinite(self):
        self.assertEqual(bench.fresh_position(frame(10), 10.05), [1, 2, 3])
        for row, now in [(frame(10), 11), (frame(10), 9), (frame(10, eligible=False), 10.05)]:
            self.assertIsNone(bench.fresh_position(row, now))
        bad = frame(10); bad['pose_quality']['translation_m'][0] = float('nan')
        self.assertIsNone(bench.fresh_position(bad, 10.05))

    def test_center_collection_uses_only_new_consecutive_fresh_points(self):
        clock = [0.0]
        camera = Mock()
        def next_row():
            clock[0] += .1
            index = round(clock[0]*10)
            # A rejection breaks the first short accepted segment.
            return frame(clock[0], index=index, eligible=index != 5)
        camera.next.side_effect = next_row
        with patch.object(bench.time, 'monotonic', side_effect=lambda: clock[0]+.01), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(bench.collect_center(camera, Mock()), [1, 2, 3])
        camera.reset_tail.assert_called_once()
        self.assertGreaterEqual(clock[0], 2.6)

    def test_move_after_countdown_then_settle_uses_full_stable_window(self):
        clock = [0.0]
        camera, audit = Mock(), io.StringIO()
        def next_row():
            clock[0] += .1
            row = frame(clock[0], index=round(clock[0]*10))
            row['pose_quality']['translation_m'][0] += .5*min(clock[0], 3)
            return row
        camera.next.side_effect = next_row
        with patch.object(bench.time, 'monotonic', side_effect=lambda: clock[0]+.01), \
                contextlib.redirect_stdout(io.StringIO()):
            center = bench.collect_center(camera, Mock(), audit=audit, label='up')
        self.assertEqual(center, [2.5, 2, 3])
        self.assertGreaterEqual(clock[0], 4.9)
        windows = [json.loads(line) for line in audit.getvalue().splitlines()]
        self.assertEqual(windows[0]['status'], 'moving_or_variable')
        self.assertEqual(windows[-1]['status'], 'accepted')
        self.assertGreaterEqual(windows[-1]['span_s'], 2)
        self.assertGreaterEqual(windows[-1]['sample_count'], 12)
        self.assertLessEqual(windows[-1]['max_radius_model_m'], .03)

    def test_continuous_motion_never_passes_stationary_screen(self):
        clock = [0.0]
        camera, audit = Mock(), io.StringIO()
        def next_row():
            clock[0] += .1
            row = frame(clock[0], index=round(clock[0]*10))
            row['pose_quality']['translation_m'][0] += .5*clock[0]
            return row
        camera.next.side_effect = next_row
        with patch.object(bench.time, 'monotonic', side_effect=lambda: clock[0]+.01), \
                contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(bench.AlignmentNotStable):
                bench.collect_center(camera, Mock(), audit=audit, label='up')
        self.assertTrue(all(json.loads(line)['status'] != 'accepted' for line in audit.getvalue().splitlines()))

    def test_alignment_timeout_retries_only_endpoint_without_reconnecting(self):
        camera, report = Mock(), {}
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(bench, 'ready') as ready, \
                    patch.object(bench, 'collect_center', side_effect=[bench.AlignmentNotStable('not settled'), [1, 2, 3]]), \
                    patch('builtins.input', side_effect=['', 'retry']), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bench.sample_alignment_point(camera, Mock(), 'up', 'move then hold', Path(tmp), report), [1, 2, 3])
        self.assertEqual(ready.call_count, 2)
        self.assertEqual([a['status'] for a in report['alignment_attempts']], ['not_stable', 'accepted'])
        camera.start.assert_not_called()
        self.assertEqual(report['current_stage'], 'align_up')

    def test_automatic_alignment_retries_are_bounded_and_require_no_typing(self):
        guide = Mock(); guide.automatic = True
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(bench, 'ready') as ready, \
                    patch.object(bench, 'collect_center', side_effect=bench.AlignmentNotStable('not settled')), \
                    patch('builtins.input', side_effect=AssertionError('retry prompt')), contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(bench.AlignmentNotStable):
                    bench.sample_alignment_point(Mock(), Mock(), 'up', 'move then hold', Path(tmp), {}, guide)
        self.assertEqual(ready.call_count, 3)

    def test_direction_sample_does_not_accept_start_before_operator_moves(self):
        clock = [0.0]
        camera = Mock()
        def next_row():
            clock[0] += .1
            row = frame(clock[0], index=round(clock[0]*10))
            if clock[0] >= 3:
                row['pose_quality']['translation_m'][0] += .2
            return row
        camera.next.side_effect = next_row
        with patch.object(bench.time, 'monotonic', side_effect=lambda: clock[0]+.01), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(bench.collect_center(camera, Mock(), start_origin=[1, 2, 3]), [1.2, 2, 3])
        self.assertGreaterEqual(clock[0], 4.9)

    def test_failed_direction_retries_only_that_pair_without_reconnecting(self):
        from webcam_bench.bench_alignment import diagnostic_axes, subtract
        guide = Mock(); guide.automatic = True
        report = dict(alignment_points_camera_m=dict(origin=POINTS['origin'], up=POINTS['up']),
                      alignment_direction_origins_camera_m=dict(up=POINTS['origin']))
        def validate(label, center, start):
            diagnostic_axes(subtract(POINTS['up'], POINTS['origin']), subtract(center, start))
        camera = Mock()
        samples = [POINTS['origin'], [1, 1.85, 3.15], POINTS['origin'], POINTS['forward']]
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(bench, 'ready') as ready, patch.object(bench, 'collect_center', side_effect=samples), \
                    patch('builtins.input', side_effect=AssertionError('routine prompt')), contextlib.redirect_stdout(io.StringIO()):
                point = bench.sample_alignment_point(camera, Mock(), 'forward', 'hold start then move', Path(tmp), report, guide, validate)
        self.assertEqual(point, POINTS['forward'])
        self.assertEqual([a['status'] for a in report['alignment_attempts']], ['direction_check_failed', 'accepted'])
        self.assertEqual(ready.call_count, 2)
        self.assertEqual(report['alignment_direction_origins_camera_m']['up'], POINTS['origin'])
        camera.start.assert_not_called()

    def mock_run(self, output, confirm='aligned', feed_interrupt=False, automatic=False):
        cf, cfg, scf = Mock(), Mock(), Mock()
        cf.param.get_value.side_effect = lambda name: '2' if name == 'stabilizer.estimator' else '0'
        cf.log.toc.toc = {}
        scf.cf = cf; scf.is_link_open.return_value = True; scf.is_params_updated.return_value = True
        context = Mock(); context.__enter__ = Mock(return_value=scf); context.__exit__ = Mock(return_value=False)
        callback = []
        cfg.data_received_cb.add_callback.side_effect = callback.append
        cfg.start.side_effect = lambda: callback[0](1, {f'stateEstimate.{a}': 0.0 for a in 'xyz'}, cfg)
        cflib = ModuleType('cflib'); crtp = ModuleType('cflib.crtp'); crtp.init_drivers = Mock(); cflib.crtp = crtp
        crazy = ModuleType('cflib.crazyflie'); crazy.Crazyflie = Mock(return_value=cf)
        sync = ModuleType('cflib.crazyflie.syncCrazyflie'); sync.SyncCrazyflie = Mock(return_value=context)
        log = ModuleType('cflib.crazyflie.log'); log.LogConfig = Mock(return_value=cfg)
        modules = {'cflib': cflib, 'cflib.crtp': crtp, 'cflib.crazyflie': crazy,
                   'cflib.crazyflie.syncCrazyflie': sync, 'cflib.crazyflie.log': log}
        report = dict(parameter_writes=[], estimator_samples=0, phases=[], positions_sent=0, operator_notes={})
        def feed(camera, bridge, send, *args, counts, guide=None, follower=None, proposal_log=None):
            send(0, 0, 0); counts['positions_sent'] += 1
            if feed_interrupt:
                raise KeyboardInterrupt
            return counts
        args = SimpleNamespace(motor_safety='mixed-two-two', configure_ekf=False, host='test', uri='radio://test', phase_seconds=30,
                               manual_stages=not automatic, stage_delay=10, no_cue_window=False, with_follower=False, camera_relative=False)
        answers = ['disabled', confirm, 'notes at end'] if automatic else ['disabled', confirm, '', '', '']
        with patch.dict(sys.modules, modules), patch.object(bench, 'ready') as ready, \
                patch.object(bench, 'StageGuide') as guides, \
                patch('builtins.input', side_effect=answers), \
                patch.object(bench, 'LiveCamera') as camera, patch.object(bench, 'collect_center', side_effect=[
                    POINTS['origin'], POINTS['origin'], POINTS['up'], POINTS['origin'], POINTS['forward'],
                    POINTS['origin'], POINTS['left']]), \
                patch.object(bench, 'feed_phase', side_effect=feed), contextlib.redirect_stdout(io.StringIO()):
            guides.return_value.automatic = automatic
            if confirm != 'aligned' or feed_interrupt:
                with self.assertRaises(KeyboardInterrupt):
                    bench.run_session(args, output, report)
            else:
                bench.run_session(args, output, report)
            camera.return_value.close.assert_called_once()
        return cf, cfg, ready, report

    def test_mock_automatic_session_defers_all_phase_notes_until_end(self):
        with tempfile.TemporaryDirectory() as tmp:
            cf, cfg, ready, report = self.mock_run(Path(tmp), automatic=True)
        self.assertEqual(report['positions_sent'], 3)
        self.assertTrue(all(note is None for note in report['operator_notes'].values()))
        self.assertEqual(report['session_notes'], 'notes at end')
        cf.supervisor.send_arming_request.assert_not_called()

    def test_mock_full_radio_flow_logs_first_and_never_arms_or_commands_motion(self):
        with tempfile.TemporaryDirectory() as tmp:
            cf, cfg, ready, report = self.mock_run(Path(tmp))
            self.assertTrue(json.loads((Path(tmp)/'diagnostic_transform.json').read_text())['alignment_confirmed'])
            self.assertEqual(len((Path(tmp)/'estimator.jsonl').read_text().splitlines()), 1)
        self.assertEqual(report['positions_sent'], 3)
        self.assertEqual(ready.call_count, 9)  # connect, camera, four directions, three tests
        cf.extpos.send_extpos.assert_called()
        cf.param.set_value.assert_not_called()
        self.assertEqual(cf.commander.mock_calls, [])
        self.assertEqual(cf.high_level_commander.mock_calls, [])
        self.assertEqual(cf.supervisor.mock_calls, [])
        cfg.stop.assert_called_once()

    def test_unconfirmed_alignment_never_sends(self):
        with tempfile.TemporaryDirectory() as tmp:
            cf, cfg, ready, report = self.mock_run(Path(tmp), confirm='no')
            self.assertFalse((Path(tmp)/'diagnostic_transform.json').exists())
        cf.extpos.send_extpos.assert_not_called(); cfg.stop.assert_called_once()

    def test_interrupted_feed_keeps_actual_position_count(self):
        with tempfile.TemporaryDirectory() as tmp:
            cf, cfg, ready, report = self.mock_run(Path(tmp), feed_interrupt=True)
        self.assertEqual(report['positions_sent'], 1)
        self.assertEqual(report['phases'][0]['positions_sent'], 1)
        cfg.stop.assert_called_once()


if __name__ == '__main__':
    unittest.main()
