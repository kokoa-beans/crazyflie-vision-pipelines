"""Run the complete demo state machine with synthetic camera and radio inputs."""

from collections import deque
import csv
import io
import json
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
import tempfile
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from aruco_hover_demo import (FOLLOW_MAX_HEADING_DEG, FOLLOW_TURN_S, LAND_BELOW_PAD_M, LAND_VERIFY_S, ASCENT_S, CAN_FLY, DESCENT_S, FASTER_ASCENT_S, HEIGHT_SETTLE_S, HEIGHT_WAIT_S, HIGH_LEVEL_ACTIVE,
                              HOLD_S, IN_FLIGHT, LIFTOFF_REPORT_FIELDS,
                              LIFTOFF_TRACE_SAMPLES, LOCKED, STOP_CONFIRM_S, THRUST_BASE_PARAM, BOOST_PARAM,
                              BLEND_PARAM, Demo, HoverGuide, KeyboardCut,
                              OnboardLiftoff, OnboardLimit, apply_flight_parameters, check_battery, collect_start,
                              parse_args, read_controls, read_key, run_loop, run_motor_bench, run_vertical_sweep,
                              run_simulated_liftoff, save_lift_telemetry, start_frame, telemetry, wait_for_axis_startup)
from webcam_bench.extpos_bridge import ExtposBridge
from webcam_bench.hover_video import export_hover_video
from webcam_bench.launch_telemetry import DIAGNOSTIC_BLOCKS, LaunchTrace
from webcam_bench.simulated_liftoff import SimulatedLiftoff


def frame(index, now, altitude=0.0, eligible=True, digest=None):
    return dict(capture_index=index, host_payload_received_s=now, jpeg_sha256=digest or str(index),
                pose_quality=dict(position_eligible=eligible, translation_m=[0.0, 0.0, .4 + altitude]),
                pose=dict(candidates=[dict(rotation_vector_rad=[math.pi, 0., 0.], reprojection_rms_px=.1)]))


class SimulatedLiftoffTests(unittest.TestCase):
    def test_direct_thrust_hands_off_and_completes_hover_at_either_height_limit(self):
        for rise in (.08, .25):
            with self.subTest(rise=rise):
                result = run_simulated_liftoff(rise, .5)
                self.assertEqual(result['status'], 'simulated')
                self.assertEqual(result['phase'], 'landed')
                self.assertTrue(result['hold_completed'])
                self.assertEqual(result['max_thrust_fraction'], 1.)
                self.assertGreaterEqual(result['handoff_rise_cm'], 1.)
                self.assertLess(result['boost_seconds'], .1)
                self.assertAlmostEqual(result['peak_rise_cm'], rise * 100, delta=1.)

    def test_direct_thrust_times_out_if_the_model_never_lifts(self):
        model = SimulatedLiftoff(full_thrust_acceleration_m_s2=0.)
        result = run_simulated_liftoff(.08, .5, simulator=model)
        self.assertEqual(result['status'], 'simulation_failed')
        self.assertEqual(result['phase'], 'killed')
        self.assertEqual(result['boost_seconds'], .5)
        self.assertIsNone(result['handoff_rise_cm'])
        self.assertFalse(model.height_control_active)

    def test_delayed_lift_times_out_at_shorter_limit_and_hands_off_at_clearance_with_longer_limit(self):
        short = SimulatedLiftoff(pad_delay_ms=380, boost_limit_ms=100)
        result = run_simulated_liftoff(.08, .5, simulator=short)
        self.assertEqual(result['status'], 'simulation_failed')
        self.assertEqual(result['boost_seconds'], .1)
        self.assertIsNone(result['handoff_rise_cm'])

        longer = SimulatedLiftoff(pad_delay_ms=380)
        result = run_simulated_liftoff(.08, .5, simulator=longer)
        self.assertEqual(result['status'], 'simulated')
        self.assertEqual(result['boost_seconds'], .46)
        self.assertGreaterEqual(result['handoff_rise_cm'], 1.)
        self.assertTrue(result['hold_completed'])
        self.assertEqual(result['phase'], 'landed')

    def test_camera_delay_missing_frames_and_disagreement(self):
        delayed = run_simulated_liftoff(.08, .5, simulator=SimulatedLiftoff(
            frame_delay_ms=10, camera_launch_offset_m=.009))
        self.assertEqual(delayed['status'], 'simulated')
        events = delayed['liftoff']
        self.assertEqual(events['boost_to_clearance_s'], .09)
        self.assertGreater(events['handoff_to_hover_s'], 0.)
        self.assertEqual(events['clearance_confirmed_s'], events['boost_end_s'])
        for options, reason in ((dict(frame_delay_ms=20), 'flight_envelope'),
                                (dict(frame_delay_ms=70), 'tracking_lost'),
                                (dict(drop_frames=True), 'tracking_lost'),
                                (dict(frame_delay_ms=10, camera_bias_m=.013), 'height_disagreement')):
            with self.subTest(options=options):
                outcome = run_simulated_liftoff(.08, .5, simulator=SimulatedLiftoff(**options))
                self.assertEqual(outcome['status'], 'simulation_failed')
                self.assertEqual(outcome['liftoff']['outcome'], reason)
                self.assertIsNone(outcome['liftoff']['hover_entry_s'])
                self.assertNotIn('boost_to_clearance_s', outcome['liftoff'])

    def test_direct_thrust_mode_excludes_hardware_modes(self):
        args = ['--simulate-direct-liftoff', '--rise-cm', '8']
        self.assertTrue(parse_args(args).simulate_direct_liftoff)
        with patch('sys.stderr'):
            for hardware_mode in (['--fly'], ['--bench', 'manual', '--props-off']):
                with self.subTest(mode=hardware_mode), self.assertRaises(SystemExit):
                    parse_args(args + hardware_mode)

    def test_simulated_boost_settings_require_simulation_and_valid_timing(self):
        simulated = ['--simulate-direct-liftoff', '--rise-cm', '8']
        settings = ['--sim-pad-delay-ms', '120', '--sim-boost-limit-ms', '220']
        args = parse_args(simulated + settings)
        self.assertEqual((args.sim_pad_delay_ms, args.sim_boost_limit_ms), (120, 220))
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            for hardware in (['--fly'], ['--bench', 'manual', '--props-off']):
                for tuning in (settings[:2], settings[2:]):
                    with self.subTest(hardware=hardware, tuning=tuning), self.assertRaises(SystemExit):
                        parse_args(hardware + ['--marker-mm', '40', '--rise-cm', '8'] + tuning)
            for tuning in (['--sim-pad-delay-ms', '-10'], ['--sim-boost-limit-ms', '0'],
                           ['--sim-boost-limit-ms', '25'], ['--sim-boost-limit-ms', '1010']):
                with self.subTest(tuning=tuning), self.assertRaises(SystemExit):
                    parse_args(simulated + tuning)


class LiftTelemetryTests(unittest.TestCase):
    def test_every_diagnostic_block_fits_one_radio_packet_with_firmware_types(self):
        small = {'stabilizer.liftPulse': ('uint8_t', '<B'), 'stabilizer.liftMode': ('uint8_t', '<B'),
                 'ctrltarget.mode_x': ('uint8_t', '<B'), 'ctrltarget.mode_y': ('uint8_t', '<B'),
                 'ctrltarget.mode_z': ('uint8_t', '<B'), 'pm.state': ('int8_t', '<b'),
                 'radio.rssi': ('uint8_t', '<B'), 'stateEstimateZ.z': ('int16_t', '<h'),
                 'stateEstimateZ.vz': ('int16_t', '<h'), 'stabilizer.rtStab': ('uint16_t', '<H'),
                 'stabilizer.intToOut': ('uint32_t', '<I'), 'kalman.rtUpdate': ('uint16_t', '<H'),
                 'crtp.rxRate': ('uint16_t', '<H'), 'crtp.txRate': ('uint16_t', '<H')}
        toc = {}
        for _, _, fields in DIAGNOSTIC_BLOCKS:
            for field in fields:
                group, name = field.split('.')
                ctype, pytype = small.get(field, ('float', '<f'))
                toc.setdefault(group, {})[name] = SimpleNamespace(ctype=ctype, pytype=pytype)
        trace = LaunchTrace()
        configured = {name: fields for name, _, fields in trace.configure(toc, {})}
        self.assertEqual(trace.errors, {})
        self.assertEqual(trace.missing, [])
        self.assertEqual(set(configured), {name for name, _, _ in DIAGNOSTIC_BLOCKS})
        self.assertIn('stateEstimateZ.vz', configured['liftoff'])
        self.assertIn('posCtl.VZi', configured['pid_z'])
        self.assertIn('posCtl.targetVX', configured['pid_xy'])

    def test_launch_trace_aligns_packets_and_reports_missing_firmware_fields(self):
        module = ModuleType('cflib.crazyflie.log')
        module.LogConfig = Mock(side_effect=lambda name, period: Mock())
        cf = Mock()
        float_element = SimpleNamespace(ctype='float', pytype='<f')
        cf.log.toc.toc = {
            'stabilizer': dict(roll=float_element, liftPulse=SimpleNamespace(ctype='uint8_t', pytype='<B'),
                               liftMode=SimpleNamespace(ctype='uint8_t', pytype='<B'),
                               liftCmd=float_element, thrust=float_element),
            'ctrltarget': dict(z=float_element, vz=float_element),
        }
        cf.param.values = {'stabilizer': {'controller': '1'}}
        trace = LaunchTrace()
        lift_data = {'stabilizer.liftPulse': 1, 'stabilizer.liftMode': 1,
                     'stabilizer.liftCmd': 60000., 'stabilizer.thrust': 36000.,
                     'ctrltarget.z': .04, 'ctrltarget.vz': .32}
        with patch.dict(sys.modules, {module.__name__: module}), \
                patch('aruco_hover_demo.time.monotonic', return_value=100.25):
            with telemetry(cf, lift_samples=[], trace=trace) as values:
                self.assertEqual(module.LogConfig.call_args.args, ('ArUco attitude', 50))
                lift = cf.log.add_config.call_args_list[-2].args[0]
                self.assertEqual([call.args[0] for call in lift.add_variable.call_args_list], list(lift_data))
                lift.data_received_cb.add_callback.call_args.args[0](123, lift_data, lift)
                attitude = cf.log.add_config.call_args.args[0]
                attitude.add_variable.assert_called_once_with('stabilizer.roll')
                attitude.data_received_cb.add_callback.call_args.args[0](123, {'stabilizer.roll': 2.5}, attitude)
                attitude.error_cb.add_callback.call_args.args[0](attitude, 'lost')
                self.assertNotIn('error', values)
        trace.record('aruco_sent', 100.20, capture_index=7, xyz_m=[.01, .02, 0.])
        report = {'takeoff_host_s': 100.}
        with TemporaryDirectory() as directory:
            output = Path(directory)
            trace.save(output, report)
            packet, lift, attitude = [json.loads(line) for line in
                                      (output / 'launch_telemetry.jsonl').read_text().splitlines()]
            inventory = json.loads((output / 'telemetry_inventory.json').read_text())
        self.assertEqual(packet['capture_index'], 7)
        self.assertEqual({field: lift[field] for field in lift_data}, lift_data)
        self.assertEqual(lift['onboard_ms'], 123)
        self.assertEqual(attitude['stabilizer.roll'], 2.5)
        self.assertEqual(attitude['seconds_from_takeoff'], .25)
        self.assertIn('controller.roll', inventory['missing_fields'])
        self.assertEqual(inventory['parameters']['stabilizer.controller'], '1')
        self.assertEqual(inventory['block_errors'], {'attitude': 'lost'})

    def test_lift_packet_is_saved_as_one_takeoff_relative_row(self):
        module = ModuleType('cflib.crazyflie.log')
        module.LogConfig = Mock(side_effect=lambda name, period: Mock())
        cf = Mock()
        lift, bench = [], []
        report = {'takeoff_host_s': 100.}
        data = {'stateEstimate.z': .01, 'ctrltarget.z': .06, 'stabilizer.thrust': 25000.,
                'motor.m1': 25001, 'motor.m2': 25002, 'motor.m3': 25003, 'motor.m4': 25004}
        with patch.dict(sys.modules, {module.__name__: module}), \
                patch('aruco_hover_demo.time.monotonic', return_value=100.25):
            with telemetry(cf, bench_samples=bench, lift_samples=lift) as values:
                self.assertEqual(module.LogConfig.call_count, 3)
                self.assertEqual(module.LogConfig.call_args.args, ('ArUco lift diagnostics', 50))
                config = cf.log.add_config.call_args.args[0]
                self.assertEqual([call.args[0] for call in config.add_variable.call_args_list], list(data))
                config.data_received_cb.add_callback.call_args.args[0](123, data, config)
                self.assertEqual(values['motors'], (100.25, (25001, 25002, 25003, 25004)))
        config.stop.assert_called_once()
        self.assertEqual(bench, lift)
        with TemporaryDirectory() as directory:
            output = Path(directory)
            save_lift_telemetry(output, lift, report, None)
            with (output / report['lift_telemetry']['path']).open(newline='') as stream:
                row, = csv.DictReader(stream)
            self.assertEqual({name: float(value) for name, value in row.items()},
                             dict(data, host_s=100.25, onboard_ms=123, seconds_from_takeoff=.25))
        self.assertEqual(report['lift_telemetry']['samples'], 1)


class HoverDemoTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.index = 0
        self.cf = Mock()
        self.frame = start_frame([frame(i, i * .15) for i in range(8)], .18)
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now)

    def assert_landing(self, rise_m, duration_s):
        # The runner never uses the stock land command, which stops the motors on a timer.
        self.cf.high_level_commander.land.assert_not_called()
        call = self.cf.high_level_commander.go_to.call_args
        self.cf.high_level_commander.go_to.assert_called_once()
        x, y, z, yaw, duration = call.args
        self.assertEqual((x, y, yaw, duration, call.kwargs), (0., 0., 0., duration_s, {'relative': True}))
        self.assertAlmostEqual(z, -(rise_m + LAND_BELOW_PAD_M))

    def tick(self, altitude=0., status=CAN_FLY, *, start=False, eligible=True, input_s=None, yaw=0.,
             speed_z=0., camera_altitude=None, camera_frame=True, camera_age=0., start_allowed=True):
        self.index += 1
        self.now = self.index * .05
        point = dict(zip(('stateEstimate.x', 'stateEstimate.y', 'stateEstimate.z'), (0., 0., altitude)))
        point.update({'stateEstimate.vz': speed_z, 'stabilizer.yaw': yaw, 'supervisor.info': status})
        camera_altitude = altitude if camera_altitude is None else camera_altitude
        row = frame(self.index, self.now - camera_age, camera_altitude, eligible) if camera_frame else None
        self.demo.tick(row,
                       (self.now, point), (self.now, (.001, .001, .001)),
                       self.now if input_s is None else input_s, start, start_allowed=start_allowed)

    def enter_takeoff(self, ascent_s=ASCENT_S):
        self.tick(start=True)
        self.cf.high_level_commander.takeoff.assert_not_called()
        for _ in range(42):
            self.tick()
        self.tick(start=True)
        self.cf.high_level_commander.takeoff.assert_called_once_with(.18, ascent_s)
        self.assertEqual(self.demo.phase, 'takeoff')

    def test_onboard_liftoff_requires_matching_firmware_api(self):
        versions = ((None, None), (Mock(), '2'), (Mock(), '3'), (Mock(), '4'),
                    (Mock(), '5'), (Mock(), '6'), (Mock(), '7'), (Mock(), '8'), (Mock(), '9'), (Mock(), '10'), (Mock(), '11'))
        for field, version in versions:
            with self.subTest(version=version):
                self.cf.param.toc.get_element_by_complete_name.return_value = field
                self.cf.param.get_value.return_value = version
                with self.assertRaisesRegex(RuntimeError, 'requires firmware'):
                    OnboardLiftoff(self.cf)
        self.cf.send_packet.assert_not_called()

    def test_onboard_liftoff_rejects_missing_or_mismatched_firmware_limit(self):
        for values, error in (({OnboardLiftoff.API_PARAM: '12'}, 'does not report its onboard liftoff limit'),
                              ({OnboardLiftoff.API_PARAM: '12', OnboardLiftoff.LIMIT_PARAM: '100'},
                               'firmware reports a 100 ms liftoff limit')):
            with self.subTest(values=values):
                self.cf.param.toc.get_element_by_complete_name.side_effect = values.get
                self.cf.param.get_value.side_effect = values.__getitem__
                with self.assertRaisesRegex(RuntimeError, error):
                    OnboardLiftoff(self.cf)
                self.cf.send_packet.assert_not_called()

    def make_onboard_liftoff(self):
        crtp = ModuleType('cflib.crtp.crtpstack')
        crtp.CRTPPacket = SimpleNamespace
        crtp.CRTPPort = SimpleNamespace(SETPOINT_HL=8)
        self.cf.param.get_value.side_effect = {OnboardLiftoff.API_PARAM: '12',
                                             OnboardLiftoff.LIMIT_PARAM: '500'}.__getitem__
        with patch.dict(sys.modules, {crtp.__name__: crtp}):
            return OnboardLiftoff(self.cf, clock=lambda: self.now)

    def test_onboard_liftoff_uses_one_firmware_takeoff_request_and_requires_ack(self):
        liftoff = self.make_onboard_liftoff()
        self.demo.onboard_liftoff = liftoff
        self.tick(start=True)
        self.cf.send_packet.assert_not_called()
        for _ in range(42):
            self.tick()
        self.tick(start=True, camera_altitude=.006)
        self.cf.high_level_commander.takeoff.assert_not_called()
        self.cf.commander.send_setpoint.assert_not_called()
        self.cf.send_packet.assert_called_once()
        packet = self.cf.send_packet.call_args.args[0]
        command, _, rise, ascent, camera_height = struct.unpack('<BHfff', packet.data)
        self.assertEqual((packet.port, packet.channel, command), (8, 0, 0x70))
        self.assertAlmostEqual(rise, .18)
        self.assertEqual(ascent, ASCENT_S)
        self.assertAlmostEqual(camera_height, .006)
        self.assertEqual(liftoff.summary(None)['camera_launch_height_m'], camera_height)
        callback = self.cf.add_port_callback.call_args.args[1]
        other_request = packet.data[:1] + bytes([packet.data[1] ^ 1]) + packet.data[2:3]
        callback(SimpleNamespace(channel=0, data=other_request + b'\x00'))
        with self.assertRaisesRegex(RuntimeError, 'did not acknowledge'):
            for _ in range(8):
                self.tick()
        callback(SimpleNamespace(channel=0, data=packet.data[:3] + b'\x10'))
        with self.assertRaisesRegex(RuntimeError, 'rejected onboard liftoff'):
            self.tick()
        self.cf.send_packet.assert_called_once()
        self.cf.high_level_commander.takeoff.assert_not_called()
        liftoff.close()
        self.cf.remove_port_callback.assert_called_once_with(8, callback)

    def test_liftoff_start_uses_fresh_usable_camera_reference(self):
        self.demo.onboard_liftoff = self.make_onboard_liftoff()
        for _ in range(43):
            self.tick()
        self.assertTrue(self.demo.ready_to_start(self.now))
        self.tick(camera_frame=False)
        self.tick(start=True, camera_frame=False)  # Last accepted payload is 100 ms old.
        self.assertTrue(self.demo.ready_to_start(self.now))
        self.assertIsNotNone(self.demo.start_request_until)
        self.cf.send_packet.assert_not_called()
        self.tick(camera_altitude=.007)
        self.cf.send_packet.assert_called_once()
        self.assertEqual(self.demo.phase, 'takeoff')
        self.assertAlmostEqual(self.demo.onboard_liftoff.camera_launch_height_m, .007)

    def test_liftoff_start_cancels_on_a_rejected_frame(self):
        self.demo.onboard_liftoff = self.make_onboard_liftoff()
        for _ in range(43):
            self.tick()
        self.tick(camera_frame=False)
        self.tick(start=True, camera_frame=False)
        self.assertIsNotNone(self.demo.start_request_until)
        self.tick(eligible=False)
        self.assertIsNone(self.demo.start_request_until)
        self.assertFalse(self.demo.ready_to_start(self.now))
        self.tick()
        self.cf.send_packet.assert_not_called()

    def test_liftoff_start_expires_while_camera_is_too_slow(self):
        self.demo.onboard_liftoff = self.make_onboard_liftoff()
        for _ in range(43):
            self.tick(camera_age=.075)
        self.tick(start=True, camera_age=.075)
        self.assertIsNotNone(self.demo.start_request_until)
        for _ in range(3):
            self.tick(camera_age=.075)
        self.assertIsNone(self.demo.start_request_until)
        self.tick()
        self.assertTrue(self.demo.ready_to_start(self.now))
        self.cf.send_packet.assert_not_called()

    def test_liftoff_start_cancels_when_start_interlock_is_lost(self):
        self.demo.onboard_liftoff = self.make_onboard_liftoff()
        for _ in range(43):
            self.tick(camera_age=.075)
        self.tick(start=True, camera_age=.075)
        self.assertIsNotNone(self.demo.start_request_until)
        self.tick(start_allowed=False)
        self.assertIsNone(self.demo.start_request_until)
        self.tick()
        self.cf.send_packet.assert_not_called()

    def test_onboard_liftoff_accepts_only_its_own_consistent_clearance_report(self):
        liftoff = self.make_onboard_liftoff()
        self.now = 1.
        liftoff.request(.08, ASCENT_S, .006)
        self.cf.send_packet.assert_called_once()
        nonce = int.from_bytes(liftoff.request_id[1:], 'little')
        self.now = 1.005
        liftoff.on_response(SimpleNamespace(channel=0, data=liftoff.request_id + bytes([0])))
        liftoff.require_clearance(.499)
        with self.assertRaisesRegex(RuntimeError, 'did not report a liftoff outcome'):
            liftoff.require_clearance(.700)
        self.now = 1.490
        liftoff.on_status(85, dict(zip(LIFTOFF_REPORT_FIELDS, (nonce ^ 1, 2, 1_000, 470_000, 470_000))))
        self.assertIsNone(liftoff.terminal)
        liftoff.on_status(85, dict(zip(LIFTOFF_REPORT_FIELDS, (nonce, 2, 1_000, 510_000, 450_000))))
        self.assertIsNone(liftoff.terminal)
        liftoff.on_status(85, dict(zip(LIFTOFF_REPORT_FIELDS, (nonce, 2, 1_000, 450_000, 450_000))))
        liftoff.require_clearance(.5)
        summary = liftoff.summary(3.7)
        self.assertEqual(summary['firmware_api'], 12)
        self.assertEqual(summary['boost_to_clearance_s'], .449)
        self.assertEqual(summary['clearance_to_boost_end_s'], 0.)
        self.assertNotIn('final_comparison', summary)
        low, high = summary['handoff_to_hover_host_bounds_s']
        self.assertAlmostEqual(low, 2.245)
        self.assertAlmostEqual(high, 2.25)
        # Only the takeoff request ever used the project command; positions use ordinary extpos.
        self.cf.send_packet.assert_called_once()
        liftoff.close()

    def test_onboard_liftoff_reports_each_abort_reason(self):
        for result, outcome in ((3, 'deadline_expired'), (4, 'tracking_lost'), (6, 'flight_envelope'),
                                (7, 'interrupted')):
            with self.subTest(outcome=outcome):
                self.cf.reset_mock()
                liftoff = self.make_onboard_liftoff()
                self.now = 1.
                liftoff.request(.15, ASCENT_S, 0.)
                liftoff.on_status(85, dict(zip(LIFTOFF_REPORT_FIELDS, (liftoff.nonce, result, 2_000, 210_000,
                                                                       0xFFFFFFFF))))
                with self.assertRaisesRegex(RuntimeError, f'aborted \\({outcome}\\)'):
                    liftoff.require_clearance(.25)

    def test_liftoff_telemetry_requests_only_the_outcome_block(self):
        liftoff = self.make_onboard_liftoff()
        module = ModuleType('cflib.crazyflie.log')
        module.LogConfig = Mock(side_effect=lambda name, period: Mock())
        self.cf.log.toc.toc = {}
        self.cf.param.values = {}
        with patch.dict(sys.modules, {module.__name__: module}), \
                telemetry(self.cf, lift_samples=[], trace=LaunchTrace(), onboard_liftoff=liftoff):
            names = [call.args[0] for call in module.LogConfig.call_args_list]
        self.assertIn('ArUco liftoff outcome', names)
        self.assertNotIn('ArUco height comparison', names)

    def test_onboard_liftoff_flight_requires_an_explicit_thrust_base(self):
        args = ['--onboard-liftoff', '--marker-mm', '40', '--rise-cm', '8']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            with self.assertRaises(SystemExit):
                parse_args(args)
            with self.assertRaises(SystemExit):
                parse_args(args + ['--bench', 'tracking', '--props-off'])
            with self.assertRaises(SystemExit):
                parse_args(args + ['--fly'])
            for bad in (['--thrust-base', '30000'], ['--thrust-base', '61000'],
                        ['--thrust-base', '47000', '--boost-cmd', '65000'],
                        ['--thrust-base', '47000', '--blend-ms', '400'],
                        ['--thrust-base', '47000', '--hold-seconds', '0.1']):
                with self.subTest(bad=bad), self.assertRaises(SystemExit):
                    parse_args(args + ['--fly'] + bad)
            parsed = parse_args(args + ['--fly', '--thrust-base', '47000', '--boost-cmd', '58000',
                                        '--blend-ms', '0', '--hold-seconds', '30'])
        self.assertTrue(parsed.onboard_liftoff)
        self.assertEqual((parsed.thrust_base, parsed.boost_cmd, parsed.blend_ms, parsed.hold_seconds),
                         (47000, 58000, 0, 30.))
        with patch('sys.stderr'), self.assertRaises(SystemExit):
            parse_args(['--marker-mm', '40', '--rise-cm', '8', '--boost-cmd', '58000'])
        self.assertEqual(parse_args(['--marker-mm', '40', '--rise-cm', '8', '--thrust-base', '46000']).thrust_base,
                         46000)

    def test_flight_parameters_are_written_confirmed_and_reported(self):
        stored = {THRUST_BASE_PARAM: '36000', BOOST_PARAM: '60000', BLEND_PARAM: '100'}
        self.cf.param.toc.get_element_by_complete_name.side_effect = lambda name: Mock() if name in stored else None
        self.cf.param.get_value.side_effect = stored.__getitem__
        self.cf.param.set_value.side_effect = stored.__setitem__
        report = dict(parameter_writes=[])
        args = SimpleNamespace(thrust_base=47000, boost_cmd=None, blend_ms=50)
        apply_flight_parameters(self.cf, args, report)
        self.assertEqual(report['parameter_writes'], [[THRUST_BASE_PARAM, '47000'], [BLEND_PARAM, '50']])
        self.assertEqual(report['flight_parameters'], {THRUST_BASE_PARAM: 47000, BOOST_PARAM: 60000, BLEND_PARAM: 50})

    def test_xy_gain_is_written_to_both_axes_and_reported(self):
        stored = {THRUST_BASE_PARAM: '36000', 'posCtlPid.xKp': '2.0', 'posCtlPid.yKp': '2.0'}
        self.cf.param.toc.get_element_by_complete_name.side_effect = lambda name: Mock() if name in stored else None
        self.cf.param.get_value.side_effect = stored.__getitem__
        self.cf.param.set_value.side_effect = stored.__setitem__
        report = dict(parameter_writes=[])
        apply_flight_parameters(self.cf, SimpleNamespace(thrust_base=57500, boost_cmd=None, blend_ms=None, xy_kp=1.3),
                                report)
        self.assertEqual(report['parameter_writes'], [[THRUST_BASE_PARAM, '57500'], ['posCtlPid.xKp', '1.3'],
                                                      ['posCtlPid.yKp', '1.3']])
        self.assertEqual(report['flight_parameters'], {THRUST_BASE_PARAM: 57500, 'posCtlPid.xKp': 1.3,
                                                       'posCtlPid.yKp': 1.3})
        base = ['--marker-mm', '40', '--rise-cm', '15', '--fly', '--onboard-liftoff', '--thrust-base', '57500']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            self.assertEqual(parse_args(base + ['--xy-kp', '1.3']).xy_kp, 1.3)
            for bad in ('0.2', '3', 'nan'):
                with self.subTest(bad=bad), self.assertRaises(SystemExit):
                    parse_args(base + ['--xy-kp', bad])

    def test_unconfirmed_flight_parameter_stops_the_session(self):
        self.cf.param.toc.get_element_by_complete_name.return_value = Mock()
        self.cf.param.get_value.return_value = '36000'
        with patch('aruco_hover_demo.time.sleep'), \
                patch('aruco_hover_demo.time.monotonic', side_effect=[0., 0., 10.]):
            with self.assertRaisesRegex(TimeoutError, 'was not confirmed'):
                apply_flight_parameters(self.cf, SimpleNamespace(thrust_base=47000, boost_cmd=None, blend_ms=None),
                                        dict(parameter_writes=[]))
        self.cf.param.toc.get_element_by_complete_name.return_value = None
        with self.assertRaisesRegex(RuntimeError, 'does not expose'):
            apply_flight_parameters(self.cf, SimpleNamespace(thrust_base=47000, boost_cmd=None, blend_ms=None),
                                    dict(parameter_writes=[]))

    def test_onboard_hold_sends_ordinary_positions_and_skips_rejected_frames(self):
        liftoff = self.make_onboard_liftoff()
        liftoff.ack_s = .20
        liftoff.request_s = .19
        liftoff.terminal = {'outcome': 'clearance_confirmed'}
        self.demo.onboard_liftoff = liftoff
        self.demo.phase = 'hold'
        self.now = 1.
        self.demo.gate.renew_control_lease()
        self.assertIsNone(self.demo.feed(frame(1, .90, eligible=False)))
        self.cf.extpos.send_extpos.assert_not_called()
        # A 61 ms old frame is still well inside the 200 ms bridge limit and is sent.
        self.assertTrue(self.demo.feed(frame(2, .939)))
        self.cf.extpos.send_extpos.assert_called_once()
        self.cf.send_packet.assert_not_called()

    def test_rejected_frames_are_traced_with_their_reason(self):
        self.demo.trace = LaunchTrace()
        self.demo.phase = 'hold'
        self.now = 1.
        self.demo.gate.renew_control_lease()
        self.assertIsNone(self.demo.feed(frame(1, .95, eligible=False)))
        rejected = [row for row in self.demo.trace.rows if row['kind'] == 'aruco_rejected']
        self.assertEqual(len(rejected), 1)
        self.assertEqual((rejected[0]['reason'], rejected[0]['capture_index'], rejected[0]['phase']),
                         ('XYZ_rejected', 1, 'hold'))

    def test_higher_rise_requires_onboard_liftoff_and_stretches_travel_time(self):
        base = ['--marker-mm', '40', '--fly', '--thrust-base', '57500']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            low = parse_args(base + ['--onboard-liftoff', '--rise-cm', '25'])
            self.assertEqual((low.ascent_s, low.descent_s), (ASCENT_S, DESCENT_S))
            mid = parse_args(base + ['--onboard-liftoff', '--rise-cm', '60'])
            self.assertEqual((mid.ascent_s, mid.descent_s), (3.75, 6.))
            top = parse_args(base + ['--onboard-liftoff', '--rise-cm', '100'])
            self.assertEqual((top.ascent_s, top.descent_s), (5., 10.))
            for bad in (['--onboard-liftoff', '--rise-cm', '101'], ['--onboard-liftoff', '--rise-cm', 'nan'],
                        ['--onboard-liftoff', '--rise-cm', '40', '--faster-ascent']):
                with self.subTest(bad=bad), self.assertRaises(SystemExit):
                    parse_args(base + bad)
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'), self.assertRaises(SystemExit):
            parse_args(['--marker-mm', '40', '--fly', '--rise-cm', '40'])

    def test_landing_uses_the_configured_descent_time(self):
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now, descent_s=4.)
        self.now = 1.
        self.demo.gate.renew_control_lease()
        self.demo.begin_landing(1.)
        self.assert_landing(.18, 4.)

    def test_hold_duration_is_configurable(self):
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now, hold_s=5.)
        self.enter_takeoff()
        for _ in range(round(ASCENT_S / .05)):
            self.tick(altitude=.18)
        for _ in range(round(HEIGHT_SETTLE_S / .05) + 2):
            self.tick(altitude=.18, status=CAN_FLY | IN_FLIGHT)
        self.assertEqual(self.demo.phase, 'hold')
        for _ in range(round(HOLD_S / .05) + 2):
            self.tick(altitude=.18, status=CAN_FLY | IN_FLIGHT)
        self.assertEqual(self.demo.phase, 'hold')
        for _ in range(round((5. - HOLD_S) / .05)):
            self.tick(altitude=.18, status=CAN_FLY | IN_FLIGHT)
        self.assertEqual(self.demo.phase, 'land')

    def test_faster_ascent_uses_shorter_trajectory_and_height_check(self):
        args = parse_args(['--marker-mm', '40', '--rise-cm', '18', '--faster-ascent'])
        self.assertEqual(args.ascent_s, FASTER_ASCENT_S)
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now,
                         ascent_s=args.ascent_s)
        self.enter_takeoff(FASTER_ASCENT_S)
        status = CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE
        for _ in range(round((FASTER_ASCENT_S + HEIGHT_SETTLE_S) / .05) - 1):
            self.tick(.18, status)
            self.assertEqual(self.demo.phase, 'takeoff')
        for _ in range(2):
            self.tick(.18, status)
        self.assertEqual(self.demo.phase, 'hold')

    def test_faster_ascent_still_lands_if_height_is_not_reached(self):
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now,
                         ascent_s=FASTER_ASCENT_S)
        self.enter_takeoff(FASTER_ASCENT_S)
        status = CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE
        for _ in range(round((FASTER_ASCENT_S + HEIGHT_WAIT_S) / .05) - 1):
            self.tick(.05, status)
            self.assertEqual(self.demo.phase, 'takeoff')
        self.tick(.05, status)
        self.assertEqual(self.demo.phase, 'land')
        self.assert_landing(self.demo.rise_m, DESCENT_S)

    def test_start_alignment_matches_upward_camera_and_body_heading(self):
        np.testing.assert_allclose(self.frame['origin_marker_camera_m'], [0, 0, .4], atol=1e-10)
        np.testing.assert_allclose(self.frame['camera_to_world_rotation'], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-10)
        tilted = frame(0, 0)
        tilted['pose']['candidates'][0]['rotation_vector_rad'] = [2.6, 0., 0.]
        with self.assertRaisesRegex(ValueError, 'level'):
            start_frame([tilted], .18)

    def enter_landing(self):
        self.enter_takeoff()
        for _ in range(round((ASCENT_S + HEIGHT_SETTLE_S) / .05) + 2):
            self.tick(.18, CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE)
        self.assertEqual(self.demo.phase, 'hold')
        for _ in range(round(HOLD_S / .05) + 2):
            self.tick(.18, CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE)
        self.assertTrue(self.demo.held)
        self.assert_landing(self.demo.rise_m, DESCENT_S)
        self.cf.high_level_commander.stop.assert_not_called()

    def test_landing_keeps_flying_until_touchdown_is_confirmed(self):
        self.enter_landing()
        # Still 6 cm up when the descent time ends: no stop, the aircraft keeps descending.
        for _ in range(round(DESCENT_S / .05) + 1):
            self.tick(.06, CAN_FLY | IN_FLIGHT)
        self.cf.high_level_commander.stop.assert_not_called()
        self.assertEqual(self.demo.phase, 'land')
        self.tick(.01, CAN_FLY | IN_FLIGHT)
        self.cf.high_level_commander.stop.assert_called_once_with()
        self.assertEqual(self.demo.phase, 'stopping')

    def test_unconfirmed_touchdown_fails_after_the_verify_window(self):
        self.enter_landing()
        # enter_landing() returns a few ticks after the descent began.
        for _ in range(round((DESCENT_S + LAND_VERIFY_S) / .05) - 8):
            self.tick(.06, CAN_FLY | IN_FLIGHT)
        self.assertEqual(self.demo.phase, 'land')
        with self.assertRaisesRegex(RuntimeError, 'landing height was not verified'):
            for _ in range(8):
                self.tick(.06, CAN_FLY | IN_FLIGHT)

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
        self.cf.high_level_commander.go_to.assert_not_called()

    def test_hover_requires_fresh_aruco_readings_after_a_rejected_frame(self):
        self.enter_takeoff()
        status = CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE
        for _ in range(round(ASCENT_S / .05) + 4):
            self.tick(.18, status)
        self.assertEqual(self.demo.phase, 'takeoff')
        self.tick(.18, status, eligible=False)
        for _ in range(2):
            self.tick(.18, status)
        self.assertEqual(self.demo.phase, 'takeoff')
        for index in range(5):
            self.tick(.18, status, camera_frame=index != 0)
        self.assertEqual(self.demo.phase, 'hold')

    def test_no_new_camera_frames_cannot_confirm_a_hover(self):
        self.enter_takeoff()
        status = CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE
        for _ in range(round(ASCENT_S / .05) + 4):
            self.tick(.18, status)
        for _ in range(7):
            self.tick(.18, status, camera_frame=False)
            self.assertEqual(self.demo.phase, 'takeoff')
        with self.assertRaisesRegex(RuntimeError, 'ArUco position timed out'):
            for _ in range(4):
                self.tick(.18, status, camera_frame=False)

    def test_hover_does_not_start_when_aruco_height_fluctuates_at_target(self):
        self.enter_takeoff()
        status = CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE
        for index in range(round((ASCENT_S + HEIGHT_WAIT_S) / .05) + 1):
            self.tick(.18, status, camera_altitude=.165 if index % 2 else .195)
        self.assertEqual(self.demo.phase, 'land')
        self.assert_landing(self.demo.rise_m, DESCENT_S)

    def test_hover_does_not_start_while_onboard_vertical_speed_is_high(self):
        self.enter_takeoff()
        status = CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE
        for _ in range(round((ASCENT_S + HEIGHT_WAIT_S) / .05) + 1):
            self.tick(.18, status, speed_z=.12)
        self.assertEqual(self.demo.phase, 'land')
        self.assert_landing(self.demo.rise_m, DESCENT_S)

    def test_direct_kill_latches_out_further_control(self):
        self.enter_takeoff()
        watchdog_calls = self.cf.supervisor.send_emergency_stop_watchdog.call_count
        self.demo.abort('keyboard kill')
        self.assertTrue(self.demo.gate.latched)
        with self.assertRaises(RuntimeError):
            self.tick(.1, CAN_FLY | IN_FLIGHT, start=True)
        self.assertEqual(self.cf.supervisor.send_emergency_stop_watchdog.call_count, watchdog_calls)
        self.assertEqual(self.cf.high_level_commander.takeoff.call_count, 1)

    def test_onboard_stop_reports_exact_heading_and_failing_phase(self):
        self.enter_takeoff()
        count_before = self.cf.extpos.send_extpos.call_count
        with self.assertRaisesRegex(OnboardLimit, r'Heading \+34\.0° exceeds the ±30° limit') as error:
            self.tick(.05, CAN_FLY | IN_FLIGHT, yaw=34.)
        self.assertEqual(error.exception.details, dict(phase='takeoff', state_host_s=self.now,
                                                      onboard_xyz_m=[0., 0., .05], onboard_yaw_deg=34.))
        self.assertEqual(self.cf.extpos.send_extpos.call_count, count_before)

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

    def test_flight_window_stop_preempts_terminal_start(self):
        with TemporaryDirectory() as tmp:
            guide = HoverGuide(tmp)
            guide.stop.touch()
            with patch('aruco_hover_demo.read_key', return_value=True) as start:
                with self.assertRaises(KeyboardCut):
                    run_loop(self.demo, Mock(), Mock(), {}, None, guide)
            start.assert_not_called()
            self.cf.high_level_commander.takeoff.assert_not_called()

    def test_flight_window_waits_past_old_preflight_deadline_and_shows_each_phase(self):
        demo = Mock(phase='preflight', healthy_since=None, last_pose_s=8., rise_m=.08, pose=[0, 0, .04],
                    trace=None, onboard_liftoff=None, start_request_until=None)
        demo.ready_to_start = Demo.ready_to_start.__get__(demo)
        phases = [('preflight', None), ('preflight', 5.), ('takeoff', 5.), ('hold', 5.),
                  ('land', 5.), ('stopping', 5.), ('landed', 5.)]

        def update(*args):
            demo.phase, demo.healthy_since = phases.pop(0)

        demo.tick.side_effect = update
        guide = Mock()
        with patch('aruco_hover_demo.read_key', return_value=False), \
                patch('aruco_hover_demo.time.monotonic', side_effect=[0., 35., 36., 37., 38., 39., 40., 41.]), \
                patch('aruco_hover_demo.time.sleep'):
            run_loop(demo, Mock(), Mock(), dict(state=(8., {}), variance=(8., ()), input_s=8.), None, guide)
        self.assertEqual([call.args[0] for call in guide.cue.call_args_list],
                         ['HOLD STILL', 'READY FOR TAKEOFF', 'TAKING OFF', 'HOVERING', 'LANDING', 'CONFIRMING LANDING'])
        self.assertEqual(guide.cue.call_args.kwargs['detail'], 'Rise above launch +4.0 cm  •  Target 8 cm')


@unittest.skipUnless(shutil.which('ffmpeg') and shutil.which('ffprobe'), 'FFmpeg tools are required to verify export')
def person_tensor(x_bin=4, visible=True, size_bucket=2):
    tensor = [0] * 14
    tensor[x_bin] = 100
    tensor[9] = 50 if visible else -50
    tensor[10 + size_bucket] = 100
    return tensor


class FakeFollower:
    """The real proposal lease and position gate, fed by the test instead of the deck socket."""
    def __init__(self, clock):
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'aideck-person-following' / 'tools'))
        try:
            from follow_runtime import ModelProposalLease
        finally:
            sys.path.pop(0)
        from follower_bench import gate_proposal
        self.gate_proposal, self.clock = gate_proposal, clock
        self.lease = ModelProposalLease()
        self.results_received, self.failure = 0, None
        self.frame_id = 0

    def offer(self, tensor, age_s=0.):
        self.frame_id += 1
        self.results_received += 1
        now = self.clock()
        self.lease.offer(self.frame_id, tensor, now - age_s, now)

    def sample(self, position):
        now = self.clock()
        return self.gate_proposal(self.lease.sample(now), position, now)


class FollowModeTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.index = 0
        self.cf = Mock()
        self.frame = start_frame([frame(i, i * .15) for i in range(8)], .18)

    def make(self, mode, hold_s=30.):
        self.follower = FakeFollower(lambda: self.now)
        self.demo = Demo(self.cf, ExtposBridge(self.frame), .18, .5, clock=lambda: self.now, hold_s=hold_s,
                         follower=self.follower, follow_mode=mode)
        self.demo.trace = LaunchTrace()

    def tick(self, altitude=.18, status=CAN_FLY | IN_FLIGHT | HIGH_LEVEL_ACTIVE, *, start=False, eligible=True,
             yaw=0.):
        self.index += 1
        self.now = self.index * .05
        point = {'stateEstimate.x': 0., 'stateEstimate.y': 0., 'stateEstimate.z': altitude,
                 'stateEstimate.vz': 0., 'stabilizer.yaw': yaw, 'supervisor.info': status}
        self.demo.tick(frame(self.index, self.now, altitude, eligible), (self.now, point),
                       (self.now, (.001, .001, .001)), self.now, start)

    def enter_hold(self):
        self.tick(0., CAN_FLY, start=True)
        for _ in range(42):
            self.tick(0., CAN_FLY)
        self.tick(0., CAN_FLY, start=True)
        self.assertEqual(self.demo.phase, 'takeoff')
        for _ in range(round((ASCENT_S + HEIGHT_SETTLE_S) / .05) + 2):
            self.tick()
        self.assertEqual(self.demo.phase, 'hold')

    def turns(self):
        return [call for call in self.cf.high_level_commander.go_to.call_args_list]

    def test_yaw_mode_turns_once_per_fresh_result_toward_the_person(self):
        self.make('yaw')
        self.enter_hold()
        self.cf.high_level_commander.go_to.assert_not_called()
        self.follower.offer(person_tensor(x_bin=0))  # person on the image left: turn left
        for _ in range(5):
            self.tick()
        self.assertEqual(len(self.turns()), 1)
        x, y, z, yaw, duration = self.turns()[0].args
        self.assertEqual((x, y, z, duration, self.turns()[0].kwargs), (0., 0., 0., FOLLOW_TURN_S, {'relative': True}))
        self.assertAlmostEqual(math.degrees(yaw), 10.)
        self.follower.offer(person_tensor(x_bin=8))  # now on the right: turn right
        self.tick()
        self.assertAlmostEqual(math.degrees(self.turns()[1].args[3]), -10.)
        self.assertEqual(self.demo.follow_heading_deg, 0.)
        for reason, tensor in (('distance_hold', person_tensor()), ('target_absent', person_tensor(visible=False))):
            self.follower.offer(tensor)
            self.tick()
        self.assertEqual(len(self.turns()), 2)
        stats = self.demo.follow_summary()
        self.assertEqual((stats['turns_sent'], stats['model_results'], stats['both_current']), (2, 4, 4))
        self.assertEqual(stats['reasons'], {'turn': 2, 'distance_hold': 1, 'target_absent': 1})

    def test_turns_stop_at_the_heading_clamp(self):
        self.make('yaw')
        self.enter_hold()
        for _ in range(9):
            self.follower.offer(person_tensor(x_bin=0))
            self.tick()
        deltas = [round(math.degrees(call.args[3]), 6) for call in self.turns()]
        self.assertEqual(deltas, [10.] * 7 + [5.])
        self.assertEqual(self.demo.follow_heading_deg, FOLLOW_MAX_HEADING_DEG)
        self.assertEqual(self.demo.follow_summary()['heading_clamped'], 2)

    def test_stale_proposals_and_rejected_positions_never_turn(self):
        self.make('yaw')
        self.enter_hold()
        # Received 0.4 s ago: the 0.35 s lease has already expired when it is sampled.
        self.follower.offer(person_tensor(x_bin=0), age_s=.4)
        self.tick()
        self.cf.high_level_commander.go_to.assert_not_called()
        self.follower.offer(person_tensor(x_bin=0))
        self.tick(eligible=False)  # the camera frame on this tick was rejected
        self.cf.high_level_commander.go_to.assert_not_called()
        self.assertEqual(self.demo.follow_summary()['both_current'], 0)

    def test_window_decision_says_what_the_runner_did_with_each_result(self):
        from webcam_bench.deck_preview import load_deck_decision
        with tempfile.TemporaryDirectory() as tmp:
            for mode, tensor, expected, tone in (
                    ('yaw', person_tensor(x_bin=8), 'Turned right 10° (heading now -10°)', 'sent'),
                    ('log', person_tensor(x_bin=0), 'Log only: would turn left 10°/s (not sent)', 'muted'),
                    ('yaw', person_tensor(visible=False), 'Heading held at +0°: nothing to turn toward', 'muted')):
                self.index = 0
                self.make(mode)
                self.demo.deck_decision = Path(tmp) / 'deck_decision.json'
                self.enter_hold()
                self.follower.offer(tensor)
                self.tick()
                decision = load_deck_decision(self.demo.deck_decision)
                self.assertEqual((decision['frame_id'], decision['text'], decision['tone']), (1, expected, tone))
            self.follower.offer(person_tensor(x_bin=0))
            self.tick(eligible=False)
            self.assertEqual(load_deck_decision(self.demo.deck_decision)['tone'], 'blocked')

    def test_log_mode_records_proposals_without_moving(self):
        self.make('log')
        self.enter_hold()
        for x_bin in (0, 8, 0):
            self.follower.offer(person_tensor(x_bin=x_bin))
            self.tick()
        self.cf.high_level_commander.go_to.assert_not_called()
        self.assertEqual(self.demo.follow_summary()['both_current'], 3)
        follow_rows = [row for row in self.demo.trace.rows if row['kind'] == 'follow']
        self.assertTrue(any(row['model_yaw_deg_s'] == 10. for row in follow_rows))
        self.assertEqual(self.demo.heading_limit_deg, 30.)

    def test_yaw_mode_widens_the_heading_cut_only_for_following(self):
        self.make('yaw')
        self.enter_hold()
        self.tick(yaw=60.)
        self.assertEqual(self.demo.phase, 'hold')
        with self.assertRaises(OnboardLimit):
            self.tick(yaw=91.)

    def test_follow_requires_a_live_onboard_liftoff_flight(self):
        base = ['--marker-mm', '40', '--rise-cm', '40']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            for bad in (['--follow', 'yaw'], ['--fly', '--thrust-base', '57500', '--follow', 'yaw'],
                        ['--fly', '--onboard-liftoff', '--thrust-base', '57500', '--follow', 'forward']):
                with self.subTest(bad=bad), self.assertRaises(SystemExit):
                    parse_args(base + bad)
            args = parse_args(base + ['--fly', '--onboard-liftoff', '--thrust-base', '57500', '--follow', 'yaw'])
        self.assertEqual((args.follow, args.follower_host, args.follower_interface),
                         ('yaw', '192.168.4.1', 'wlp0s20f3'))
        with self.assertRaises(ValueError):
            Demo(self.cf, ExtposBridge(self.frame), .18, .5, follower=Mock())


class BatteryCheckTests(unittest.TestCase):
    def run_check(self, readings, minimum_v=4.):
        configs = []

        def make_config(name, period):
            config = Mock()
            callbacks = []
            config.data_received_cb.add_callback.side_effect = callbacks.append
            config.start.side_effect = lambda: [callbacks[0](i, {'pm.vbat': v}, config)
                                                for i, v in enumerate(readings)]
            configs.append((name, period, config))
            return config

        module = ModuleType('cflib.crazyflie.log')
        module.LogConfig = Mock(side_effect=make_config)
        report = {}
        with patch.dict(sys.modules, {module.__name__: module}), patch('aruco_hover_demo.time.sleep'):
            try:
                return check_battery(Mock(), minimum_v, report, timeout_s=.05), report, configs
            except (RuntimeError, TimeoutError) as error:
                error.report, error.configs = report, configs
                raise

    def test_charged_battery_passes_and_is_reported(self):
        rest_v, report, configs = self.run_check([4.07, 4.06, 4.06, 4.05, 4.06])
        self.assertAlmostEqual(rest_v, 4.06)
        self.assertEqual(report['battery']['rest_v'], 4.06)
        self.assertEqual(report['battery']['minimum_v'], 4.)
        (name, period, config), = configs
        config.add_variable.assert_called_once_with('pm.vbat')
        # The temporary block is removed before flight telemetry starts.
        config.stop.assert_called_once_with()
        config.delete.assert_called_once_with()

    def test_partly_used_battery_is_refused_before_flight(self):
        # Resting voltages of the two 2026-12-07 runs that ran out of thrust.
        for rest in (3.94, 3.92):
            with self.subTest(rest=rest), self.assertRaisesRegex(RuntimeError, 'below the 4.00 V minimum') as caught:
                self.run_check([rest] * 5)
            self.assertEqual(caught.exception.report['battery']['rest_v'], rest)
            caught.exception.configs[0][2].delete.assert_called_once_with()

    def test_missing_battery_reading_stops_and_cleans_up(self):
        with self.assertRaisesRegex(TimeoutError, 'battery voltage') as caught:
            self.run_check([4.1, 4.1])
        caught.exception.configs[0][2].delete.assert_called_once_with()

    def test_minimum_is_configurable_within_range(self):
        base = ['--marker-mm', '40', '--rise-cm', '40', '--fly', '--onboard-liftoff', '--thrust-base', '57500']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            self.assertEqual(parse_args(base).min_battery_v, 4.)
            self.assertEqual(parse_args(base + ['--min-battery-v', '3.9']).min_battery_v, 3.9)
            for bad in ('3.5', '4.3', 'nan'):
                with self.subTest(bad=bad), self.assertRaises(SystemExit):
                    parse_args(base + ['--min-battery-v', bad])
        rest_v, _, _ = self.run_check([3.92] * 5, minimum_v=3.9)
        self.assertAlmostEqual(rest_v, 3.92)


class HoverVideoTests(unittest.TestCase):
    def test_export_preserves_sample_timing_and_links_commands(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'samples').mkdir()
            with (folder / 'frames.jsonl').open('w') as log:
                for index, received in enumerate((10., 10.12, 10.4)):
                    name = f'samples/frame-{index:08d}.jpg'
                    self.assertTrue(cv2.imwrite(str(folder / name), np.full((60, 80, 3), index * 50, np.uint8)))
                    log.write(json.dumps(dict(index=index, saved_frame=name, host_payload_received_s=received)) + '\n')
                log.write('{"partial":')
            video = export_hover_video(folder, takeoff_host_s=10.12, stop_host_s=10.31)
            self.assertEqual(video['frames'], 3)
            self.assertAlmostEqual(video['takeoff_offset_s'], .12)
            self.assertAlmostEqual(video['stop_offset_s'], .31)
            frames = subprocess.check_output(
                ['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'frame=pts_time',
                 '-of', 'json', str(folder / 'hover-video.mp4')], text=True, timeout=10,
            )
            np.testing.assert_allclose([float(frame['pts_time']) for frame in json.loads(frames)['frames']],
                                       [0., .12, .4], atol=.002)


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

    def test_flight_start_waits_for_usable_frames_past_old_timeout(self):
        def read_frame():
            index = round(self.now * 10) + 1
            if index > 200:
                raise AssertionError('steady test frames should already have been accepted')
            self.now = index / 10
            if index <= 3:
                return None
            return dict(frame(index, self.now, eligible=5 <= index <= 10 or index >= 170),
                        marker=dict(detected=4 <= index <= 10 or index >= 170))

        reference = {}
        with (TemporaryDirectory() as output,
              patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = HoverGuide(output)
            with patch.object(guide, 'cue', wraps=guide.cue) as cue:
                config = collect_start(Mock(next=read_frame), None, .08, guide, reference)
                actions = {call.args[0] for call in cue.call_args_list}
            self.assertEqual(actions, {'WAITING FOR VIDEO', 'FIND THE TAG', 'CHECK THE TAG', 'HOLD STILL'})
            self.assertTrue(all('number' not in call.kwargs for call in cue.call_args_list))
        self.assertGreaterEqual(self.now, 18.)
        self.assertEqual(reference['required_steady_s'], 1.)
        np.testing.assert_allclose(config['origin_marker_camera_m'], [0, 0, .4])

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

    def test_tilt_shows_a_plain_language_fix_while_waiting_for_level_frames(self):
        def read_frame():
            index = round(self.now * 10) + 1
            if index > 200:
                raise AssertionError('level test frames should already have been accepted')
            self.now = index / 10
            row = frame(index, self.now)
            row['marker'] = {'detected': True}
            if index <= 170:
                row['pose']['candidates'][0]['rotation_vector_rad'] = [2.6, 0., 0.]
            return row

        reference = {}
        with (TemporaryDirectory() as output,
              patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = Mock()
            collect_start(Mock(next=read_frame), None, .08, guide, reference)
        self.assertGreaterEqual(self.now, 18.1)
        tilt_cue = next(call for call in guide.cue.call_args_list if call.args[0] == 'TAG LOOKS TILTED')
        self.assertIn('Point the phone camera straight up', tilt_cue.args[1])
        self.assertEqual(tilt_cue.kwargs['progress'], (0., 1.))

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

    def test_sweep_start_requires_a_level_tag_and_uses_the_observed_heading(self):
        def read_frame():
            index = round(self.now * 10) + 1
            self.now = index / 10
            row = frame(index, self.now)
            row['marker'] = {'detected': True}
            rotation = [2.6, 0., 0.] if index <= 65 else [0., math.pi, 0.]
            row['pose']['candidates'][0]['rotation_vector_rad'] = rotation
            return row

        with (patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.read_key', return_value=False)):
            guide = Mock()
            config = collect_start(Mock(next=read_frame), None, .08, guide, bench=True, vertical_sweep=True)
        self.assertGreaterEqual(self.now, 11.6)
        self.assertTrue(any(call.args[0] == 'TAG LOOKS TILTED' for call in guide.cue.call_args_list))
        np.testing.assert_allclose(config['camera_to_world_rotation'], [[0, 1, 0], [-1, 0, 0], [0, 0, 1]], atol=1e-10)
        self.assertEqual(config['max_abs_world_position_m'], [.75, .75, .75])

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

    def test_continuous_sweep_compares_height_and_requires_onboard_reception(self):
        for estimator_scale, error in ((1., None), (-1., 'did not move together'),
                                       (0., 'height reading stayed steady'), (None, 'Too few matching')):
            with self.subTest(estimator_scale=estimator_scale):
                self.now = 0.
                self.values['input_s'] = None
                config = start_frame([frame(i, i * .15) for i in range(8)], .08, vertical_sweep=True)
                self.demo = Demo(self.cf, ExtposBridge(config), .08, .5, clock=lambda: self.now)
                report, log = {'frame': config}, io.StringIO()

                def altitude():
                    return .15 * (1. - math.cos(self.now * 2 * math.pi))

                def advance(seconds):
                    self.now += seconds
                    state = {f'stateEstimate.{axis}': 0. for axis in ('x', 'y', 'z', 'vz')}
                    state['stateEstimate.z'] = (estimator_scale or 0.) * altitude()
                    state.update({'supervisor.info': 0, 'stabilizer.yaw': 0.})
                    self.values['state'] = (self.now, state)

                def receive(*unused):
                    if estimator_scale is not None:
                        self.values['input_s'] = self.now

                self.cf.extpos.send_extpos.side_effect = receive
                cam = Mock(next=lambda: frame(round(self.now * 100), self.now, altitude=altitude()))
                guide = Mock()
                advance(0.)
                with (patch('aruco_hover_demo.VERTICAL_SWEEP_S', 2.),
                      patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
                      patch('aruco_hover_demo.time.sleep', side_effect=advance),
                      patch('aruco_hover_demo.read_key', return_value=True)):
                    if error:
                        with self.assertRaisesRegex(RuntimeError, error):
                            run_vertical_sweep(self.demo, cam, self.radio, self.values, None, report, log, guide)
                    else:
                        self.assertTrue(run_vertical_sweep(self.demo, cam, self.radio, self.values, None,
                                                           report, log, guide))
                        rows = [json.loads(line) for line in log.getvalue().splitlines()]
                        self.assertGreater(max(row['camera_z_m'] for row in rows), .18)
                        self.assertEqual(len(rows), report['vertical_sweep']['paired_samples'])
                        self.assertGreater(report['vertical_sweep']['height_correlation'], .99)
                        self.assertEqual(guide.cue.call_args.args[0], 'SWEEP UP AND DOWN')
                    self.cf.high_level_commander.takeoff.assert_not_called()

    def exercise_motor_bench(self, test, *, watchdog_works=True, pulse_ms=480, expected_pass=True):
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
            elapsed_ms = round((self.now - takeoff_at) * 1000) if takeoff_at is not None else -1
            if test == 'liftoff' and pulse_ms > 0 and elapsed_ms >= 20 + pulse_ms and cut_at is None:
                self.demo.onboard_liftoff.terminal = dict(outcome='deadline_expired',
                                                        boost_start_elapsed_us=20_000,
                                                        boost_end_elapsed_us=(20 + pulse_ms) * 1000)
                cut()
            active = takeoff_at is not None and self.now - takeoff_at >= .05 and cut_at is None
            status = LOCKED if cut_at is not None else CAN_FLY
            if active:
                status |= HIGH_LEVEL_ACTIVE | IN_FLIGHT
            state = {f'stateEstimate.{axis}': 0. for axis in ('x', 'y', 'z', 'vz')}
            state.update({'supervisor.info': status, 'stabilizer.yaw': 0.})
            self.values.update(state=(self.now, state), motors=(self.now, (100,) * 4 if active else (0,) * 4),
                               variance=(self.now, (.001,) * 3))
            if test == 'liftoff':
                pulse_active = cut_at is None and 20 <= elapsed_ms < 20 + pulse_ms
                self.values['liftoff'].append((self.now, round(self.now * 1000), int(pulse_active)))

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
        if test == 'liftoff':
            self.values['liftoff'] = deque(maxlen=LIFTOFF_TRACE_SAMPLES)
            self.demo.trace = LaunchTrace()
            self.demo.trace.blocks['liftoff'] = dict(period_ms=10)
            self.demo.onboard_liftoff = Mock(request=Mock(side_effect=takeoff), response=0, terminal=None, ack_s=None)
        else:
            self.cf.high_level_commander.takeoff.side_effect = takeoff
        self.cf.extpos.send_extpos.side_effect = lambda *unused: self.values.update(input_s=self.now)
        sample_state()
        with (patch('aruco_hover_demo.time.monotonic', side_effect=lambda: self.now),
              patch('aruco_hover_demo.time.sleep', side_effect=sleep),
              patch('aruco_hover_demo.read_key', side_effect=key)):
            camera = Mock(next=camera_row, wait_for_update=lambda unused: sleep(.01))
            passed = run_motor_bench(self.demo, camera, self.radio, self.values, None, test, report)
        if test == 'liftoff':
            self.demo.onboard_liftoff.request.assert_called_once_with(.08, ASCENT_S, 0.)
            self.cf.high_level_commander.takeoff.assert_not_called()
        else:
            self.cf.high_level_commander.takeoff.assert_called_once_with(.08, ASCENT_S)
        self.cf.high_level_commander.go_to.assert_not_called()
        self.assertEqual(passed, expected_pass)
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

    def test_liftoff_bench_requires_props_off_and_enables_pulse_logging(self):
        args = ['--bench', 'liftoff', '--marker-mm', '40']
        with patch('sys.stdin.isatty', return_value=True), patch('sys.stderr'):
            with self.assertRaises(SystemExit):
                parse_args(args)
            with self.assertRaises(SystemExit):
                parse_args(args + ['--props-off', '--fly'])
            bench = parse_args(args + ['--props-off'])
            more_workers = parse_args(args + ['--props-off', '--opencv-threads', '12'])
            with self.assertRaises(SystemExit):
                parse_args(args + ['--props-off', '--opencv-threads', '0'])
        self.assertTrue(bench.onboard_liftoff)
        self.assertTrue(bench.log_lift)
        self.assertEqual(bench.opencv_threads, 2)
        self.assertEqual(more_workers.opencv_threads, 12)

    def test_liftoff_bench_observes_onboard_stop_without_a_host_cut(self):
        report = self.exercise_motor_bench('liftoff', pulse_ms=480)
        self.assertEqual(report['cut_trigger'], 'onboard_liftoff_stop')
        self.assertEqual(report['liftoff_pulse'], dict(observed_ms=480, sample_period_ms=10, contiguous=True))
        self.cf.supervisor.send_emergency_stop.assert_not_called()
        self.assertLess(self.now - self.demo.takeoff_host_s, .7)

    def test_liftoff_bench_cuts_when_no_pulse_is_observed(self):
        report = self.exercise_motor_bench('liftoff', pulse_ms=0, expected_pass=False)
        self.assertEqual(report['cut_trigger'], 'pulse_bench_backup_stop')
        self.assertIsNone(report['liftoff_pulse'])
        self.cf.supervisor.send_emergency_stop.assert_called()

    def test_liftoff_bench_rejects_a_pulse_beyond_the_tested_deadline(self):
        report = self.exercise_motor_bench('liftoff', pulse_ms=520, expected_pass=False)
        self.assertEqual(report['liftoff_pulse']['observed_ms'], 520)
        self.assertIn('did not verify', report['error'])
