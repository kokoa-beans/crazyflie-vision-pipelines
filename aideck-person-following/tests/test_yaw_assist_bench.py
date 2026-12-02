import io
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from tools.flight_emergency_stop import SafetyGate, StopLatched
from tools.follow_runtime import ModelProposalLease
from tools.yaw_assist_bench import (
    MotorCheck, PilotInput, check_bench_start, check_raw_setpoint_modes, mix_yaw, run_loop,
    send_bench_setpoint, simulated_tensor,
)


class YawBenchTests(unittest.TestCase):
    def test_motor_check_requires_new_press_expires_and_sends_zero_on_release(self):
        motor = MotorCheck()
        pilot = PilotInput(2, -3, 25, 60000)
        self.assertEqual(motor.command(pilot, True, 1).thrust, 0)
        self.assertEqual(motor.command(pilot, False, 2).thrust, 0)
        pulse = motor.command(pilot, True, 3)
        self.assertEqual(pulse, PilotInput(thrust=12000))
        self.assertEqual(motor.command(pilot, True, 3.6).thrust, 0)
        self.assertEqual(motor.command(pilot, True, 4).thrust, 0)
        self.assertEqual(motor.command(pilot, False, 5).thrust, 0)
        self.assertEqual(motor.command(pilot, True, 6), pulse)
        self.assertEqual(motor.command(pilot, False, 6.1).thrust, 0)
        send = Mock()
        gate = SafetyGate(Mock(), Mock())
        gate.renew_control_lease()
        send_bench_setpoint(gate, send, pulse, motor_check=True)
        send.assert_called_once_with(0., 0., 0., 12000)
        with self.assertRaises(ValueError):
            send_bench_setpoint(gate, send, pilot, motor_check=True)
        gate.cut('keyboard Enter')
        with self.assertRaises(StopLatched):
            send_bench_setpoint(gate, send, pulse, motor_check=True)
        self.assertEqual(send.call_count, 1)

    def test_assisted_firmware_mode_blocks_raw_bench_commands(self):
        link = Mock()
        link.is_params_updated.return_value = True
        link.cf.param.get_value.return_value = '0'
        report = {}
        check_raw_setpoint_modes(link, report)
        self.assertEqual(set(report['flight_modes_before'].values()), {0})
        for active_mode in report['flight_modes_before']:
            link.cf.param.get_value.side_effect = lambda name: str(int(name == active_mode))
            with self.subTest(mode=active_mode), self.assertRaises(RuntimeError):
                check_raw_setpoint_modes(link, {})
        link.cf.param.set_value.assert_not_called()
    def test_start_allows_idle_auto_arming_but_rejects_unsafe_or_unknown_state(self):
        supervisor = Mock()
        supervisor.read_state_list.return_value = ['Is armed', 'Is auto armed', 'Can fly']
        report = {}
        check_bench_start(supervisor, report)
        self.assertTrue(report['armed_before'] and report['auto_armed_before'])
        self.assertFalse(report['locked_before'])
        for flags in ([], ['Is armed'], ['Is locked'], ['Is auto armed', 'Is flying'],
                      ['Is auto armed', 'Is tumbled'], ['Is auto armed', 'HL control is active']):
            with self.subTest(flags=flags), self.assertRaises(RuntimeError):
                supervisor.read_state_list.return_value = flags
                check_bench_start(supervisor, {})
        supervisor.read_state_list.return_value = ['Can be armed']
        check_bench_start(supervisor, {})

    def test_model_changes_only_yaw_while_requested_and_expires(self):
        pilot = PilotInput(4., -3., 0., 21800)
        lease = ModelProposalLease()
        lease.offer(1, simulated_tensor(1), 10., 10.)
        proposal = lease.sample(10.02)
        self.assertEqual(mix_yaw(pilot, True, proposal), PilotInput(4., -3., 10., 21800))
        self.assertEqual(mix_yaw(pilot, False, proposal), pilot)
        override = PilotInput(4., -3., -25., 21800)
        self.assertEqual(mix_yaw(override, True, proposal), override)
        self.assertEqual(mix_yaw(pilot, True, lease.sample(10.5)), pilot)
        lease.offer(2, simulated_tensor(2), 10.6, 10.6)
        self.assertEqual(mix_yaw(pilot, True, lease.sample(10.61)).yaw, -10.)

    def test_bench_sends_zero_thrust_and_cut_prevents_any_further_send(self):
        emergency, watchdog, send = Mock(), Mock(), Mock()
        gate = SafetyGate(emergency, watchdog)
        gate.renew_control_lease()
        command = PilotInput(2., 3., -6., 31000)
        send_bench_setpoint(gate, send, command)
        gate.cut('keyboard Enter')
        with self.assertRaises(StopLatched):
            send_bench_setpoint(gate, send, command)
        send.assert_called_once_with(2., 3., -6., 0)
        self.assertEqual(emergency.call_count, 3)

    def test_keyboard_loop_runs_model_turn_then_enter_latches_before_next_send(self):
        pg = Mock()
        for code, name in enumerate(('KEYDOWN', 'QUIT', 'WINDOWFOCUSLOST', 'K_RETURN', 'K_KP_ENTER',
                                     'K_UP', 'K_DOWN', 'K_d', 'K_a', 'K_w', 'K_s', 'K_q', 'K_e',
                                     'K_SPACE', 'K_0', 'K_1', 'K_2')):
            setattr(pg, name, code)
        pg.event.get.side_effect = [[SimpleNamespace(type=pg.KEYDOWN, key=pg.K_1)],
                                    [SimpleNamespace(type=pg.KEYDOWN, key=pg.K_RETURN)]]
        pg.key.get_focused.return_value = True
        held = [False]*17
        held[pg.K_SPACE] = held[pg.K_UP] = held[pg.K_w] = True
        pg.key.get_pressed.return_value = held
        pg.time.Clock.return_value.tick.return_value = 33
        cut, heartbeat, send = Mock(), Mock(), Mock()
        gate, log = SafetyGate(cut, heartbeat), io.StringIO()
        with patch('tools.yaw_assist_bench.draw'):
            result = run_loop(pg, gate, send, 2, log)
        send.assert_called_once_with(0., 10., 10., 0)
        row = json.loads(log.getvalue())
        self.assertGreater(row['pilot']['thrust'], 0)
        self.assertEqual(row['output']['thrust'], 0)
        self.assertEqual(result['stop_reason'], 'keyboard Enter')
        self.assertEqual(cut.call_count, 3)

    def test_manual_only_uses_pilot_yaw_and_ignores_assist_keys(self):
        pg = Mock()
        keys = ('K_UP', 'K_DOWN', 'K_d', 'K_a', 'K_w', 'K_s', 'K_q', 'K_e', 'K_SPACE')
        for name in (*keys, 'KEYDOWN', 'QUIT', 'WINDOWFOCUSLOST', 'K_RETURN', 'K_KP_ENTER', 'K_1'):
            setattr(pg, name, name)
        pg.event.get.side_effect = [[SimpleNamespace(type=pg.KEYDOWN, key=pg.K_1)],
                                    [SimpleNamespace(type=pg.KEYDOWN, key=pg.K_RETURN)]]
        pg.key.get_focused.return_value = True
        pg.key.get_pressed.return_value = {name: name in ('K_q', 'K_SPACE', 'K_UP') for name in keys}
        pg.time.Clock.return_value.tick.return_value = 33
        send = Mock()
        gate = SafetyGate(Mock(), Mock())
        log = io.StringIO()
        with patch('tools.yaw_assist_bench.draw'):
            result = run_loop(pg, gate, send, 2, log, manual_only=True)
        send.assert_called_once_with(0., 0., 25., 0)
        row = json.loads(log.getvalue())
        self.assertFalse(row['assist_held'])
        self.assertEqual(row['proposal']['status'], 'awaiting_model')
        self.assertEqual(result['stop_reason'], 'keyboard Enter')


if __name__ == '__main__':
    unittest.main()
