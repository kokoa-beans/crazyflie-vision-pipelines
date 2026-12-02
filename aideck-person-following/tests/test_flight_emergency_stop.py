from __future__ import annotations

import os
import pty
import subprocess
import sys
import termios
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from tools.flight_emergency_stop import (
    SafetyGate, StopLatched, is_cut_key, keyboard_mode, supervisor_callbacks,
)


class FlightEmergencyTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.stop, self.watchdog = Mock(), Mock()
        self.gate = SafetyGate(self.stop, self.watchdog, clock=lambda: self.now)

    def test_cannot_send_before_control_lease(self):
        motion = Mock()
        with self.assertRaises(StopLatched):
            self.gate.send_control(motion)
        motion.assert_not_called()

    def test_cut_blocks_later_control_and_watchdog_and_renewal(self):
        self.gate.renew_control_lease()
        motion = Mock()
        self.gate.send_control(motion)
        result = self.gate.cut("operator")
        self.assertEqual(self.stop.call_count, 3)
        self.assertFalse(result["motor_stop_confirmed"])
        with self.assertRaises(StopLatched):
            self.gate.send_control(motion)
        with self.assertRaises(StopLatched):
            self.gate.renew_control_lease()
        self.assertFalse(self.gate.service_watchdog())
        self.watchdog.assert_not_called()
        self.assertEqual(motion.call_count, 1)

    def test_expired_lease_cuts_instead_of_feeding_watchdog(self):
        self.gate.renew_control_lease()
        self.gate.service_watchdog()
        self.now += 0.36
        self.assertFalse(self.gate.service_watchdog())
        self.assertTrue(self.gate.latched)
        self.assertEqual(self.watchdog.call_count, 1)

    def test_long_pause_rejected_even_if_caller_renews_lease(self):
        self.gate.renew_control_lease()
        self.gate.service_watchdog()
        self.now += 0.3
        self.gate.renew_control_lease()
        self.now += 0.3
        self.gate.renew_control_lease()
        self.assertFalse(self.gate.service_watchdog())
        self.assertEqual(self.watchdog.call_count, 1)

    def test_expired_control_loop_cannot_restart_lease(self):
        self.gate.renew_control_lease()
        self.now += 0.36
        with self.assertRaises(StopLatched):
            self.gate.renew_control_lease()
        self.assertTrue(self.gate.latched)
        self.watchdog.assert_not_called()

    def test_control_send_failure_cuts_and_propagates_error(self):
        self.gate.renew_control_lease()
        with self.assertRaises(OSError):
            self.gate.send_control(Mock(side_effect=OSError("send failed")))
        self.assertTrue(self.gate.latched)
        self.assertEqual(self.stop.call_count, 3)

    def test_heartbeat_rate_and_expired_motion(self):
        self.gate.renew_control_lease()
        self.assertTrue(self.gate.service_watchdog())
        self.now += 0.05
        self.assertTrue(self.gate.service_watchdog())
        self.assertEqual(self.watchdog.call_count, 1)
        self.now += 0.06
        self.assertTrue(self.gate.service_watchdog())
        self.assertEqual(self.watchdog.call_count, 2)
        self.now += 1
        motion = Mock()
        with self.assertRaises(StopLatched):
            self.gate.send_control(motion)
        motion.assert_not_called()

    def test_send_failure_latches_and_attempts_other_stop_sends(self):
        self.stop.side_effect = [OSError("lost link"), None, OSError("again")]
        result = self.gate.cut("operator")
        self.assertTrue(self.gate.latched)
        self.assertEqual(result["send_calls_succeeded"], 1)
        self.assertEqual(len(result["send_errors"]), 2)
        self.assertFalse(result["motor_stop_confirmed"])

    def test_watchdog_error_latches_and_is_propagated(self):
        self.gate.renew_control_lease()
        self.watchdog.side_effect = OSError("lost link")
        with self.assertRaises(OSError):
            self.gate.service_watchdog()
        self.assertTrue(self.gate.latched)
        self.assertEqual(self.stop.call_count, 3)

    def test_actual_cflib_supervisor_packet_types_without_radio(self):
        from cflib.crazyflie.supervisor import (
            Supervisor, CMD_EMERGENCY_STOP, CMD_EMERGENCY_STOP_WATCHDOG,
        )
        from cflib.crtp.crtpstack import CRTPPort
        cf = Mock()
        cf.platform.get_protocol_version.return_value = 12
        cf.supervisor = Supervisor(cf)
        emergency, watchdog = supervisor_callbacks(cf)
        emergency()
        watchdog()
        packets = [call.args[0] for call in cf.send_packet.call_args_list]
        self.assertEqual([p.port for p in packets], [CRTPPort.SUPERVISOR] * 2)
        self.assertEqual([bytes(p.data) for p in packets],
                         [bytes([CMD_EMERGENCY_STOP]), bytes([CMD_EMERGENCY_STOP_WATCHDOG])])

    def test_keys_and_missing_supervisor(self):
        for key in ("\r", "\n", " ", "q", "Q", "\x03"):
            self.assertTrue(is_cut_key(key))
        self.assertFalse(is_cut_key("a"))
        with self.assertRaises(RuntimeError):
            supervisor_callbacks(SimpleNamespace())

    def test_terminal_state_restored_on_exception(self):
        master, slave = pty.openpty()
        try:
            old = termios.tcgetattr(slave)
            with self.assertRaises(RuntimeError):
                with keyboard_mode(slave):
                    raise RuntimeError("failure")
            self.assertEqual(termios.tcgetattr(slave), old)
        finally:
            os.close(master)
            os.close(slave)

    def test_offline_cli_accepts_queued_cut_key_and_exits(self):
        master, slave = pty.openpty()
        try:
            os.write(master, b"\r")
            proc = subprocess.Popen(
                [sys.executable, "-B", "tools/flight_emergency_stop.py", "--seconds", "2"],
                stdin=slave, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            out, err = proc.communicate(timeout=5)
            self.assertEqual(proc.returncode, 0, err)
            self.assertIn("keyboard emergency stop", out)
            self.assertEqual(out.count("DRY RUN: emergency-stop send"), 3)
            self.assertIn("'motor_stop_confirmed': False", out)
        finally:
            os.close(master)
            os.close(slave)

    def test_invalid_leases(self):
        for value in (0, -1, 0.6, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                SafetyGate(self.stop, self.watchdog, lease_seconds=value)


if __name__ == "__main__":
    unittest.main()
