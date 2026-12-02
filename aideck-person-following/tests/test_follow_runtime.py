import contextlib
import ctypes
import io
import json
import queue
import socket
import struct
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from tools.build_aideck_plain_follow import camera_layout
from tools.capture_aideck_console import parse_yaw_line
from tools.capture_aideck_follow import HEADER, MAGIC, Receiver, fnv1a32
from tools.follow_policy import command_for_detection, decode
from tools.follow_runtime import ModelProposalLease
from tools.monitor_aideck_follow import main, monitor, replace_latest, results


def tensor(x=4, visible=True, size=0):
    values = [0] * 14
    values[x] = 10
    values[9] = int(visible)
    values[10 + size] = 10
    return values


def record(frame, kind=3, data=None):
    data = struct.pack('<14i', *tensor()) if data is None else data
    return dict(frame_id=frame, kind=kind, data=data, host_record_received_s=10.,
                capture_us=1000, preprocess_us=2000, inference_us=600000)


def wire_packet(payload):
    return struct.pack('<HBB', len(payload)+2, 35, 5) + payload


def wire_result(frame=1):
    data = struct.pack('<14i', *tensor())
    return (wire_packet(HEADER.pack(MAGIC, frame, 3, len(data), fnv1a32(data), 1000, 2000, 600000))
            + wire_packet(data))


class SilentAfterWire:
    def __init__(self, data=b''):
        self.data = bytearray(data)
        self.closed = threading.Event()

    def recv(self, count):
        if self.closed.is_set():
            raise OSError('closed')
        if self.data:
            count = min(count, 11)
            result = bytes(self.data[:count]); del self.data[:count]
            return result
        self.closed.wait(.002)
        raise socket.timeout()

    def shutdown(self, how):
        self.closed.set()

    def close(self):
        self.closed.set()


class ProposalTests(unittest.TestCase):
    def test_no_invented_motion_before_model_and_no_control_eligibility(self):
        lease = ModelProposalLease()
        state = lease.sample(10)
        self.assertEqual(state['status'], 'awaiting_model')
        self.assertEqual((state['forward_m_s'], state['yaw_deg_s']), (0, 0))
        self.assertFalse(state['valid_for_control'])
        self.assertFalse(state['sensor_age_known'])

    def test_each_action_is_derived_from_existing_model_policy_and_capped(self):
        cases = [(tensor(), .06, 0, 'approach'),
                 (tensor(size=3), -.06, 0, 'back_away'),
                 (tensor(x=0), 0, 10, 'turn'),
                 (tensor(x=8), 0, -10, 'turn'),
                 (tensor(size=2), 0, 0, 'distance_hold'),
                 (tensor(visible=False), 0, 0, 'target_absent')]
        for values, vx, yaw, reason in cases:
            with self.subTest(reason=reason, yaw=yaw):
                lease = ModelProposalLease()
                self.assertTrue(lease.offer(1, values, 10, 10))
                state = lease.sample(10.01)
                self.assertEqual((state['forward_m_s'], state['yaw_deg_s'], state['reason']), (vx, yaw, reason))
                self.assertFalse(state['valid_for_control'])

    def test_expiry_without_any_new_frame_and_repeated_sampling_cannot_renew(self):
        lease = ModelProposalLease(ttl_s=.25)
        lease.offer(1, tensor(), 10, 10)
        for now in (10.01, 10.1, 10.24):
            self.assertEqual(lease.sample(now)['forward_m_s'], .06)
        for now in (10.25, 10.26, 12.):
            state = lease.sample(now)
            self.assertEqual(state['status'], 'expired')
            self.assertEqual((state['forward_m_s'], state['yaw_deg_s']), (0, 0))

    def test_dequeue_time_cannot_refresh_old_receipt(self):
        lease = ModelProposalLease()
        self.assertFalse(lease.offer(1, tensor(), 10, 11))
        self.assertEqual(lease.sample(11)['status'], 'expired')
        self.assertTrue(lease.offer(2, tensor(), 11.1, 11.1))
        self.assertEqual(lease.sample(11.1)['status'], 'model_proposal')

    def test_duplicate_restart_and_stop_are_latched(self):
        for bad in (1, 2):
            lease = ModelProposalLease()
            lease.offer(2, tensor(), 10, 10)
            self.assertFalse(lease.offer(bad, tensor(), 10.1, 10.1))
            self.assertFalse(lease.offer(3, tensor(), 10.2, 10.2))
            self.assertEqual(lease.sample(10.2)['forward_m_s'], 0)
        lease = ModelProposalLease()
        lease.offer(1, tensor(), 10, 10)
        lease.stop('operator')
        self.assertFalse(lease.offer(2, tensor(), 10.1, 10.1))
        self.assertEqual(lease.sample(10.1)['reason'], 'operator')

    def test_invalid_times_and_tensors_fail_closed(self):
        for bad in (float('nan'), float('inf'), 11., None, True):
            lease = ModelProposalLease()
            self.assertFalse(lease.offer(1, tensor(), bad, 10))
            self.assertEqual(lease.sample(10)['status'], 'stopped')
        for bad in ([0] * 13, [0] * 13 + [True], [0] * 13 + [2**31]):
            lease = ModelProposalLease()
            self.assertFalse(lease.offer(1, bad, 10, 10))
        lease = ModelProposalLease()
        lease.offer(1, tensor(), 10, 10)
        self.assertEqual(lease.sample(9)['status'], 'stopped')
        self.assertEqual(lease.sample(None)['status'], 'stopped')

    def test_configuration_bounds(self):
        for value in (0, -.1, float('nan'), float('inf'), .6, True):
            with self.assertRaises(ValueError):
                ModelProposalLease(ttl_s=value)


class StreamTests(unittest.TestCase):
    @staticmethod
    def receiver(records):
        class Fake:
            def record(self):
                return next(items)
        items = iter(records)
        return Fake()

    def test_sampled_images_then_result_only_preserve_model_outputs(self):
        raw = bytes(324 * 244)
        staged = bytes(128 * 128)
        it = results(self.receiver([record(1, 1, raw), record(1, 2, staged), record(1), record(2)]))
        first, second = next(it), next(it)
        self.assertTrue(first['preprocessing_exact'])
        self.assertIsNone(second['preprocessing_exact'])
        self.assertEqual(first['tensor'], tensor())

    def test_mismatched_preprocessing_and_duplicate_tensor_rejected(self):
        it = results(self.receiver([record(1, 1, bytes(324*244)),
                                    record(1, 2, bytes([1])*(128*128)), record(1)]))
        with self.assertRaisesRegex(ValueError, 'preprocessing'):
            next(it)
        it = results(self.receiver([record(2), record(1)]))
        next(it)
        with self.assertRaisesRegex(ValueError, 'restarted'):
            next(it)

    def test_sampled_pair_must_be_complete_and_match_frame(self):
        for items in ([record(1, 1, bytes(324*244)), record(1)],
                      [record(1, 1, bytes(324*244)), record(2, 2, bytes(128*128)), record(2)]):
            with self.assertRaises(ValueError):
                next(results(self.receiver(items)))

    def test_latest_mailbox_discards_pending_intent(self):
        mailbox = queue.Queue(maxsize=1)
        self.assertEqual(replace_latest(mailbox, 1), 0)
        self.assertEqual(replace_latest(mailbox, 2), 1)
        self.assertEqual(mailbox.get_nowait(), 2)

    def test_default_cli_never_opens_hardware_prompts_or_creates_output(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp) / 'must-not-exist'
            with patch('builtins.input', side_effect=AssertionError('prompt')), \
                 patch('socket.create_connection', side_effect=AssertionError('network')), \
                 patch('subprocess.check_output', side_effect=AssertionError('route')), \
                 contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main(['--output', str(output)]), 0)
            self.assertFalse(output.exists())

    def test_fragmented_wire_and_silent_stream_expire_without_extra_results(self):
        data = struct.pack('<14i', *tensor())
        header = HEADER.pack(MAGIC, 1, 3, len(data), fnv1a32(data), 1000, 2000, 600000)
        def packet(payload):
            return struct.pack('<HBB', len(payload)+2, 35, 5) + payload
        class FakeSocket:
            def __init__(self):
                self.data = bytearray(packet(header)+packet(data))
                self.closed = threading.Event()
            def recv(self, count):
                if self.closed.is_set():
                    raise OSError('closed')
                if self.data:
                    count = min(count, 7)
                    result = bytes(self.data[:count]); del self.data[:count]
                    return result
                self.closed.wait(.002)
                raise socket.timeout()
            def shutdown(self, how):
                self.closed.set()
            def close(self):
                self.closed.set()
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            summary = monitor(FakeSocket(), temp, seconds=.22, ttl_s=.07)
            rows = [json.loads(line) for line in (Path(temp)/'proposals.jsonl').read_text().splitlines()]
        self.assertEqual(summary['status'], 'completed_pending_review')
        self.assertEqual(summary['result_count'], 1)
        self.assertGreater(summary['expired_rows'], 0)
        self.assertTrue(any(row['forward_m_s'] == .06 for row in rows))
        self.assertTrue(all(row['forward_m_s'] == 0 for row in rows if row['status'] == 'expired'))
        self.assertEqual(summary['final_proposal']['status'], 'stopped')
        self.assertEqual(summary['motor_commands_sent'], 0)

    def test_transport_failure_discards_pending_proposal(self):
        class ClosedSocket:
            def recv(self, count): return b''
            def shutdown(self, how): pass
            def close(self): pass
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            summary = monitor(ClosedSocket(), temp, seconds=.2)
        self.assertEqual(summary['status'], 'failed')
        self.assertIn('EOFError', summary['error'])
        self.assertEqual(summary['final_proposal']['forward_m_s'], 0)

    def test_one_result_then_silence_fails_before_recording_deadline(self):
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            summary = monitor(SilentAfterWire(wire_result()), temp, seconds=.5,
                              no_result_timeout_s=.12)
        self.assertEqual(summary['status'], 'failed')
        self.assertIn('no new model result', summary['error'])
        self.assertEqual(summary['result_count'], 1)
        self.assertLess(summary['elapsed_s'], .5)
        self.assertGreaterEqual(summary['last_result_age_at_stop_s'], .12)
        self.assertTrue(summary['transport_at_stop']['current_record']['complete'])
        self.assertEqual(summary['transport_at_stop']['current_read']['expected_bytes'], 4)
        self.assertEqual(summary['transport_at_stop']['current_read']['received_bytes'], 0)
        self.assertEqual(summary['final_proposal']['forward_m_s'], 0)

    def test_startup_silence_fails_and_records_no_transport_progress(self):
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            summary = monitor(SilentAfterWire(), temp, seconds=.5, no_result_timeout_s=.08)
        self.assertEqual(summary['status'], 'failed')
        self.assertEqual(summary['result_count'], 0)
        self.assertEqual(summary['transport_at_stop']['bytes_received'], 0)
        self.assertIsNone(summary['transport_at_stop']['current_record'])

    def test_partial_next_image_is_retained_in_stall_diagnostics(self):
        next_header = HEADER.pack(MAGIC, 2, 1, 324*244, 0, 1000, 0, 0)
        payload = wire_result() + wire_packet(next_header) + wire_packet(bytes(512))
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            summary = monitor(SilentAfterWire(payload), temp, seconds=.5, no_result_timeout_s=.12)
        pending = summary['transport_at_stop']['current_record']
        self.assertEqual(summary['status'], 'failed')
        self.assertEqual((pending['frame_id'], pending['kind']), (2, 1))
        self.assertEqual((pending['received_bytes'], pending['expected_bytes']), (512, 324*244))
        self.assertFalse(pending['complete'])
        self.assertEqual(summary['transport_at_stop']['packets_received'], 4)

    def test_restart_cannot_overwrite_saved_image(self):
        class FakeSocket:
            def shutdown(self, how): pass
            def close(self): pass
        class FakeReceiver:
            def __init__(self, sock, deadline, audit):
                self.audit = audit
                self.items = iter([record(1, 1, bytes(324*244)),
                                   record(1, 2, bytes(128*128)), record(1),
                                   record(1, 1, bytes([255])*(324*244))])
            def record(self):
                item = next(self.items)
                item['host_record_received_s'] = time.monotonic()
                self.audit(item)
                return item
        with tempfile.TemporaryDirectory() as temp, \
             patch('tools.monitor_aideck_follow.Receiver', FakeReceiver), \
             contextlib.redirect_stdout(io.StringIO()):
            summary = monitor(FakeSocket(), temp, seconds=.2, save_images=True)
            from PIL import Image
            with Image.open(Path(temp)/'0000000001.raw.png') as image:
                self.assertEqual(image.getpixel((0, 0)), 0)
        self.assertEqual(summary['status'], 'failed')
        self.assertIn('FileExistsError', summary['error'])


class FirmwareConfigTests(unittest.TestCase):
    def test_compiled_yaw_intent_matches_existing_policy(self):
        include = Path(__file__).resolve().parents[1]/'hardware/plain_follow_aideck'
        with tempfile.TemporaryDirectory() as temp:
            temp = Path(temp)
            source = temp/'yaw_test.c'
            library = temp/'yaw_test.so'
            source.write_text('#include "yaw_intent.h"\n'
                              'int yaw(const int32_t *t) { return pf_yaw_intent(t).yaw_deg_s; }\n'
                              'int bin(const int32_t *t) { return pf_yaw_intent(t).x_bin; }\n')
            subprocess.run(['cc', '-shared', '-fPIC', '-Wall', '-Wextra', '-Werror',
                            '-I', str(include), str(source), '-o', str(library)], check=True)
            compiled = ctypes.CDLL(str(library))
            tensor_type = ctypes.c_int32 * 14
            compiled.yaw.argtypes = compiled.bin.argtypes = [tensor_type]
            tied = tensor(x=4)
            tied[0] = tied[4]
            negative_visibility = tensor(x=8)
            negative_visibility[9] = -1
            cases = [tensor(x=x, visible=visible) for x in range(9) for visible in (True, False)]
            for values in [*cases, tied, negative_visibility]:
                detection = decode(values)
                expected_yaw = command_for_detection(detection)['yaw_deg_s']
                self.assertEqual(compiled.yaw(tensor_type(*values)), max(-10, min(10, expected_yaw)))
                self.assertEqual(compiled.bin(tensor_type(*values)), detection['x_bin'])

    def test_yaw_console_requires_consistent_onboard_decision(self):
        line = 'CPX: PF_YAW frame=18 bin=7 visible=1 yaw=-10 inference_us=610000'
        self.assertEqual(parse_yaw_line(line), {'frame': 18, 'x_bin': 7, 'visible': True,
                                              'yaw_deg_s': -10, 'inference_us': 610000})
        self.assertIsNotNone(parse_yaw_line(line.replace('visible=1 yaw=-10', 'visible=0 yaw=0')))
        self.assertIsNone(parse_yaw_line(line.replace('yaw=-10', 'yaw=10')))
        self.assertIsNone(parse_yaw_line(line.replace('visible=1', 'visible=0')))
        self.assertIsNone(parse_yaw_line(line.replace('frame=18', 'frame=0')))
        self.assertIsNone(parse_yaw_line(line[:40]))

    def test_compiled_camera_loop_preserves_default_and_allows_beyond_120(self):
        include = Path(__file__).resolve().parents[1]/'hardware/plain_follow_aideck'
        with tempfile.TemporaryDirectory() as temp:
            temp = Path(temp)
            source = temp/'check.c'
            source.write_text('#include "camera_runtime.h"\n'
                              'int more(uint32_t n){return pf_camera_has_next(n);}\n'
                              'int images(uint32_t n){return pf_camera_send_images(n);}\n')
            for limit, every in ((120, 1), (0, 10), (0, 0)):
                library = temp/f'{limit}-{every}.so'
                subprocess.run(['cc', '-shared', '-fPIC', '-O2', '-I', str(include),
                                f'-DPF_CAMERA_MAX_FRAMES={limit}u', f'-DPF_CAMERA_IMAGE_EVERY={every}u',
                                str(source), '-o', str(library)], check=True)
                compiled = ctypes.CDLL(str(library))
                compiled.more.argtypes = compiled.images.argtypes = [ctypes.c_uint32]
                self.assertTrue(compiled.more(119))
                self.assertEqual(bool(compiled.more(120)), limit == 0)
                self.assertEqual(bool(compiled.more(1000)), limit == 0)
                self.assertFalse(compiled.more(0xffffffff))
                for frame in (1, 2, 11, 121, 122):
                    self.assertEqual(bool(compiled.images(frame)), every != 0 and (frame-1) % every == 0)

    def test_build_metadata_distinguishes_diagnostic_and_continuous(self):
        self.assertEqual(camera_layout(120, 1)['max_frames_per_boot'], 120)
        self.assertTrue(camera_layout(0, 10)['continuous'])
        for bad in (-1, 2**32-1, True):
            with self.assertRaises(ValueError):
                camera_layout(bad, 1)


if __name__ == '__main__':
    unittest.main()
