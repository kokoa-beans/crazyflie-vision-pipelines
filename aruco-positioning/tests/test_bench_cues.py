import contextlib
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from webcam_bench.bench_cues import StageGuide
from webcam_bench.preview_snapshot import write_preview_snapshot

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_cue_window import (DECK_COLUMN_PX, deck_is_current, load_snapshot, marker_readout, preview_is_current,
                              render_dashboard, render_deck_panel)
from webcam_bench.deck_preview import (describe_view, load_deck_view, turn_words, write_deck_decision,
                                       write_deck_view)


class CueTests(unittest.TestCase):
    def test_default_countdown_ten_seconds_no_input_and_atomically_updates_visual_state(self):
        with tempfile.TemporaryDirectory() as tmp:
            guide = StageGuide(tmp, window=False)
            guide.start()
            seen = []
            with patch.object(guide, 'hold', side_effect=lambda seconds: seen.append((seconds, json.loads(guide.state.read_text())['number']))), \
                    patch('builtins.input', side_effect=AssertionError('input')), contextlib.redirect_stdout(io.StringIO()):
                guide.countdown('UP', 'Return to START, wait for MOVE')
            self.assertEqual(seen, [(1, str(n)) for n in range(10, 0, -1)])
            self.assertEqual(json.loads(guide.state.read_text())['feed'], 'FEED OFF')
            self.assertFalse(guide.state.with_suffix('.tmp').exists())

    def test_window_stop_or_crash_prevents_continuing(self):
        with tempfile.TemporaryDirectory() as tmp:
            guide = StageGuide(tmp)
            guide.stop.touch()
            with self.assertRaises(KeyboardInterrupt):
                guide.check()
            guide.stop.unlink()
            guide.process = Mock(); guide.process.poll.return_value = 1
            with self.assertRaises(RuntimeError):
                guide.check()

    def test_visual_window_starts_only_explicitly_in_system_python_and_waits_for_ready(self):
        with tempfile.TemporaryDirectory() as tmp:
            preview = Path(tmp) / 'camera' / 'live_preview.json'
            guide = StageGuide(tmp, camera_preview=preview)
            process = Mock(); process.poll.return_value = None
            def create(*args, **kwargs):
                guide.ready_file.touch()
                return process
            with patch('webcam_bench.bench_cues.subprocess.Popen', side_effect=create) as launch:
                guide.start()
                command = launch.call_args.args[0]
                self.assertEqual(command[0], '/usr/bin/python3')
                self.assertIn('--stop', command)
                self.assertEqual(command[command.index('--camera-preview') + 1], str(preview))
                self.assertNotIn('--bench-radio', command)
                guide.finish(True); guide.close()
            self.assertTrue(json.loads(guide.state.read_text())['finished'])

    def test_camera_snapshot_keeps_the_picture_and_current_readings_together(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'live_preview.json'
            row = dict(host_payload_received_s=20., marker=dict(detected=True, corners_px=[[320, 180]] * 4),
                       pose=dict(candidates=[dict(rotation_vector_rad=[math.pi, 0., 0.], reprojection_rms_px=.2),
                                             dict(rotation_vector_rad=[2.8, 0., 0.], reprojection_rms_px=.3)]),
                       pose_quality=dict(position_eligible=True, orientation_eligible=True,
                                         orientation_status='continuity_only', orientation_candidate_index=1,
                                         translation_m=[.05, -.02, .6]),
                       underside_angles_deg=dict(yaw=4., pitch=3., roll=2.))
            image = np.full((720, 1280, 3), (120, 90, 60), dtype=np.uint8)
            write_preview_snapshot(path, image, row)
            snapshot = load_snapshot(path)
            self.assertEqual(snapshot['image'].size, (640, 360))
            self.assertEqual(snapshot['corners'][0], [.25, .25])
            self.assertFalse(path.with_suffix('.tmp').exists())
            self.assertTrue(preview_is_current(snapshot, {}, 20.1))
            status, xyz, rotation, _ = marker_readout(snapshot, True)
            self.assertEqual(status, 'Tag located')
            self.assertIn('Z +60.0 cm', xyz)
            self.assertIn('Roll +2.0°', rotation)
            self.assertEqual(len(snapshot['attitudes']), 2)
            self.assertLess(snapshot['attitudes'][0][2][2], snapshot['attitudes'][1][2][2])
            self.assertFalse(preview_is_current(snapshot, {}, 21.))
            self.assertFalse(preview_is_current(snapshot, {'finished': True}, 20.1))
            self.assertEqual(marker_readout(snapshot, False)[1:3], ('Position unavailable', 'Orientation unavailable'))
            state = {'action': 'HOLD STILL', 'progress': (2.4, 5.)}
            live = render_dashboard(state, snapshot, 800, 600, True)
            stale = render_dashboard(state, snapshot, 800, 600, False)
            self.assertEqual(live.size, (800, 600))
            panel = (618, 295, 785, 421)
            self.assertIn((116, 239, 187), set(live.crop(panel).getdata()))
            self.assertNotIn((116, 239, 187), set(stale.crop(panel).getdata()))

            row['pose_quality']['position_eligible'] = False
            row['pose_quality']['orientation_eligible'] = False
            write_preview_snapshot(path, image, row)
            rejected = load_snapshot(path)
            self.assertEqual(rejected['attitudes'], [])
            self.assertEqual(marker_readout(rejected, True)[:3],
                             ('Tag seen • position unclear', 'Position unavailable', 'Orientation unavailable'))
            row['pose_quality']['reasons'] = ['large_reprojection_error']
            write_preview_snapshot(path, image, row)
            self.assertEqual(marker_readout(load_snapshot(path), True)[0], 'Tag seen • square fit failed')




def deck_tensor(x_bin=4, visible=True, size_bucket=2):
    tensor = [0] * 14
    tensor[x_bin] = 100
    tensor[9] = 50 if visible else -50
    tensor[10 + size_bucket] = 100
    return tensor


class DeckPreviewTests(unittest.TestCase):
    def test_view_round_trip_keeps_the_model_input_and_what_it_saw(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'deck_preview.json'
            pixels = bytes(range(256)) * 64
            write_deck_view(path, 7, deck_tensor(x_bin=7, size_bucket=0), 12.5, pixels)
            self.assertFalse(path.with_suffix('.tmp').exists())
            view = load_deck_view(path)
            self.assertEqual(view['image'].tobytes(), pixels)
            self.assertEqual((view['frame_id'], view['received_s']), (7, 12.5))
            lines = describe_view(view)
            self.assertEqual(lines['headline'], 'PERSON SEEN')
            self.assertEqual(lines['where'], 'Where: far right (column 8 of 9)')
            self.assertEqual(lines['size'], 'Size: far')
            self.assertEqual(lines['proposal'], 'Model proposes: turn right 30°/s')
            write_deck_view(path, 8, deck_tensor(visible=False), 13.)
            view = load_deck_view(path)
            self.assertIsNone(view['image'])
            self.assertEqual(describe_view(view)['headline'], 'NO PERSON')
            with self.assertRaises(ValueError):
                write_deck_view(path, 9, deck_tensor(), 14., b'short')

    def test_turn_words_follow_the_yaw_sign(self):
        # Positive yaw is counter-clockwise from above, so the nose swings left.
        self.assertEqual(turn_words(10.), 'turn left 10°/s')
        self.assertEqual(turn_words(-20.), 'turn right 20°/s')
        self.assertEqual(turn_words(0.), 'no turn')

    def test_panel_shades_the_detected_column_only_for_a_current_person(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'deck_preview.json'
            write_deck_view(path, 3, deck_tensor(x_bin=0), 1., bytes(128 * 128))
            write_deck_decision(path.with_name('deck_decision.json'), 3, 'Turned left 10° (heading now +10°)', 'sent')
            view = load_deck_view(path)
            width, height = DECK_COLUMN_PX, 800
            pad, top = 20, 70
            column_x, outside_x, y = pad + 10, pad + 200, top + 200
            seen = render_deck_panel(view, None, width, height, True)
            self.assertGreater(seen.getpixel((column_x, y))[1], seen.getpixel((outside_x, y))[1] + 20)
            stale = render_deck_panel(view, None, width, height, False)
            self.assertEqual(stale.getpixel((column_x, y)), stale.getpixel((outside_x, y)))
            self.assertEqual(render_deck_panel(None, None, width, height, False).size, (width, height))
            self.assertTrue(deck_is_current(dict(received_s=10.), {}, 11.))
            self.assertFalse(deck_is_current(dict(received_s=10.), {}, 13.))
            self.assertFalse(deck_is_current(dict(received_s=10.), {'finished': True}, 10.5))

    def test_follower_pairs_each_result_with_its_own_images(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
        from follower_bench import BenchFollower
        follower = BenchFollower(Path('unused'), 'deck', 'wlan', 10)
        follower.recorder = Mock()
        raw, image = bytes([5]) * (324 * 244), bytes([9]) * (128 * 128)
        follower.keep_model_input(dict(kind=1, frame_id=4, data=raw))
        follower.keep_model_input(dict(kind=2, frame_id=4, data=image))
        result = dict(frame_id=4, tensor=deck_tensor(), host_record_received_s=2.)
        follower.hand_off_images(result)
        follower.recorder.submit.assert_called_once_with(result, raw, image)
        # A result whose images did not arrive is saved without pictures, never with old ones.
        follower.hand_off_images(dict(result, frame_id=5))
        self.assertEqual(follower.recorder.submit.call_args.args[1:], (None, None))


class DeckRecorderTests(unittest.TestCase):
    def result(self, frame_id, **kwargs):
        return dict(frame_id=frame_id, tensor=deck_tensor(**kwargs), host_record_received_s=10. + frame_id)

    def test_saved_images_round_trip_through_the_export_tool(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
        from export_deck_frames import load_frames, main as export
        from webcam_bench.deck_recorder import DeckRecorder
        with tempfile.TemporaryDirectory() as tmp:
            session = Path(tmp)
            folder = session / 'follower'
            folder.mkdir()
            preview = session / 'deck_preview.json'
            recorder = DeckRecorder(folder, preview).start()
            raw = [bytes([n]) * (324 * 244) for n in (1, 2)]
            image = [bytes([n]) * (128 * 128) for n in (3, 4)]
            recorder.submit(self.result(1, x_bin=0), raw[0], image[0])
            recorder.submit(self.result(2, visible=False), raw[1], None)
            recorder.close()
            self.assertEqual(recorder.summary(), dict(frames_saved=2, frames_dropped=0, save_errors=0,
                                                      preview_errors=0, still_running=False))
            frames = list(load_frames(folder))
            self.assertEqual([f['frame_id'] for f in frames], [1, 2])
            self.assertEqual(frames[0]['raw'].tobytes(), raw[0])
            self.assertEqual(frames[0]['model_input'].tobytes(), image[0])
            self.assertEqual(frames[1]['raw'].tobytes(), raw[1])
            self.assertNotIn('model_input', frames[1])
            self.assertEqual(load_deck_view(preview)['frame_id'], 2)
            with contextlib.redirect_stdout(io.StringIO()) as printed:
                export([str(session)])
            self.assertIn('PERSON SEEN', printed.getvalue())
            self.assertEqual(sorted(p.name for p in (folder / 'deck_frames').iterdir()),
                             ['000001.png', '000002.png'])
            self.assertTrue((folder / 'deck_review.gif').exists())

    def test_a_stuck_recorder_never_holds_up_the_deck_reader(self):
        from webcam_bench import deck_recorder
        with tempfile.TemporaryDirectory() as tmp:
            release = threading.Event()
            recorder = deck_recorder.DeckRecorder(Path(tmp))
            original = recorder._run
            def stuck():
                release.wait(5)
                original()
            recorder._run = stuck
            recorder.start()
            started = time.monotonic()
            for frame_id in range(1, deck_recorder.QUEUE_FRAMES + 11):
                recorder.submit(self.result(frame_id), bytes(324 * 244), bytes(128 * 128))
            self.assertLess(time.monotonic() - started, .1)
            self.assertEqual(recorder.dropped, 10)
            release.set()
            recorder.close()
            self.assertEqual(recorder.saved, deck_recorder.QUEUE_FRAMES)

    def test_recorder_thread_runs_at_background_priority(self):
        from webcam_bench import deck_recorder
        seen = []
        with tempfile.TemporaryDirectory() as tmp, \
                patch('webcam_bench.deck_recorder.os.setpriority', side_effect=lambda *a: seen.append(a)):
            recorder = deck_recorder.DeckRecorder(Path(tmp)).start()
            recorder.close()
        self.assertEqual(len(seen), 1)
        self.assertEqual(seen[0][2], deck_recorder.BACKGROUND_NICE)
        self.assertNotEqual(seen[0][1], threading.get_native_id())


class DeckWindowLaunchTests(unittest.TestCase):
    def test_window_gets_the_deck_preview_only_when_asked(self):
        for present in (True, False):
            with tempfile.TemporaryDirectory() as tmp:
                deck = Path(tmp) / 'deck_preview.json'
                guide = StageGuide(tmp, deck_preview=deck if present else None)
                process = Mock(); process.poll.return_value = None
                def create(*args, **kwargs):
                    guide.ready_file.touch()
                    return process
                with patch('webcam_bench.bench_cues.subprocess.Popen', side_effect=create) as launch:
                    guide.start()
                    command = launch.call_args.args[0]
                    guide.close()
                self.assertEqual('--deck-preview' in command, present)
                if present:
                    self.assertEqual(command[command.index('--deck-preview') + 1], str(deck))


if __name__ == '__main__':
    unittest.main()
