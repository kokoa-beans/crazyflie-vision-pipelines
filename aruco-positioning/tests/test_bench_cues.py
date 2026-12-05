import contextlib
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from webcam_bench.bench_cues import StageGuide
from webcam_bench.preview_snapshot import write_preview_snapshot

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_cue_window import load_snapshot, marker_readout, preview_is_current, render_dashboard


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


if __name__ == '__main__':
    unittest.main()
