import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from webcam_bench.bench_cues import StageGuide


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
            guide = StageGuide(tmp)
            process = Mock(); process.poll.return_value = None
            def create(*args, **kwargs):
                guide.ready_file.touch()
                return process
            with patch('webcam_bench.bench_cues.subprocess.Popen', side_effect=create) as launch:
                guide.start()
                command = launch.call_args.args[0]
                self.assertEqual(command[0], '/usr/bin/python3')
                self.assertIn('--stop', command)
                self.assertNotIn('--bench-radio', command)
                guide.finish(True); guide.close()
            self.assertTrue(json.loads(guide.state.read_text())['finished'])


if __name__ == '__main__':
    unittest.main()
