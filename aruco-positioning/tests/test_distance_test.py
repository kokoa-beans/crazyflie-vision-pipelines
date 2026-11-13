"""Capture orchestration tests use mocks; no hardware or network fixtures."""
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location('distance_runner', Path(__file__).resolve().parents[1]/'tools/distance_test.py')
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


class DistanceRunnerTests(unittest.TestCase):
    def invoke(self, output, answers=(), plan_only=False, capture_status='completed'):
        def fake_capture(command, **kwargs):
            folder = Path(command[command.index('--output')+1])
            folder.mkdir()
            (folder/'summary.json').write_text(json.dumps({'status':capture_status}))
            return SimpleNamespace(returncode=0 if capture_status=='completed' else 1)
        argv = ['distance_test.py','--output',str(output)] + (['--plan-only'] if plan_only else [])
        with patch.object(runner.sys,'argv',argv), patch('builtins.input',side_effect=answers) as prompt, \
                patch.object(runner.subprocess,'run',side_effect=fake_capture) as capture, \
                contextlib.redirect_stdout(io.StringIO()):
            result = runner.main()
        return result,json.loads((output/'test_plan.json').read_text()),prompt.call_count,capture.call_count

    def test_plan_only_never_prompts_or_captures(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,prompts,captures=self.invoke(Path(tmp)/'run',plan_only=True)
            self.assertEqual((code,prompts,captures),(0,0,0))
            self.assertEqual(plan['status'],'planned')
            self.assertEqual([t['label'] for t in plan['trials']],['close','medium','far'])
            self.assertTrue(all(t['measured_range_m'] is None for t in plan['trials']))

    def test_three_captures_record_reference_and_stationarity(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['1','2','3','','y','','','n','moved','','','unsure'])
            self.assertEqual((code,captures),(0,3))
            self.assertEqual(plan['status'],'three_captures_completed')
            self.assertEqual([t['measured_range_m'] for t in plan['trials']],[1,2,3])
            self.assertEqual([t['stationary_confirmed'] for t in plan['trials']],[True,False,None])

    def test_operator_cancel_starts_no_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['','','','q'])
            self.assertEqual((code,captures),(1,0))
            self.assertEqual(plan['status'],'operator_stopped')

    def test_failed_capture_retained_and_remaining_not_started(self):
        with tempfile.TemporaryDirectory() as tmp:
            output=Path(tmp)/'run'
            code,plan,_,captures=self.invoke(output,answers=['1','2','3',''],capture_status='failed')
            self.assertEqual((code,captures),(1,1))
            self.assertEqual(plan['status'],'capture_incomplete')
            self.assertTrue((output/'close/summary.json').exists())
            self.assertEqual([t['status'] for t in plan['trials']],['failed','planned','planned'])


if __name__=='__main__':
    unittest.main()
