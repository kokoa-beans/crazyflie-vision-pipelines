"""User workflow checks use mocked subprocesses only; no live camera fixtures."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import medium_displacement_test as runner
from webcam_bench.corner_probe import ScaleAwareTracker
from webcam_bench.usb import marker_tracker


class MediumDisplacementTests(unittest.TestCase):
    def invoke(self,path,answers=(),plan_only=False,status='completed',mode='scale-aware-v2'):
        def fake_capture(command,**kwargs):
            target=Path(command[command.index('--output')+1]);target.mkdir()
            (target/'summary.json').write_text(json.dumps(dict(status=status,marker_corner_mode=mode)))
            return SimpleNamespace(returncode=0 if status=='completed' else 1)
        argv=['medium_displacement_test.py','--output',str(path)]+(['--plan-only'] if plan_only else [])
        with patch.object(runner.sys,'argv',argv),patch('builtins.input',side_effect=answers) as prompts, \
                patch.object(runner.subprocess,'run',side_effect=fake_capture) as capture,contextlib.redirect_stdout(io.StringIO()):
            code=runner.main()
        return code,json.loads((path/'test_plan.json').read_text()),prompts.call_count,capture.call_count

    def test_plan_only_never_prompts_or_captures(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,prompts,captures=self.invoke(Path(tmp)/'run',plan_only=True)
        self.assertEqual((code,prompts,captures),(0,0,0))
        self.assertIsNone(plan['reference_displacement_mm'])
        for trial in plan['trials']:
            cmd=trial['command']
            self.assertEqual(cmd[cmd.index('--corner-mode')+1],'scale-aware-v2')
            self.assertEqual(cmd[cmd.index('--pose-min-edge-px')+1],'30')

    def test_known_reference_and_placement_confirmation_survive_three_captures(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['240','2','3','guide',
                                            '','y','y','','','y','y','','','y','y',''])
        self.assertEqual((code,captures),(0,3))
        self.assertEqual(plan['status'],'three_captures_completed')
        self.assertEqual(plan['reference_displacement_mm'],240)
        self.assertEqual(plan['reference_uncertainty_mm'],3)
        self.assertTrue(all(t['placement_confirmed'] and t['stationary_confirmed'] for t in plan['trials']))

    def test_unknown_reference_or_operator_cancel_does_not_launch(self):
        for answers in [['','q'],['','2','','','q']]:
            with tempfile.TemporaryDirectory() as tmp:
                code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=answers)
            self.assertEqual((code,captures),(1,0))

    def test_incomplete_capture_preserves_evidence_and_stops(self):
        with tempfile.TemporaryDirectory() as tmp:
            target=Path(tmp)/'run'
            code,plan,_,captures=self.invoke(target,answers=['','2','','',''],status='failed')
            self.assertTrue((target/'medium_A_start/summary.json').exists())
        self.assertEqual((code,captures),(1,1))
        self.assertEqual(plan['status'],'capture_incomplete')
        self.assertEqual(plan['trials'][1]['status'],'planned')

    def test_wrong_detector_mode_does_not_silently_continue(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['','2','','',''],mode='legacy')
        self.assertEqual((code,captures),(1,1))
        self.assertEqual(plan['trials'][0]['status'],'configuration_mismatch')

    def test_tracker_selection_preserves_default_and_requires_explicit_candidate(self):
        self.assertNotIsInstance(marker_tracker('legacy'),ScaleAwareTracker)
        self.assertIsInstance(marker_tracker('scale-aware-v2'),ScaleAwareTracker)
        with self.assertRaises(ValueError):
            marker_tracker('typo')


if __name__=='__main__':
    unittest.main()
