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
import medium_motion_test as runner


class MediumMotionTests(unittest.TestCase):
    def invoke(self,folder,answers=(),plan_only=False,status='completed',mode='scale-aware-v2',interrupt_countdown=False,protocol='medium-motion'):
        self.events=[]
        def countdown(unused):
            self.events.append('sleep')
            if interrupt_countdown:raise KeyboardInterrupt
        def fake_capture(command,**kwargs):
            self.events.append('capture')
            target=Path(command[command.index('--output')+1]);target.mkdir()
            (target/'summary.json').write_text(json.dumps(dict(status=status,marker_corner_mode=mode)))
            return SimpleNamespace(returncode=0 if status=='completed' else 1)
        argv=['medium_motion_test.py','--output',str(folder)]+(['--plan-only'] if plan_only else [])
        with patch.object(runner.sys,'argv',argv),patch('builtins.input',side_effect=answers) as prompt, \
                patch.object(runner.time,'sleep',side_effect=countdown), \
                patch.object(runner.subprocess,'run',side_effect=fake_capture) as capture,contextlib.redirect_stdout(io.StringIO()):
            code=runner.main(protocol=protocol)
        return code,json.loads((folder/'test_plan.json').read_text()),prompt.call_count,capture.call_count

    def test_plan_only_opens_nothing_and_preserves_diagnostic_settings(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,prompts,captures=self.invoke(Path(tmp)/'run',plan_only=True)
        self.assertEqual((code,prompts,captures),(0,0,0))
        self.assertEqual(len(plan['trials']),5)
        for trial in plan['trials']:
            cmd=trial['command']
            for key,value in [('--seconds','20'),('--corner-mode','scale-aware-v2'),('--pose-min-edge-px','30')]:
                self.assertEqual(cmd[cmd.index(key)+1],value)
        self.assertIsNone(plan['reference_displacement_m'])
        self.assertEqual(self.events,[])

    def test_complete_capture_keeps_operator_notes(self):
        with tempfile.TemporaryDirectory() as tmp:
            answers=['ready','held fixed','y', 'ready','', 'ready','', 'ready','','y', 'ready','covered 5-7 s']
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=answers)
        self.assertEqual((code,captures),(0,5))
        self.assertEqual(plan['status'],'all_tests_completed')
        self.assertEqual(plan['trials'][0]['operator_notes'],'held fixed')
        self.assertTrue(all(t['operator_ready_confirmed'] for t in plan['trials']))
        self.assertEqual(self.events,(['sleep']*5+['capture'])*5)

    def test_cancel_never_captures(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['q'])
        self.assertEqual((code,captures),(1,0))
        self.assertEqual(plan['status'],'operator_stopped')
        self.assertEqual(self.events,[])

    def test_failed_capture_retains_partial_summary(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)/'run'
            code,plan,_,captures=self.invoke(folder,answers=['ready'],status='failed')
            self.assertTrue((folder/'still/summary.json').exists())
        self.assertEqual((code,captures),(1,1))
        self.assertEqual(plan['status'],'capture_incomplete')
        self.assertEqual(plan['trials'][0]['status'],'failed')
        self.assertEqual(plan['trials'][1]['status'],'planned')

    def test_wrong_mode_is_not_called_a_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['ready'],mode='legacy')
        self.assertEqual((code,captures),(1,1))
        self.assertEqual(plan['trials'][0]['status'],'configuration_mismatch')

    def test_empty_or_unrecognized_answers_never_start_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,prompts,captures=self.invoke(Path(tmp)/'run',answers=['','yes','q'])
        self.assertEqual((code,prompts,captures),(1,3,0))
        self.assertFalse(plan['trials'][0]['operator_ready_confirmed'])
        self.assertEqual(self.events,[])

    def test_interrupt_during_countdown_never_captures(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['ready'],interrupt_countdown=True)
        self.assertEqual((code,captures),(1,0))
        self.assertEqual(plan['status'],'operator_interrupted')

    def test_second_test_does_not_reuse_first_ready(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['ready','','y','','yes','q'])
        self.assertEqual((code,captures),(1,1))
        self.assertEqual(plan['trials'][0]['status'],'completed')
        self.assertFalse(plan['trials'][1]['operator_ready_confirmed'])
        self.assertEqual(self.events,['sleep']*5+['capture'])

    def test_mounted_plan_only_has_explicit_axes_and_no_hardware(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,prompts,captures=self.invoke(Path(tmp)/'run',plan_only=True,protocol='mounted-axes')
        self.assertEqual((code,prompts,captures),(0,0,0))
        self.assertEqual([t['label'] for t in plan['trials']],['still','world_up','world_forward','world_left','tilt_rotation'])
        self.assertFalse(plan['alignment_confirmed'])
        self.assertFalse(plan['aircraft_unpowered_confirmed'])
        self.assertEqual(self.events,[])

    def test_mounted_requires_unpowered_confirmation_before_ready(self):
        with tempfile.TemporaryDirectory() as tmp:
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=['ready','yes','q'],protocol='mounted-axes')
        self.assertEqual((code,captures),(1,0))
        self.assertFalse(plan['aircraft_unpowered_confirmed'])
        self.assertEqual(self.events,[])

    def test_mounted_each_clip_has_own_ready_and_countdown(self):
        with tempfile.TemporaryDirectory() as tmp:
            answers=['unpowered','upright facing phone','toward window',
                     'ready','','y', 'ready','', 'ready','', 'ready','', 'ready','']
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=answers,protocol='mounted-axes')
        self.assertEqual((code,captures),(0,5))
        self.assertTrue(plan['aircraft_unpowered_confirmed'])
        self.assertEqual(plan['mounting_description'],'upright facing phone')
        self.assertEqual(plan['forward_reference'],'toward window')
        self.assertFalse(plan['alignment_confirmed'])
        self.assertEqual(self.events,(['sleep']*5+['capture'])*5)

    def test_mounted_blank_second_ready_does_not_start(self):
        with tempfile.TemporaryDirectory() as tmp:
            answers=['unpowered','upright','toward window','ready','','y','','q']
            code,plan,_,captures=self.invoke(Path(tmp)/'run',answers=answers,protocol='mounted-axes')
        self.assertEqual((code,captures),(1,1))
        self.assertFalse(plan['trials'][1]['operator_ready_confirmed'])


if __name__=='__main__':unittest.main()
