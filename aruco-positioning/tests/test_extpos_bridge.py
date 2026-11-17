import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType
import unittest
from unittest.mock import Mock,patch

from webcam_bench.extpos_bridge import ExtposBridge,deliver_diagnostic
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import external_position_bench as bench


def config():
    return dict(origin_marker_camera_m=[1,2,3],camera_to_world_rotation=[[0,0,1],[-1,0,0],[0,-1,0]],
                alignment_confirmed=True,alignment_notes='SYNTHETIC known axes, not a physical alignment',max_abs_world_position_m=[1,1,1])


def row(t=10,index=1,eligible=True,position=(1.1,2.2,3.3)):
    return dict(host_payload_received_s=t,host_processing_finished_s=t+.05,capture_index=index,
                pose_quality=dict(position_eligible=eligible,translation_m=list(position)))


class ExtposTests(unittest.TestCase):
    def test_known_camera_to_world_rotation_and_origin(self):
        result=ExtposBridge(config()).update(row(),10.05)
        self.assertTrue(result['bench_eligible'])
        for actual,expected in zip(result['world_marker_m'],[.3,-.1,-.2]):self.assertAlmostEqual(actual,expected)
        self.assertFalse(result['valid_for_control']);self.assertFalse(result['flight_send_allowed'])

    def test_bad_unconfirmed_or_reflected_alignment_rejected(self):
        for key,value in [('alignment_confirmed',False),('alignment_notes',''),
                          ('camera_to_world_rotation',[[1,0,0],[0,1,0],[0,0,-1]]),
                          ('camera_to_world_rotation',[[2,0,0],[0,1,0],[0,0,1]])]:
            c=config();c[key]=value
            with self.assertRaises(ValueError):ExtposBridge(c)

    def test_stale_future_rejected_invalid_and_out_of_bounds_never_delivered(self):
        for sample,now in [(row(),11),(row(),9),(row(eligible=False),10.05),
                           (row(position=(float('nan'),2,3)),10.05),(row(position=(10,2,3)),10.05)]:
            result=ExtposBridge(config()).update(sample,now);sink=Mock()
            self.assertFalse(deliver_diagnostic(result,sink));sink.assert_not_called()

    def test_duplicate_and_gap_do_not_resend_or_hold_position(self):
        adapter=ExtposBridge(config());adapter.update(row(),10.05)
        self.assertEqual(adapter.update(row(),10.1)['reason'],'old_or_duplicate_frame')
        result=adapter.update(row(11,2),11.05)
        self.assertEqual(result['reason'],'receipt_gap');self.assertIsNone(result['world_marker_m'])

    def test_delivery_uses_only_injected_position_sink(self):
        result=ExtposBridge(config()).update(row(),10.05);sink=Mock()
        self.assertTrue(deliver_diagnostic(result,sink));sink.assert_called_once_with(*result['world_marker_m'])
        self.assertFalse(deliver_diagnostic({'status':'diagnostic_position'},sink))

    def test_tail_waits_for_complete_new_line_and_coalesces(self):
        stream=io.BytesIO(b'{"index":1}\n{"index":2}\n{"index":3')
        iterator=bench.tail_new_rows(stream)
        self.assertEqual(next(iterator),{'index':2});self.assertIsNone(next(iterator))
        offset=stream.tell();stream.seek(0,2);stream.write(b'}\n');stream.seek(offset)
        self.assertEqual(next(iterator),{'index':3})

    def test_radio_without_props_off_rejected_before_connection(self):
        with patch.object(sys,'argv',['bench','--frames','missing','--transform','missing','--output','missing','--bench-radio','--uri','radio://0/90/2M/TEST']),contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):bench.main()

    def test_offline_replay_uses_no_radio_and_never_claims_positions_sent(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);profile=root/'config.json';profile.write_text(json.dumps(config()))
            frames=root/'frames.jsonl';frames.write_text(json.dumps(row())+'\n'+json.dumps(row(10.1,2,False))+'\n')
            output=root/'review'
            with patch.object(sys,'argv',['bench','--frames',str(frames),'--transform',str(profile),'--output',str(output)]),contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bench.main(),0)
            report=json.loads((output/'summary.json').read_text())
            self.assertEqual(report['positions_sent'],0);self.assertEqual(report['diagnostic_proposals'],1)
            self.assertEqual(report['blocked'],1);self.assertFalse(report['flight_ready'])

    def test_mock_radio_path_sends_position_only_without_arming_or_parameter_writes(self):
        cf=Mock();cf.param.get_value.return_value='2'
        scf=Mock();scf.cf=cf
        context=Mock();context.__enter__=Mock(return_value=scf);context.__exit__=Mock(return_value=False)
        cflib=ModuleType('cflib');crtp=ModuleType('cflib.crtp');crtp.init_drivers=Mock();cflib.crtp=crtp
        crazy=ModuleType('cflib.crazyflie');crazy.Crazyflie=Mock(return_value=cf)
        sync=ModuleType('cflib.crazyflie.syncCrazyflie');sync.SyncCrazyflie=Mock(return_value=context)
        log=ModuleType('cflib.crazyflie.log');log.LogConfig=Mock(return_value=Mock())
        modules={'cflib':cflib,'cflib.crtp':crtp,'cflib.crazyflie':crazy,
                 'cflib.crazyflie.syncCrazyflie':sync,'cflib.crazyflie.log':log}
        terminal=Mock();terminal.isatty.return_value=True;terminal.readline.return_value='q\n'
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);profile=root/'config.json';profile.write_text(json.dumps(config()))
            frames=root/'frames.jsonl';frames.write_text('');output=root/'review'
            argv=['bench','--frames',str(frames),'--transform',str(profile),'--output',str(output),
                  '--bench-radio','--props-off','--uri','radio://0/90/2M/TEST']
            with patch.dict(sys.modules,modules),patch.object(sys,'argv',argv),patch.object(sys,'stdin',terminal), \
                    patch('builtins.input',return_value='ready'),patch.object(bench.time,'monotonic',return_value=10.05), \
                    patch.object(bench.time,'sleep'), \
                    patch.object(bench,'tail_new_rows',return_value=iter([row()])), \
                    patch('select.select',side_effect=[([],[],[]),([terminal],[],[])]),contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bench.main(),0)
            report=json.loads((output/'summary.json').read_text());self.assertEqual(report['positions_sent'],1)
        cf.extpos.send_extpos.assert_called_once()
        cf.param.set_value.assert_not_called();cf.supervisor.send_arming_request.assert_not_called()
        self.assertEqual(cf.commander.mock_calls,[]);self.assertEqual(cf.high_level_commander.mock_calls,[])


if __name__=='__main__':unittest.main()
