from __future__ import annotations

import argparse
import json
import os
import queue
import socket
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from webcam_bench.latest import LatestJPEG, open_pose_pipe, publish_pose, take_latest_pose
from webcam_bench.pose import render_pose_view
from webcam_bench.pose_quality import PoseQuality, display_pose
from webcam_bench.usb import MultipartJPEG, stream_usb


class PushReader:
    def __init__(self):
        self.queue = queue.Queue()

    def frame(self):
        value = self.queue.get(timeout=2)
        if isinstance(value, Exception):
            raise value
        return value

    def interrupt(self):
        self.queue.put(OSError('test cancellation'))


class LatestReceiverTests(unittest.TestCase):
    def test_pose_feed_replaces_queued_packets_and_delivers_latest_rejection(self):
        reader, writer = open_pose_pipe()
        with os.fdopen(reader, 'rb', buffering=0), os.fdopen(writer, 'wb', buffering=0) as writer_file:
            superseded = 0
            for index in range(100):
                row = dict(capture_index=index, pose_quality={'position_eligible': index < 99})
                superseded += publish_pose(writer, reader, row)
            self.assertGreater(superseded, 0)
            self.assertEqual(take_latest_pose(reader), row)
            self.assertIsNone(take_latest_pose(reader))
            writer_file.close()
            with self.assertRaisesRegex(RuntimeError, 'pose channel closed'):
                take_latest_pose(reader)

    def wait_received(self, receiver, count):
        with receiver.condition:
            self.assertTrue(receiver.condition.wait_for(lambda: receiver.received >= count, timeout=2))

    def test_slow_consumer_gets_newest_frame_and_counts_replacements(self):
        reader=PushReader();receiver=LatestJPEG(reader,reader.interrupt).start()
        try:
            for i in range(3):
                reader.queue.put(bytes([i]));self.wait_received(receiver,i+1)
            packet=receiver.take()
            self.assertEqual((packet.index,packet.payload),(2,b'\x02'))
            self.assertIsNone(receiver.take(timeout=.01))
            snap=receiver.snapshot()
            self.assertEqual(snap['capture_superseded_frames'],2)
            self.assertEqual(snap['capture_received_frames'],snap['capture_taken_frames']+
                             snap['capture_superseded_frames']+snap['capture_pending_frames'])
            reader.queue.put(b'next');self.wait_received(receiver,4)
            self.assertEqual(receiver.take().index,3)
        finally:
            receiver.stop()
        self.assertFalse(receiver.thread.is_alive())

    def test_receiver_error_prevents_delivering_pending_frame(self):
        reader=PushReader();receiver=LatestJPEG(reader,reader.interrupt).start()
        try:
            reader.queue.put(b'old');self.wait_received(receiver,1)
            reader.queue.put(ValueError('malformed JPEG'))
            with receiver.condition:
                self.assertTrue(receiver.condition.wait_for(lambda: receiver.error is not None,timeout=2))
            with self.assertRaisesRegex(RuntimeError,'malformed JPEG'):
                receiver.take()
        finally:
            receiver.stop()

    def test_socket_shutdown_unblocks_multipart_read_before_response_close(self):
        left,right=socket.socketpair();left.settimeout(1);stream=left.makefile('rb')
        receiver=LatestJPEG(MultipartJPEG(stream,'multipart/x-mixed-replace;boundary=test'),
                            lambda:left.shutdown(socket.SHUT_RDWR)).start()
        try:
            try:
                receiver.stop()
            except PermissionError:
                self.skipTest('sandbox denies socket shutdown; controlled cancellation tested separately')
            self.assertFalse(receiver.thread.is_alive())
        finally:
            right.close();stream.close();left.close()

    def test_usb_loop_processes_newest_source_index_and_preserves_unknown_latency(self):
        ok,data=cv2.imencode('.jpg',np.full((32,48,3),150,np.uint8));self.assertTrue(ok)
        reader=PushReader()
        for _ in range(3):reader.queue.put(data.tobytes())
        class PrefilledLatest(LatestJPEG):
            def start(self):
                super().start()
                with self.condition:
                    if not self.condition.wait_for(lambda:self.received==3,timeout=2):
                        raise RuntimeError('test source did not start')
                return self
        with tempfile.TemporaryDirectory() as temp:
            args=argparse.Namespace(output=Path(temp)/'capture',host='172.20.10.1',port=4747,
                width=1920,height=1080,seconds=.15,preview=False,rotate=0,track_marker=True,
                save_first_frame=False,save_frame_every=1,receive_mode='latest',corner_mode='scale-aware-v2')
            response=Mock();response.status=200
            response.getheader.return_value='multipart/x-mixed-replace;boundary=test'
            connection=Mock();connection.getresponse.return_value=response
            connection.sock.shutdown.side_effect=lambda unused:reader.interrupt()
            with patch('webcam_bench.usb.usb_route',return_value={'source_address':'172.20.10.4'}), \
                    patch('webcam_bench.usb.http.client.HTTPConnection',return_value=connection), \
                    patch('webcam_bench.usb.MultipartJPEG',return_value=reader), \
                    patch('webcam_bench.usb.LatestJPEG',PrefilledLatest),patch('builtins.print'):
                self.assertEqual(stream_usb(args),0)
            rows=[json.loads(x) for x in (args.output/'frames.jsonl').read_text().splitlines()]
            report=json.loads((args.output/'summary.json').read_text())
            self.assertEqual(len(rows),1)
            self.assertEqual(rows[0]['capture_index'],2)
            self.assertEqual(report['capture_received_frames'],3)
            self.assertEqual(report['capture_superseded_frames'],2)
            self.assertEqual(report['marker_corner_mode'],'scale-aware-v2')
            self.assertEqual(rows[0]['marker']['corner_refinement'],[])
            self.assertLess(rows[0]['host_queue_age_ms'],200)
            self.assertIsNone(report['end_to_end_latency_ms'])
            self.assertIsNone(report['sensor_frame_drops'])
            connection.sock.shutdown.assert_called_once()
            response.close.assert_called_once()
            self.assertEqual((args.output/rows[0]['saved_frame']).read_bytes(),data.tobytes())

    def test_underside_angles_in_preview_match_the_saved_photo_frame(self):
        ok, jpeg = cv2.imencode('.jpg', np.full((32, 48, 3), 150, np.uint8))
        self.assertTrue(ok)
        reader = Mock()
        reader.frame.return_value = jpeg.tobytes()
        response = Mock(status=200)
        connection = Mock()
        connection.getresponse.return_value = response

        def estimate(yaw_deg):
            tag = np.diag([1., -1, -1])
            yaw = cv2.Rodrigues(np.deg2rad([0, 0, yaw_deg]))[0]
            candidate = dict(translation_m=[0, 0, .5], reprojection_rms_px=0.,
                             rotation_vector_rad=cv2.Rodrigues(yaw @ tag)[0].flatten().tolist())
            return dict(candidate, candidates=[candidate], orientation_ambiguous=False,
                        status='provisional_estimate', warnings=[], range_m=.5)

        estimator = Mock(size=(48, 32), metadata={})
        estimator.estimate.side_effect = [estimate(yaw) for yaw in (0, 0, 0, 5)]
        tracker = Mock()
        tracker.observe.return_value = dict(detected=True, corners_px=None)
        reader_fd, writer_fd = open_pose_pipe()
        with tempfile.TemporaryDirectory() as temp:
            args = argparse.Namespace(output=Path(temp)/'run', host='172.20.10.1', port=4747,
                width=48, height=32, seconds=2, preview=True, rotate=0, track_marker=True,
                save_first_frame=False, save_frame_every=1e-9, receive_mode='sequential',
                calibration=Path('mock.json'), marker_mm=40, pose_min_edge_px=30,
                pose_max_error_px=2, underside_angles=True, opencv_threads=2, grayscale_decode=True,
                pose_feed_fds=(reader_fd, writer_fd))
            with patch.dict('os.environ', {'DISPLAY': 'mock'}), \
                    patch('webcam_bench.usb.usb_route', return_value={'source_address': '172.20.10.4'}), \
                    patch('webcam_bench.usb.http.client.HTTPConnection', return_value=connection), \
                    patch('webcam_bench.usb.MultipartJPEG', return_value=reader), \
                    patch('webcam_bench.usb.marker_tracker', return_value=tracker), \
                    patch('webcam_bench.pose.PoseEstimator', return_value=estimator), \
                    patch('webcam_bench.usb.publish_pose', wraps=publish_pose) as publish, \
                    patch('webcam_bench.pose.draw_pose_overlay') as draw, \
                    patch.object(cv2, 'setNumThreads') as set_threads, \
                    patch.object(cv2, 'getNumThreads', return_value=2), \
                    patch.multiple(cv2, namedWindow=Mock(), resizeWindow=Mock(), imshow=Mock(),
                                   destroyAllWindows=Mock(), getWindowProperty=Mock(return_value=1),
                                   waitKey=Mock(side_effect=[-1, -1, -1, ord('q')])), patch('builtins.print'):
                self.assertEqual(stream_usb(args), 0)
            rows = [json.loads(line) for line in (args.output/'frames.jsonl').read_text().splitlines()]
            report = json.loads((args.output/'summary.json').read_text())
            self.assertEqual(report['pose_feed_published'], len(rows))
            self.assertLess(report['pose_feed_superseded'], len(rows))
            for call, row in zip(publish.call_args_list, rows):
                packet = call.args[2]
                self.assertEqual(packet['capture_index'], row['capture_index'])
                self.assertEqual(packet['jpeg_sha256'], row['jpeg_sha256'])
                self.assertEqual(packet['pose_quality'], row['pose_quality'])
                self.assertEqual(packet['pose']['candidates'], row['pose']['candidates'])
            set_threads.assert_called_once_with(2)
            self.assertEqual(report['opencv_threads'], 2)
            self.assertEqual(report['jpeg_decode_mode'], 'grayscale')
            self.assertEqual(tracker.observe.call_args.args[0].shape, (32, 48))
            for row in rows:
                for field in ('jpeg_decode_and_rotate_ms', 'marker_detection_ms', 'pose_estimation_ms'):
                    self.assertGreaterEqual(row[field], 0.)
            self.assertEqual(report['underside_angle_reference_capture_index'], rows[2]['capture_index'])
            self.assertIsNone(rows[1]['underside_angles_deg'])
            self.assertAlmostEqual(rows[3]['underside_angles_deg']['yaw'], 5)
            self.assertEqual(draw.call_args.args[1]['underside_angles_deg'], rows[3]['underside_angles_deg'])
            self.assertEqual((args.output/rows[3]['saved_frame']).read_bytes(), jpeg.tobytes())

    def test_usb_loop_discards_host_stale_packet_before_decoding(self):
        reader=PushReader();reader.queue.put(b'not decoded')
        class OldLatest(LatestJPEG):
            def __init__(self,reader,interrupt):
                super().__init__(reader,interrupt,clock=lambda:time.monotonic()-1)
            def start(self):
                super().start()
                with self.condition:self.condition.wait_for(lambda:self.received==1,timeout=2)
                return self
        with tempfile.TemporaryDirectory() as temp:
            args=argparse.Namespace(output=Path(temp)/'old',host='172.20.10.1',port=4747,
                width=1920,height=1080,seconds=.1,preview=False,rotate=0,track_marker=False,
                save_first_frame=False,save_frame_every=0,receive_mode='latest')
            response=Mock();response.status=200
            response.getheader.return_value='multipart/x-mixed-replace;boundary=test'
            connection=Mock();connection.getresponse.return_value=response
            connection.sock.shutdown.side_effect=lambda unused:reader.interrupt()
            with patch('webcam_bench.usb.usb_route',return_value={'source_address':'172.20.10.4'}), \
                    patch('webcam_bench.usb.http.client.HTTPConnection',return_value=connection), \
                    patch('webcam_bench.usb.MultipartJPEG',return_value=reader), \
                    patch('webcam_bench.usb.LatestJPEG',OldLatest), \
                    patch('webcam_bench.usb.cv2.imdecode') as decode,patch('builtins.print'):
                self.assertEqual(stream_usb(args),1)
            decode.assert_not_called()
            report=json.loads((args.output/'summary.json').read_text())
            self.assertEqual(report['host_stale_frames_skipped'],1)
            self.assertEqual(report['frames'],0)
            self.assertFalse(report['flight_ready'])


def candidate(rotation=(0.,0.,0.),translation=(0.,0.,1.),error=.1):
    return {'rotation_vector_rad':list(rotation),'translation_m':list(translation),'reprojection_rms_px':error}


def pose(translation=(0.,0.,1.),rotation=(0.,0.,0.),ambiguous=False):
    first=candidate(rotation,translation)
    return {'status':'provisional_estimate','translation_m':list(translation),
            'rotation_vector_rad':list(rotation),'reprojection_rms_px':.1,
            'depth_m':translation[2],'range_m':float(np.linalg.norm(translation)),
            'candidates':[first],'orientation_ambiguous':ambiguous,
            'warnings':['planar_pose_ambiguity'] if ambiguous else [],'valid_for_control':False}


class PoseQualityTests(unittest.TestCase):
    def warm(self, tracker, value=None):
        value=pose() if value is None else value
        for t in (1.,1.05,1.10):quality=tracker.update(value,t,50)
        return quality

    def test_position_survives_orientation_ambiguity_without_anchor(self):
        tracker=PoseQuality();raw=pose(ambiguous=True)
        raw['candidates'].append(candidate(rotation=(.5,0,0),translation=(.001,0,1),error=.11))
        quality=self.warm(tracker,raw)
        self.assertTrue(quality['position_eligible'])
        self.assertFalse(quality['orientation_eligible'])
        self.assertEqual(quality['orientation_status'],'ambiguous_no_anchor')
        display=display_pose(raw,quality)
        self.assertIsNotNone(display['translation_m'])
        self.assertIsNone(display['rotation_vector_rad'])
        self.assertEqual(render_pose_view(display).shape,(600,960,3))

    def test_continuity_selects_supported_second_candidate_but_keeps_uncertainty(self):
        tracker=PoseQuality();self.warm(tracker)
        raw=pose(rotation=(1.2,0,0),ambiguous=True)
        raw['candidates'].append(candidate(rotation=(.01,0,0),error=.11))
        quality=tracker.update(raw,1.15,50)
        self.assertTrue(quality['position_eligible'])
        self.assertEqual(quality['orientation_candidate_index'],1)
        self.assertEqual(quality['orientation_status'],'continuity_only')
        self.assertFalse(quality['valid_for_control'])
        display=display_pose(raw,quality)
        self.assertEqual(display['rotation_vector_rad'],[.01,0,0])
        self.assertIn('orientation_from_history_still_ambiguous',display['warnings'])
        self.assertEqual(raw['rotation_vector_rad'],[1.2,0,0])

    def test_position_jump_is_rejected_and_reacquisition_requires_new_frames(self):
        tracker=PoseQuality();self.warm(tracker)
        quality=tracker.update(pose(translation=(.8,0,1)),1.15,50)
        self.assertFalse(quality['position_eligible'])
        self.assertIn('position_jump',quality['reasons'])
        self.assertIsNone(display_pose(pose(),quality)['translation_m'])
        self.assertFalse(tracker.update(pose(translation=(.8,0,1)),1.20,50)['position_eligible'])
        self.assertFalse(tracker.update(pose(translation=(.8,0,1)),1.25,50)['position_eligible'])
        self.assertTrue(tracker.update(pose(translation=(.8,0,1)),1.30,50)['position_eligible'])

    def test_tracking_loss_resets_position_and_orientation_history(self):
        tracker=PoseQuality();self.warm(tracker)
        quality=tracker.update({'status':'missing_marker','translation_m':None,'warnings':[]},1.15,50)
        self.assertFalse(quality['position_eligible'])
        self.assertIsNone(tracker.last_orientation)
        self.assertEqual(tracker.update(pose(),1.20,50)['position_status'],'warming_up')

    def test_old_host_frame_unknown_age_and_bad_timestamps_do_not_pass(self):
        for age in (250,-1,float('nan')):
            tracker=PoseQuality();self.warm(tracker)
            quality=tracker.update(pose(),1.15,age)
            self.assertFalse(quality['position_eligible'])
            self.assertFalse(quality['sensor_frame_age_known'])
        tracker=PoseQuality();self.warm(tracker)
        self.assertFalse(tracker.update(pose(),1.10,50)['position_eligible'])

    def test_long_gap_restarts_warmup(self):
        tracker=PoseQuality();self.warm(tracker)
        self.assertEqual(tracker.update(pose(),2.,50)['position_status'],'warming_up')

    def test_orientation_jump_does_not_reject_current_position(self):
        tracker=PoseQuality();self.warm(tracker)
        quality=tracker.update(pose(rotation=(1.5,0,0)),1.15,50)
        self.assertTrue(quality['position_eligible'])
        self.assertFalse(quality['orientation_eligible'])
        self.assertEqual(quality['orientation_status'],'orientation_jump')

    def test_disagreeing_candidate_positions_and_bad_geometry_rejected(self):
        raw=pose(ambiguous=True)
        raw['candidates'].append(candidate(translation=(.1,0,1)))
        tracker=PoseQuality()
        self.assertIn('candidate_positions_disagree',tracker.update(raw,1.,50)['reasons'])
        for warning in ('marker_too_small','large_reprojection_error'):
            raw=pose();raw['warnings']=[warning]
            self.assertFalse(self.warm(PoseQuality(),raw)['position_eligible'])


if __name__=='__main__':
    unittest.main()
