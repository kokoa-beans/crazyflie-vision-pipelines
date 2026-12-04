from __future__ import annotations

import argparse
import hashlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from webcam_bench.core import Tracker, marker_image
from webcam_bench.pose import (PoseEstimator, board_points, calibration_target,
                               fit_calibration, replay_pose, render_pose_view,
                               session_samples, write_json)
from webcam_bench.preview_snapshot import PREVIEW_FILENAME, write_preview_snapshot
from webcam_bench.usb import stream_usb


class PoseTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.path = self.root/'calibration.json'
        self.matrix = np.asarray([[1100., 0, 960], [0, 1080, 540], [0, 0, 1]])
        self.distortion = np.asarray([-.08, .01, .001, -.001, 0])
        self.profile = {'schema_version':'camera-calibration.v1', 'usable_for_preview':True,
                        'image_size':[1920,1080], 'camera_matrix':self.matrix.tolist(),
                        'distortion_coefficients':self.distortion.tolist(),
                        'camera_settings_label':'SYNTHETIC TEST ONLY'}
        write_json(self.path, self.profile)
        self.estimator = PoseEstimator(self.path, 80)

    def observation(self, translation=(.12, -.07, .8), rotation=(2.7, .3, -.15)):
        corners = cv2.projectPoints(self.estimator.objects, np.asarray(rotation),
                                   np.asarray(translation), self.matrix, self.distortion)[0].reshape(4,2)
        edges = np.linalg.norm(np.roll(corners, -1, axis=0)-corners, axis=1)
        return {'target_count':1, 'corners_px':corners.tolist(), 'min_edge_px':float(edges.min())}

    def test_known_metric_translation_and_orientation_with_distortion(self):
        observation = self.observation()
        pose = self.estimator.estimate(observation, (1920,1080))
        np.testing.assert_allclose(pose['translation_m'], [.12,-.07,.8], atol=1e-7)
        np.testing.assert_allclose(cv2.Rodrigues(np.asarray(pose['rotation_vector_rad']))[0],
                                   cv2.Rodrigues(np.asarray([2.7,.3,-.15]))[0], atol=1e-6)
        self.assertAlmostEqual(pose['depth_m'],.8)
        self.assertGreater(pose['range_m'],pose['depth_m'])
        self.assertFalse(pose['valid_for_control'])

    def test_marker_size_controls_metric_scale(self):
        pose = PoseEstimator(self.path,160).estimate(self.observation(),(1920,1080))
        np.testing.assert_allclose(pose['translation_m'],[.24,-.14,1.6],atol=1e-7)

    def test_missing_or_duplicate_marker_does_not_reuse_previous_pose(self):
        self.estimator.estimate(self.observation(),(1920,1080))
        for count in (0,2):
            pose=self.estimator.estimate({'target_count':count},(1920,1080))
            self.assertIsNone(pose['translation_m'])
            self.assertFalse(pose['valid_for_control'])

    def test_wrong_dimensions_and_bad_profile_rejected(self):
        with self.assertRaisesRegex(ValueError,'dimensions'):
            self.estimator.estimate(self.observation(),(1080,1920))
        self.profile['camera_matrix'][0][0]=-1
        write_json(self.path,self.profile)
        with self.assertRaises(ValueError):
            PoseEstimator(self.path,80)

    def test_small_marker_flagged_without_claiming_no_pose(self):
        observation=self.observation(translation=(.1,.1,4.))
        pose=self.estimator.estimate(observation,(1920,1080))
        self.assertIn('marker_too_small',pose['warnings'])
        self.assertFalse(pose['passes_geometric_screen'])
        self.assertIsNotNone(pose['translation_m'])

    def test_close_planar_solutions_are_reported_ambiguous(self):
        rotation=np.asarray([2.7,.3,-.15]); translation=np.asarray([.12,-.07,.8])
        solutions=(2,[rotation,rotation],[translation,translation],None)
        with patch('webcam_bench.pose.cv2.solvePnPGeneric',return_value=solutions):
            pose=self.estimator.estimate(self.observation(),(1920,1080))
        self.assertTrue(pose['orientation_ambiguous'])
        self.assertFalse(pose['passes_geometric_screen'])

    def test_nonphysical_solutions_rejected(self):
        solutions=(1,[np.zeros(3)],[np.asarray([0.,0.,-1.])],None)
        with patch('webcam_bench.pose.cv2.solvePnPGeneric',return_value=solutions):
            pose=self.estimator.estimate(self.observation(),(1920,1080))
        self.assertEqual(pose['status'],'no_physical_pose')

    def test_visualization_handles_estimate_and_tracking_loss(self):
        for observation in (self.observation(),{'target_count':0}):
            pose=self.estimator.estimate(observation,(1920,1080))
            image=render_pose_view(pose)
            self.assertEqual(image.shape,(600,960,3))
            self.assertGreater(np.ptp(image),0)


class CalibrationTests(unittest.TestCase):
    def varied_views(self):
        matrix=np.asarray([[900.,0,640],[0,920,360],[0,0,1]])
        objects=board_points()
        corners=[]
        for i in range(25):
            rotation=np.asarray([.4*np.sin(i*1.3),.5*np.cos(i*.7),.1*np.sin(i*.4)])
            translation=np.asarray([-4+3*np.sin(i*.9),-2.5+2*np.cos(i*1.7),18+3*np.sin(i*.3)])
            points=cv2.projectPoints(objects,rotation,translation,matrix,np.zeros(5))[0]
            corners.append(points.astype(np.float32))
        return matrix,corners

    def test_known_camera_recovered_from_varied_views_with_held_out_checks(self):
        matrix,corners=self.varied_views()
        result=fit_calibration(corners,(1280,720))
        self.assertTrue(result['usable_for_preview'],result['rejection_reasons'])
        self.assertEqual(result['held_out_views'],5)
        np.testing.assert_allclose(result['camera_matrix'],matrix,atol=.02)
        self.assertFalse(result['metric_accuracy_validated'])
        self.assertFalse(result['flight_ready'])

    def test_training_outliers_removed_without_changing_held_out_split(self):
        matrix,corners=self.varied_views()
        rng=np.random.default_rng(17)
        for index in (2,6):
            corners[index]+=rng.normal(0,6,corners[index].shape).astype(np.float32)
        result=fit_calibration(corners,(1280,720))
        self.assertTrue(result['usable_for_preview'],result['rejection_reasons'])
        self.assertEqual(result['held_out_view_indices'],[4,9,14,19,24])
        self.assertTrue({2,6}.issubset(result['excluded_training_view_indices']))
        np.testing.assert_allclose(result['camera_matrix'],matrix,atol=.02)

    def test_bad_held_out_view_is_not_removed_to_pass_screening(self):
        _,corners=self.varied_views()
        rng=np.random.default_rng(17)
        corners[4]+=rng.normal(0,6,corners[4].shape).astype(np.float32)
        result=fit_calibration(corners,(1280,720))
        self.assertFalse(result['usable_for_preview'])
        self.assertIn(4,result['held_out_view_indices'])
        self.assertNotIn(4,result['excluded_training_view_indices'])
        self.assertGreater(max(result['held_out_errors_px']),2)

    def test_insufficient_views_rejected(self):
        with self.assertRaisesRegex(ValueError,'15 distinct'):
            fit_calibration([],(1920,1080))

    def test_front_parallel_views_do_not_pass_as_diverse_calibration(self):
        matrix=np.asarray([[900.,0,640],[0,920,360],[0,0,1]])
        corners=[]
        for i in range(20):
            points=cv2.projectPoints(board_points(),np.zeros(3),
                np.asarray([-4+2*np.sin(i),-2+np.cos(i),18+np.sin(i*.3)]),matrix,np.zeros(5))[0]
            corners.append(points.astype(np.float32))
        result=fit_calibration(corners,(1280,720))
        self.assertFalse(result['usable_for_preview'])

    def test_target_has_expected_inner_corners_and_cannot_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            output=Path(temp)/'target'
            with patch('builtins.print'):
                calibration_target(output)
            gray=cv2.imread(str(output/'checkerboard-9x6.png'),cv2.IMREAD_GRAYSCALE)
            ok,corners=cv2.findChessboardCorners(gray,(9,6))
            self.assertTrue(ok)
            self.assertEqual(len(corners),54)
            with self.assertRaises(FileExistsError):
                calibration_target(output)

    def test_saved_sample_integrity_is_required(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            write_json(root/'summary.json',{'schema_version':'iphone-usb-stream.v1','status':'completed','frames':1})
            (root/'frame.jpg').write_bytes(b'changed')
            (root/'frames.jsonl').write_text(json.dumps({'saved_frame':'frame.jpg','jpeg_sha256':'wrong'})+'\n')
            with self.assertRaisesRegex(ValueError,'checksum'):
                list(session_samples(root))
            (root/'frames.jsonl').write_text(json.dumps({'saved_frame':'../outside.jpg'})+'\n')
            with self.assertRaisesRegex(ValueError,'escapes'):
                list(session_samples(root))

    def test_offline_replay_on_real_jpeg_and_marker_detector(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);session=root/'session';session.mkdir()
            image=np.full((720,1280,3),255,np.uint8)
            image[260:460,540:740]=cv2.cvtColor(marker_image(side=160,margin=20),cv2.COLOR_GRAY2BGR)
            ok,jpeg=cv2.imencode('.jpg',image);self.assertTrue(ok)
            raw=jpeg.tobytes();(session/'frame.jpg').write_bytes(raw)
            write_json(session/'summary.json',{'schema_version':'iphone-usb-stream.v1','status':'completed','frames':1})
            row={'index':0,'saved_frame':'frame.jpg','jpeg_sha256':hashlib.sha256(raw).hexdigest(),
                 'dimensions':[1280,720],'stream_elapsed_s':0.,'host_payload_received_s':100.}
            (session/'frames.jsonl').write_text(json.dumps(row)+'\n')
            calibration=root/'calibration.json'
            write_json(calibration,{'schema_version':'camera-calibration.v1','usable_for_preview':True,
                                    'image_size':[1280,720],'camera_matrix':[[900,0,640],[0,900,360],[0,0,1]],
                                    'distortion_coefficients':[0,0,0,0,0]})
            args=argparse.Namespace(calibration=calibration,session=session,output=root/'poses',marker_mm=80,
                                    pose_min_edge_px=30,pose_max_error_px=2,stationary=False,reference_depth_m=None,
                                    save_views=True)
            with patch('builtins.print'):
                self.assertEqual(replay_pose(args),0)
            result=json.loads((args.output/'poses.jsonl').read_text())
            self.assertIsNotNone(result['pose']['translation_m'])
            self.assertFalse(result['pose']['valid_for_control'])
            report=json.loads((args.output/'summary.json').read_text())
            self.assertNotIn('stationary_std_xyz_m',report)
            self.assertTrue((args.output/'views/frame-00000000-3d.png').is_file())

            body=(b'--test\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(raw)).encode()
                  +b'\r\n\r\n'+raw+b'\r\n')*20
            response=io.BytesIO(body);response.status=200
            response.getheader=lambda unused:'multipart/x-mixed-replace;boundary=test'
            from unittest.mock import Mock
            connection=Mock();connection.getresponse.return_value=response
            options=argparse.Namespace(calibration=calibration,output=root/'usb',marker_mm=80,
                pose_min_edge_px=30,pose_max_error_px=2,track_marker=True,rotate=0,preview=False,
                host='172.20.10.1',port=4747,width=1280,height=720,seconds=1.,
                save_frame_every=0,save_first_frame=False,receive_mode='sequential',
                bench_preview=True,underside_angles=True)
            tick=[100.]
            def clock():
                tick[0]+=.03
                return tick[0]
            with patch('webcam_bench.usb.usb_route',return_value={'source_address':'172.20.10.4'}), \
                    patch('webcam_bench.usb.http.client.HTTPConnection',return_value=connection), \
                    patch('webcam_bench.preview_snapshot.write_preview_snapshot',wraps=write_preview_snapshot) as preview, \
                    patch('webcam_bench.usb.time.monotonic',side_effect=clock),patch('builtins.print'):
                self.assertEqual(stream_usb(options),0)
            usb_rows=[json.loads(line) for line in (options.output/'frames.jsonl').read_text().splitlines()]
            self.assertTrue(usb_rows)
            self.assertIsNotNone(usb_rows[0]['pose']['translation_m'])
            self.assertFalse(usb_rows[0]['pose']['valid_for_control'])
            displayed = [call.args[2] for call in preview.call_args_list]
            self.assertTrue(any(row['pose_quality']['position_eligible'] for row in displayed))
            self.assertTrue(all(row in usb_rows for row in displayed))
            self.assertLess(len(displayed), len(usb_rows))
            self.assertFalse((options.output / PREVIEW_FILENAME).exists())


if __name__=='__main__':
    unittest.main()
