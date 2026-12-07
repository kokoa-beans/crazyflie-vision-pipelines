"""Geometry/identity tests of the offline candidate; no camera fixtures."""
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from webcam_bench.core import Tracker, marker_image
from webcam_bench.corner_probe import CloseRangeTracker, FastTracker, ScaleAwareTracker
from webcam_bench.usb import marker_tracker


def scene(side=80, marker_id=1):
    image=np.full((240,320),255,np.uint8)
    image[80:80+side,100:100+side]=marker_image(marker_id,side,0)
    return image


class CornerProbeTests(unittest.TestCase):
    def test_fast_detector_restores_native_coordinates_before_refinement(self):
        image = scene(80)
        expected = Tracker().observe(image)
        tracker = FastTracker()
        with patch.object(Tracker, 'detect', autospec=True, side_effect=Tracker.detect) as detector:
            actual = tracker.observe(image)
        self.assertTrue(actual['detected'])
        self.assertEqual([call.args[1].shape for call in detector.call_args_list], [(120, 160)])
        np.testing.assert_allclose(actual['corners_px'], expected['corners_px'], atol=.1)

    def test_fast_detector_falls_back_for_a_small_marker_or_multiple_targets(self):
        small = scene(24)
        duplicate = scene(80)
        duplicate[80:160, 225:305] = marker_image(1, 80, 0)
        for mode in ('fast', 'fast-two-windows'):
            tracker = marker_tracker(mode)
            for image, count in [(small, 1), (duplicate, 2)]:
                with self.subTest(mode=mode, count=count), patch.object(
                        Tracker, 'detect', autospec=True, side_effect=Tracker.detect) as detector:
                    self.assertEqual(tracker.observe(image)['target_count'], count)
                    self.assertEqual([call.args[1].shape for call in detector.call_args_list],
                                     [(120, 160), (240, 320)])

    def test_close_mode_preserves_existing_detections(self):
        tracker = marker_tracker('fast-close')
        with patch.object(tracker.quarter, 'detect') as fallback:
            for image in (scene(24), scene(80)):
                self.assertEqual(tracker.observe(image), FastTracker().observe(image))
            duplicate = scene(80)
            duplicate[80:160, 225:305] = marker_image(1, 80, 0)
            self.assertEqual(tracker.observe(duplicate)['target_count'], 2)
        fallback.assert_not_called()

    def test_close_mode_recovers_only_large_unique_markers_after_a_miss(self):
        tracker = CloseRangeTracker()
        self.assertEqual(tracker.quarter.parameters.adaptiveThreshWinSizeMax, 63)
        for edge, finds_target in ((120, False), (240, True)):
            image = np.full((480, 640), 255, np.uint8)
            image[100:100+edge, 120:120+edge] = marker_image(1, edge, 0)
            with self.subTest(edge=edge), patch.object(FastTracker, 'detect', return_value=([], None, [])):
                observation = tracker.observe(image)
            self.assertEqual(observation['detected'], finds_target)
            if finds_target:
                expected = Tracker().observe(image)
                np.testing.assert_allclose(observation['corners_px'], expected['corners_px'], atol=.1)

    def test_close_mode_does_not_recover_blank_or_wrong_id(self):
        tracker = CloseRangeTracker()
        image = np.full((480, 640), 255, np.uint8)
        self.assertFalse(tracker.observe(image)['detected'])
        image[100:340, 120:360] = marker_image(2, 240, 0)
        self.assertFalse(tracker.observe(image)['detected'])

    def test_legacy_default_unchanged_and_candidate_has_separate_parameters(self):
        legacy=Tracker(); candidate=ScaleAwareTracker()
        self.assertEqual(legacy.parameters.cornerRefinementMethod,cv2.aruco.CORNER_REFINE_SUBPIX)
        self.assertEqual(legacy.parameters.cornerRefinementWinSize,5)
        self.assertEqual(candidate.parameters.cornerRefinementMethod,cv2.aruco.CORNER_REFINE_NONE)

    def test_large_marker_preserves_legacy_refined_corners(self):
        image=scene(80)
        old=Tracker().observe(image); new=ScaleAwareTracker().observe(image)
        self.assertTrue(new['detected'])
        np.testing.assert_allclose(new['corners_px'],old['corners_px'],atol=1e-4)

    def test_small_corner_radius_and_known_raster_boundary(self):
        image=scene(18)
        result=ScaleAwareTracker().observe(image)
        self.assertTrue(result['detected'])
        self.assertEqual(result['corner_refinement'][0]['radius_px'],2)
        # Physical black square boundary lies half a pixel beyond edge pixel centers.
        truth=np.array([[99.5,79.5],[117.5,79.5],[117.5,97.5],[99.5,97.5]])
        self.assertLess(np.max(np.linalg.norm(np.array(result['corners_px'])-truth,axis=1)),1)

    def test_blank_wrong_id_duplicates_and_occlusion_never_become_unique_target(self):
        images=[np.full((240,320),255,np.uint8),scene(marker_id=2)]
        duplicate=scene(40);duplicate[80:120,200:240]=marker_image(1,40,0);images.append(duplicate)
        occluded=scene();occluded[80:160,100:140]=255;images.append(occluded)
        for image in images:
            with self.subTest():
                result=ScaleAwareTracker().observe(image)
                self.assertFalse(result['detected'])
                self.assertIsNone(result['corners_px'])

    def test_bad_refinement_falls_back_to_original_geometry(self):
        raw=np.array([[30,30],[48,30],[48,48],[30,48]],np.float32)
        with patch('webcam_bench.corner_probe.cv2.cornerSubPix',return_value=(raw+20).reshape(4,1,2)):
            refined,meta=ScaleAwareTracker.refine(scene(),raw)
        np.testing.assert_array_equal(refined,raw)
        self.assertEqual(meta['fallback_reason'],'refinement_geometry_or_displacement')

    def test_border_and_nonfinite_input_dont_enter_subpixel_refiner(self):
        for raw in [np.array([[0,0],[18,0],[18,18],[0,18]],np.float32), np.full((4,2),np.nan,np.float32)]:
            with patch('webcam_bench.corner_probe.cv2.cornerSubPix') as refiner:
                _,meta=ScaleAwareTracker.refine(scene(),raw)
            refiner.assert_not_called()
            self.assertEqual(meta['fallback_reason'],'invalid_or_border_corners')


if __name__=='__main__':
    unittest.main()
