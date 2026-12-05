"""Check the experimental fit against a rendered tag with known curvature."""

from importlib.util import find_spec
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from webcam_bench.core import marker_image
if find_spec('scipy') is not None:
    from webcam_bench.flex_pose import FlexPosePreview


@unittest.skipUnless(find_spec('scipy') is not None, 'flex preview needs SciPy')
class FlexPoseTests(unittest.TestCase):
    def setUp(self):
        self.camera = SimpleNamespace(marker_m=.04,
                                      matrix=np.array(((1100., 0, 480), (0, 1100., 360), (0, 0, 1))),
                                      distortion=np.zeros(5))
        self.preview = FlexPosePreview(self.camera)
        self.rotation = np.array((np.pi, 0, 0))
        self.translation = np.array((.012, -.003, .078))
        self.guess = {'rotation_vector_rad': self.rotation.tolist(),
                      'translation_m': [.0123, -.0031, .0791],
                      'warnings': ['large_reprojection_error']}

    def render(self, bend):
        tag = marker_image(side=600, margin=0)
        row, col = np.indices((720, 960), dtype=float)
        ray_x, ray_y = (col - 480) / 1100, (row - 360) / 1100
        a, b, c = bend

        def rise(x, y):
            return (a * x * x + b * x * y + c * y * y) / 1000

        depth = np.full(row.shape, self.translation[2])
        # Intersect the pixel rays with the known curved surface.
        for _ in range(12):
            u = (depth * ray_x - self.translation[0]) / .02
            v = -(depth * ray_y - self.translation[1]) / .02
            depth = self.translation[2] - np.clip(rise(u, v), -.006, .006)
        gray = cv2.remap(tag, ((u + 1) * 300 - .5).astype(np.float32),
                         ((1 - v) * 300 - .5).astype(np.float32), cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=255)
        gray = cv2.GaussianBlur(gray, (5, 5), .8)
        outer = np.array(((-1, 1), (1, 1), (1, -1), (-1, -1)))
        square = np.column_stack((outer * .02, rise(*outer.T)))
        projected = cv2.projectPoints(square, self.rotation, self.translation,
                                      self.camera.matrix, self.camera.distortion)[0].reshape(4, 2)
        edge = np.min(np.linalg.norm(projected - np.roll(projected, 1, axis=0), axis=1))
        return gray, {'target_count': 1, 'min_edge_px': edge, 'corners_px': projected}

    def test_fit_recovers_the_known_center_for_opposite_bends(self):
        for bend in ((1.2, -.5, .6), (-1.05, .5, .6)):
            with self.subTest(bend=bend):
                gray, observation = self.render(bend)
                fit = self.preview.estimate(gray, observation, self.guess)
                self.assertEqual(fit['status'], 'preview_estimate')
                self.assertFalse(fit['valid_for_control'])
                self.assertLess(np.linalg.norm(fit['translation_m'] - self.translation), .00025)
                self.assertLess(fit['held_out_rms_px'], .2)

    def test_keeps_the_existing_pose_path_for_small_ambiguous_or_passing_tags(self):
        gray = np.full((720, 960), 255, np.uint8)
        missed = {'target_count': 0, 'min_edge_px': None}
        small = {'target_count': 1, 'min_edge_px': 100}
        large = {'target_count': 1, 'min_edge_px': 500}
        for observation, pose in ((missed, self.guess), (small, self.guess),
                                  (large, dict(self.guess, warnings=[]))):
            self.assertIsNone(self.preview.estimate(gray, observation, pose))

    def test_blank_image_does_not_reuse_seeded_corners_as_evidence(self):
        gray, observation = self.render((1.2, -.5, .6))
        fit = self.preview.estimate(np.full_like(gray, 255), observation, self.guess)
        self.assertEqual(fit['status'], 'insufficient_edge_support')
        self.assertNotIn('translation_m', fit)
