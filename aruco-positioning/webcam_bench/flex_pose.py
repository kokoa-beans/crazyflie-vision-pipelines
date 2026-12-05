"""Experimental close-range preview from the decoded tag's printed edges."""

import cv2
import numpy as np
from scipy.optimize import least_squares

from .core import TARGET_ID, marker_image


class FlexPosePreview:
    """Fit a slightly curved tag without promoting its position to control data."""

    def __init__(self, estimator):
        self.estimator = estimator
        # A 4x4 payload plus the black border is 6x6. The white padding
        # supplies the contrast sign of the four outside edges.
        grid = np.pad(marker_image(TARGET_ID, side=6, margin=0) // 255, 1, constant_values=1)
        points, directions, signs, segments, holdout = [], [], [], [], []
        for axis, pattern in enumerate((grid, grid.T)):
            for boundary in range(1, 8):
                for cell in range(1, 7):
                    sign = int(pattern[cell, boundary]) - int(pattern[cell, boundary - 1])
                    if not sign:
                        continue
                    segment = (axis, boundary, cell)
                    for offset in (.18, .34, .50, .66, .82):
                        location = (boundary - 1, cell - 1 + offset)
                        points.append(location if axis == 0 else location[::-1])
                        directions.append((1, 0) if axis == 0 else (0, 1))
                        signs.append(sign)
                        segments.append(segment)
                        holdout.append(offset in (.34, .66))
        self.points = np.asarray(points, dtype=np.float32)
        self.directions = np.asarray(directions)
        self.signs = np.asarray(signs)
        self.segments, self.segment_ids = np.unique(segments, axis=0, return_inverse=True)
        self.holdout = np.asarray(holdout)
        u, v = ((self.points - 3) / 3).T
        v = -v  # Match PoseEstimator's marker frame.
        self.xy = np.column_stack((u, v)) * self.estimator.marker_m / 2
        self.bend_basis = np.column_stack((u * u, u * v, v * v))

    def _observe_edges(self, gray, corners):
        square = np.asarray(((0, 0), (6, 0), (6, 6), (0, 6)), dtype=np.float32)
        transform = cv2.getPerspectiveTransform(square, np.asarray(corners, dtype=np.float32))

        def warp(points):
            native = cv2.perspectiveTransform(points.reshape(-1, 1, 2).astype(np.float32), transform)
            return native.reshape(-1, 2)

        centers = warp(self.points)
        tangents = warp(self.points + .03 * self.directions[:, ::-1]) - centers
        lengths = np.linalg.norm(tangents, axis=1)
        if np.any(lengths < 1e-4):
            return None
        normals = np.column_stack((tangents[:, 1], -tangents[:, 0])) / lengths[:, None]
        positive = warp(self.points + .03 * self.directions) - centers
        normals *= np.sign(np.sum(normals * positive, axis=1))[:, None]

        offsets = np.arange(-17, 18, dtype=np.float32)
        rays = centers[:, None, :] + normals[:, None, :] * offsets[None, :, None]
        map_x, map_y = np.moveaxis(rays.astype(np.float32), -1, 0)
        values = cv2.remap(gray, map_x, map_y, cv2.INTER_LINEAR).astype(np.float32)
        # A four-pixel difference reduces sensitivity to JPEG ringing.
        contrast = self.signs[:, None] * (values[:, 4:] - values[:, :-4])
        peak_at = np.argmax(contrast[:, 1:-1], axis=1) + 1
        i = np.arange(len(peak_at))
        first, peak, last = (contrast[i, peak_at + step] for step in (-1, 0, 1))
        curvature = first - 2 * peak + last
        usable = ((peak > 28) & (curvature < 0) & (peak_at > 2) &
                  (peak_at < contrast.shape[1] - 3) &
                  (map_x.min(axis=1) >= 0) & (map_x.max(axis=1) < gray.shape[1] - 1) &
                  (map_y.min(axis=1) >= 0) & (map_y.max(axis=1) < gray.shape[0] - 1))
        offset = np.divide(.5 * (first - last), curvature, out=np.zeros_like(peak), where=usable)
        observed = centers + normals * (offsets[peak_at + 2] + offset)[:, None]
        return observed, normals, usable

    @staticmethod
    def can_refine(observation, square_pose):
        return (observation['target_count'] == 1 and observation['min_edge_px'] >= 200 and
                square_pose.get('translation_m') is not None and
                'large_reprojection_error' in square_pose['warnings'])

    def estimate(self, gray, observation, square_pose):
        if not self.can_refine(observation, square_pose):
            return None
        result = {'status': 'insufficient_edge_support', 'valid_for_control': False}
        edges = self._observe_edges(gray, observation['corners_px'])
        if edges is None:
            return result
        observed, normals, usable = edges
        train = usable & ~self.holdout
        test = usable & self.holdout
        if np.count_nonzero(train) < 80 or np.count_nonzero(test) < 50:
            return result

        # The tag center has zero displacement. Three bounded coefficients
        # let the edges bend out of that plane with no change to scale.
        rotation = np.asarray(square_pose['rotation_vector_rad'])
        center_cm = np.asarray(square_pose['translation_m']) * 100
        guess = np.r_[rotation, center_cm, 0., 0., 0.]
        limits = np.r_[[.35] * 3, [.5] * 3, [2.] * 3]

        def signed_error(params):
            xyz = np.column_stack((self.xy, (self.bend_basis @ params[6:]) / 1000))
            projected = cv2.projectPoints(xyz, params[:3], params[3:6] / 100,
                                          self.estimator.matrix, self.estimator.distortion)[0]
            return np.sum((projected.reshape(-1, 2) - observed) * normals, axis=1)

        def fit(start, samples):
            return least_squares(lambda p: np.r_[signed_error(p)[samples], .5 * p[6:]],
                                 start, bounds=(guess - limits, guess + limits),
                                 loss='soft_l1', f_scale=1, max_nfev=36)

        initial = fit(guess, train)
        if not initial.success:
            return {**result, 'status': 'fit_did_not_converge'}
        first_error = np.abs(signed_error(initial.x))
        supported_segments = []
        for i in range(len(self.segments)):
            segment_error = first_error[train & (self.segment_ids == i)]
            supported_segments.append(len(segment_error) >= 2 and np.median(segment_error) <= 2)
        segments = self.segments[supported_segments]
        supported = np.asarray(supported_segments)[self.segment_ids]
        held_out = test & supported
        count = len(segments)
        result.update(supported_segments=count, pattern_segments=len(self.segments))
        # Retain broad support in both image directions, across the border
        # and printed pattern. Held-out samples never choose the segments.
        if count * 3 < len(self.segments) * 2 or held_out.sum() < 50:
            return result
        for axis in (0, 1):
            boundaries = segments[segments[:, 0] == axis, 1]
            if not (1 in boundaries and 7 in boundaries and np.any((boundaries > 1) & (boundaries < 7))):
                return result

        refined = fit(initial.x, train & supported)
        if not refined.success:
            return {**result, 'status': 'fit_did_not_converge'}
        errors = np.abs(signed_error(refined.x))
        held_rms = float(np.sqrt(np.mean(errors[held_out] ** 2)))
        held_p95 = float(np.percentile(errors[held_out], 95))
        whole_rms = float(np.sqrt(np.mean(errors[test] ** 2)))
        result.update(held_out_rms_px=held_rms, held_out_p95_px=held_p95,
                      all_held_out_rms_px=whole_rms, held_out_samples=int(held_out.sum()))
        if (held_rms > 1.5 or held_p95 > 2.5 or whole_rms > 3 or
                np.any(refined.active_mask) or refined.x[5] <= 0 or
                np.linalg.norm(refined.x[3:6] - center_cm) > .5):
            return {**result, 'status': 'edge_fit_rejected'}
        return {**result, 'status': 'preview_estimate',
                'translation_m': (refined.x[3:6] / 100).tolist(),
                'bend_coefficients_mm': refined.x[6:].tolist()}
