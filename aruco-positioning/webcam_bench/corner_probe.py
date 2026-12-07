"""Experimental scale-aware refinement for offline or explicit diagnostic use.

The default live Tracker remains unchanged. A 4x4 marker has six cells
including its border. Limit the subpixel search radius to half the estimated
shortest cell, clamped to 2..5 pixels. The two-pixel minimum supplies enough
gradient support for subpixel fitting. Small windows do not add image detail.
"""
import math

import cv2
import numpy as np

from .core import Tracker


class ScaleAwareTracker(Tracker):
    def __init__(self, marker_id=1):
        super().__init__(marker_id)
        self.parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
        # ArucoDetector may copy parameters at construction on newer OpenCV.
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary, self.parameters)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)

    @staticmethod
    def refine(gray, points):
        raw = np.asarray(points, dtype=np.float32).reshape(4, 2)
        edge = float(np.linalg.norm(raw-np.roll(raw, 1, axis=0), axis=1).min())
        radius = max(2, min(5, math.floor(edge/12))) if math.isfinite(edge) else 2
        metadata = {'mode':'scale_aware_half_cell_min2', 'radius_px':radius,
                    'initial_short_edge_px':edge, 'fallback_reason':None}
        height, width = gray.shape
        if (not np.isfinite(raw).all() or edge < 1 or
                np.any(raw < radius) or np.any(raw[:,0] >= width-radius) or
                np.any(raw[:,1] >= height-radius)):
            metadata['fallback_reason'] = 'invalid_or_border_corners'
            return raw, metadata
        refined = cv2.cornerSubPix(gray, raw.reshape(4,1,2).copy(),
                                  (radius,radius), (-1,-1),
                                  (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER,30,.1)).reshape(4,2)
        shifts = np.linalg.norm(refined-raw,axis=1)
        metadata['max_shift_px'] = float(shifts.max())
        if (not np.isfinite(refined).all() or not cv2.isContourConvex(refined) or
                cv2.contourArea(refined,oriented=True)*cv2.contourArea(raw,oriented=True) <= 0 or
                shifts.max() > radius):
            metadata['fallback_reason'] = 'refinement_geometry_or_displacement'
            return raw, metadata
        return refined, metadata

    def observe(self, frame):
        result = super().observe(frame)
        gray = frame if frame.ndim==2 else cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        details = []
        for detection in result['all_detections']:
            points, metadata = self.refine(gray, detection['corners_px'])
            detection['corners_px'] = points.astype(float).tolist()
            details.append(metadata)
        result['corner_refinement'] = details
        if result['detected']:
            target = next(d for d in result['all_detections'] if d['id']==self.marker_id)
            points = np.asarray(target['corners_px'])
            edges = np.linalg.norm(points-np.roll(points,1,axis=0),axis=1)
            result.update(corners_px=points.tolist(),center_px=points.mean(axis=0).tolist(),
                          min_edge_px=float(edges.min()),mean_edge_px=float(edges.mean()))
        return result


class FastTracker(Tracker):
    """Find well-resolved tags at half resolution and refine on the native JPEG."""

    # A 4x4 marker plus its border is six cells wide. Require about three
    # pixels per cell in the smaller image before using the fast result.
    min_half_edge_px = 20

    def __init__(self, marker_id=1, *, two_windows=False):
        # The full-size fallback searches the larger native threshold windows.
        super().__init__(marker_id, adaptive_window_min=13)
        self.half = Tracker(marker_id, refinement=cv2.aruco.CORNER_REFINE_NONE,
                            adaptive_window_min=13 if two_windows else None,
                            adaptive_window_max=23 if two_windows else None)

    def detect(self, gray):
        detection = self.detect_downscaled(gray, self.half, 2, self.min_half_edge_px)
        if detection is None:
            return super().detect(gray)
        return detection

    def detect_downscaled(self, gray, tracker, divisor, min_edge_px):
        height, width = gray.shape
        if min(height, width) < divisor:
            return None
        small = cv2.resize(gray, (width // divisor, height // divisor), interpolation=cv2.INTER_AREA)
        corners, ids, rejected = tracker.detect(small)
        targets = np.flatnonzero(ids == self.marker_id) if ids is not None else []
        if len(targets) != 1:
            return None
        target = corners[targets[0]].reshape(4, 2)
        min_edge = np.linalg.norm(target - np.roll(target, 1, axis=0), axis=1).min()
        if min_edge < min_edge_px:
            return None

        scale = np.asarray((width / small.shape[1], height / small.shape[0]))
        refined = []
        for points in corners:
            native = (points.reshape(4, 2) + .5) * scale - .5
            result, details = ScaleAwareTracker.refine(gray, native)
            if details['fallback_reason']:
                return None
            refined.append(result.reshape(1, 4, 2))
        return refined, ids, rejected


class CloseRangeTracker(FastTracker):
    """An opt-in diagnostic search for a large tag missed by fast mode."""

    def __init__(self, marker_id=1):
        super().__init__(marker_id)
        self.quarter = Tracker(marker_id, refinement=cv2.aruco.CORNER_REFINE_NONE,
                               adaptive_window_max=63)

    def detect(self, gray):
        original = super().detect(gray)
        ids = original[1]
        if ids is not None and np.any(ids == self.marker_id):
            return original

        # 50 pixels at quarter size is about 200 in the input frame.
        recovered = self.detect_downscaled(gray, self.quarter, 4, 50)
        return original if recovered is None else recovered
