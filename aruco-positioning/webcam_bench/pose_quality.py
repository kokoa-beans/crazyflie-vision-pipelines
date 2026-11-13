"""Diagnostic temporal screens; no sensor-age validation or aircraft eligibility."""
from __future__ import annotations

import math
import cv2
import numpy as np


def rotation_distance_deg(a, b):
    ra, rb = cv2.Rodrigues(np.asarray(a))[0], cv2.Rodrigues(np.asarray(b))[0]
    return math.degrees(math.acos(float(np.clip((np.trace(ra.T@rb)-1)/2, -1, 1))))


def position_geometry(pose):
    """Do not conflate planar rotation ambiguity with translation agreement."""
    reasons = [w for w in pose.get("warnings", []) if w != "planar_pose_ambiguity"]
    if pose.get("translation_m") is None:
        return False, [pose.get("status", "missing_marker")], None
    candidates = pose.get("candidates", [])
    separation = None
    if len(candidates) > 1:
        separation = float(np.linalg.norm(np.asarray(candidates[0]["translation_m"])-candidates[1]["translation_m"]))
        if separation > .02:
            reasons.append("candidate_positions_disagree")
    return not reasons, reasons, separation


class PoseQuality:
    def __init__(self, max_host_age_ms=200, max_gap_s=.25, max_speed_m_s=2,
                 max_angular_speed_deg_s=180, warmup_frames=3):
        if any(not math.isfinite(v) or v <= 0 for v in
               (max_host_age_ms, max_gap_s, max_speed_m_s, max_angular_speed_deg_s, warmup_frames)):
            raise ValueError("pose diagnostic limits must be finite and positive")
        self.max_host_age_ms, self.max_gap_s = max_host_age_ms, max_gap_s
        self.max_speed_m_s, self.max_angular_speed_deg_s = max_speed_m_s, max_angular_speed_deg_s
        self.warmup_frames = warmup_frames
        self.reset()

    def reset(self):
        self.last_t = self.last_position = self.last_orientation = self.orientation_t = None
        self.count = 0

    def metadata(self):
        return {"scope": "diagnostic host-residence and temporal screens; not a flight gate",
                "max_host_age_ms": self.max_host_age_ms, "max_gap_s": self.max_gap_s,
                "max_speed_m_s": self.max_speed_m_s, "position_jump_slack_m": .03,
                "max_angular_speed_deg_s": self.max_angular_speed_deg_s,
                "orientation_jump_slack_deg": 10, "warmup_frames": self.warmup_frames,
                "candidate_position_disagreement_limit_m": .02,
                "sensor_frame_age_known": False, "valid_for_control": False}

    def update(self, pose, received_s, host_age_ms):
        result = {"position_eligible": False, "orientation_eligible": False,
                  "position_status": "rejected", "orientation_status": "unavailable",
                  "translation_m": None, "orientation_candidate": None,
                  "reasons": [], "sensor_frame_age_known": False, "valid_for_control": False,
                  "host_residence_ms": host_age_ms}
        geometry_ok, reasons, separation = position_geometry(pose)
        result["candidate_position_separation_m"] = separation
        if not math.isfinite(host_age_ms) or host_age_ms < 0 or host_age_ms > self.max_host_age_ms:
            reasons.append("host_residence_too_old_or_invalid")
        if not math.isfinite(received_s):
            reasons.append("invalid_receipt_time")
        if not geometry_ok or reasons:
            result["reasons"] = reasons
            self.reset()
            return result
        t = np.asarray(pose["translation_m"], dtype=float)
        if t.shape != (3,) or not np.isfinite(t).all():
            result["reasons"] = ["invalid_translation"]
            self.reset()
            return result
        if self.last_t is not None:
            dt = received_s-self.last_t
            if dt <= 0:
                result["reasons"] = ["nonincreasing_receipt_time"]
                self.reset()
                return result
            if dt > self.max_gap_s:
                self.reset()
            else:
                step = float(np.linalg.norm(t-self.last_position))
                result.update(position_step_m=step, position_step_limit_m=.03+self.max_speed_m_s*dt)
                if step > .03+self.max_speed_m_s*dt:
                    result["reasons"] = ["position_jump"]
                    self.reset()
                    return result
        self.last_t, self.last_position = received_s, t.copy()
        self.count += 1
        if self.count < self.warmup_frames:
            result.update(position_status="warming_up", reasons=["position_reacquiring"])
            return result
        result.update(position_eligible=True, position_status="tracking", translation_m=t.tolist())
        candidates = pose.get("candidates", [])
        if not candidates:
            result["orientation_status"] = "unavailable"
            return result
        if not pose.get("orientation_ambiguous", False):
            selected, status, index = candidates[0], "unambiguous_image", 0
        elif self.last_orientation is not None and received_s-self.orientation_t <= self.max_gap_s:
            plausible = [(i, c) for i, c in enumerate(candidates)
                         if c["reprojection_rms_px"]-candidates[0]["reprojection_rms_px"] < .25]
            index, selected = min(plausible, key=lambda pair: rotation_distance_deg(
                self.last_orientation, pair[1]["rotation_vector_rad"]))
            status = "continuity_only"
        else:
            result["orientation_status"] = "ambiguous_no_anchor"
            return result
        if self.last_orientation is not None:
            dt = received_s-self.orientation_t
            angle = rotation_distance_deg(self.last_orientation, selected["rotation_vector_rad"])
            result["orientation_step_deg"] = angle
            if dt <= 0 or angle > 10+self.max_angular_speed_deg_s*dt:
                result["orientation_status"] = "orientation_jump"
                self.last_orientation = self.orientation_t = None
                return result
        self.last_orientation = np.asarray(selected["rotation_vector_rad"]).copy()
        self.orientation_t = received_s
        result.update(orientation_eligible=True, orientation_status=status,
                      orientation_candidate_index=index, orientation_candidate=selected)
        return result


def display_pose(raw, quality):
    """Show current eligible XYZ; never hold an old pose through rejection/loss."""
    result = dict(raw)
    result["warnings"] = list(raw.get("warnings", []))+quality["reasons"]
    if not quality["position_eligible"]:
        result.update(status=quality["position_status"], translation_m=None, rotation_vector_rad=None)
        return result
    result["translation_m"] = quality["translation_m"]
    selected = quality["orientation_candidate"]
    result["rotation_vector_rad"] = selected["rotation_vector_rad"] if selected else None
    if selected:
        result["orientation_axis_translation_m"] = selected["translation_m"]
    result["orientation_quality_status"] = quality["orientation_status"]
    if quality["orientation_status"] == "continuity_only":
        result["warnings"].append("orientation_from_history_still_ambiguous")
    return result
