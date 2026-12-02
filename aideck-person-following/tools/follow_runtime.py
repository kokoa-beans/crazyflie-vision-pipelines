"""Expiring GAP8-derived proposals. No aircraft API or flight eligibility.

Host receipt expiry bounds how long this process retains a proposal. PFV1 has
no exposure timestamp or boot identity: this does NOT bound sensor-to-command
age, prove a fresh scene, or authorize flight.
"""
import math

if __package__:
    from .follow_policy import command_for_detection, decode
else:
    from follow_policy import command_for_detection, decode


class ModelProposalLease:
    def __init__(self, *, ttl_s=.35, speed_cap_m_s=.06, yaw_cap_deg_s=10.):
        for value in (ttl_s, speed_cap_m_s, yaw_cap_deg_s):
            if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError("positive finite proposal settings required")
        if ttl_s > .5:
            raise ValueError("diagnostic proposal TTL must not exceed 0.5 seconds")
        self.ttl_s, self.speed_cap, self.yaw_cap = ttl_s, speed_cap_m_s, yaw_cap_deg_s
        self.frame_id = self.received_s = self.command = self.detection = None
        self.last_now = None
        self.stop_reason = None

    def stop(self, reason):
        if self.stop_reason is None:
            self.stop_reason = str(reason)
        self.command = None

    def _time(self, now_s):
        if (not isinstance(now_s, (int, float)) or isinstance(now_s, bool)
                or not math.isfinite(now_s) or (self.last_now is not None and now_s < self.last_now)):
            self.stop("invalid_or_backward_host_clock")
            return False
        self.last_now = now_s
        return True

    def offer(self, frame_id, tensor, received_s, now_s):
        if not self._time(now_s) or self.stop_reason is not None:
            return False
        if type(frame_id) is not int or not 1 <= frame_id <= 0xffffffff:
            self.stop("invalid_frame_id")
            return False
        if self.frame_id is not None and frame_id <= self.frame_id:
            self.stop("duplicate_or_restarted_frame_id")
            return False
        if (not isinstance(received_s, (int, float)) or isinstance(received_s, bool)
                or not math.isfinite(received_s) or received_s > now_s
                or (self.received_s is not None and received_s <= self.received_s)):
            self.stop("invalid_result_receipt_time")
            return False
        if (not isinstance(tensor, (list, tuple)) or len(tensor) != 14
                or any(type(v) is not int or not -(2**31) <= v < 2**31 for v in tensor)):
            self.stop("invalid_tensor")
            return False
        self.frame_id, self.received_s = frame_id, received_s
        self.detection = decode(tensor)
        self.command = command_for_detection(self.detection)
        return now_s - received_s < self.ttl_s

    def sample(self, now_s):
        valid_time = self._time(now_s)
        age = None if self.received_s is None or not valid_time else now_s - self.received_s
        status = ("stopped" if self.stop_reason is not None else
                  "awaiting_model" if self.command is None else
                  "expired" if age >= self.ttl_s else "model_proposal")
        active = status == "model_proposal"
        command = self.command if active else {"forward_m_s": 0., "yaw_deg_s": 0.,
                                               "reason": self.stop_reason or status}
        return {"status": status, "frame_id": self.frame_id,
                "forward_m_s": max(-self.speed_cap, min(self.speed_cap, command["forward_m_s"])),
                "yaw_deg_s": max(-self.yaw_cap, min(self.yaw_cap, command["yaw_deg_s"])),
                "reason": command["reason"], "detection": self.detection,
                "host_result_age_ms": None if age is None else age * 1000,
                "ttl_s": self.ttl_s, "source": "GAP8_plain_follow",
                "proposed_only": True, "valid_for_control": False,
                "sensor_age_known": False, "motor_commands_sent": 0}
