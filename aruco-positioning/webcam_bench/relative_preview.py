"""Pure logged-only position-correction preview. No transport or aircraft API."""
import math


class RelativePreview:
    def __init__(self, gain=.4, max_speed=.1, deadband=.03, max_host_age_ms=200, max_gap_s=.25):
        if any(not math.isfinite(v) or v<=0 for v in (gain,max_speed,deadband,max_host_age_ms,max_gap_s)):
            raise ValueError('preview parameters must be finite and positive')
        self.gain,self.max_speed,self.deadband=gain,max_speed,deadband
        self.max_host_age_ms,self.max_gap_s=max_host_age_ms,max_gap_s
        self.origin=None
        self.last_received=None

    def update(self, quality, received_s, evaluation_s):
        result=dict(status='blocked',reason=None,origin_camera_m=self.origin,
                    relative_camera_m=None,proposed_camera_velocity_m_s=[0.,0.,0.],
                    logged_only=True,send_allowed=False,valid_for_control=False,
                    sensor_age_known=False,coordinate_frame='camera X image-right, Y image-down, Z forward')
        if not all(math.isfinite(t) for t in (received_s,evaluation_s)):
            result['reason']='invalid_timestamp';return result
        previous=self.last_received
        if previous is not None and received_s<=previous:
            result['reason']='nonincreasing_receipt_time';return result
        self.last_received=received_s
        age_ms=(evaluation_s-received_s)*1000
        result['host_age_ms']=age_ms
        if age_ms<0 or age_ms>self.max_host_age_ms:
            result['reason']='invalid_or_stale_host_age';return result
        if not quality.get('position_eligible',False):
            result['reason']='XYZ_not_eligible';return result
        p=quality.get('translation_m')
        if not isinstance(p,(list,tuple)) or len(p)!=3 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in p):
            result['reason']='invalid_XYZ';return result
        if previous is not None and received_s-previous>self.max_gap_s:
            result['reason']='receipt_gap';return result
        if self.origin is None:
            self.origin=list(p)
            result['origin_camera_m']=self.origin
        delta=[v-o for v,o in zip(p,self.origin)]
        distance=math.sqrt(sum(v*v for v in delta))
        result.update(relative_camera_m=delta,distance_from_origin_m=distance)
        if distance<=self.deadband:
            result.update(status='hold',reason='inside_deadband');return result
        scale=min(self.gain,self.max_speed/distance)
        result.update(status='propose_return',reason='return_to_initial_eligible_position',
                      proposed_camera_velocity_m_s=[-v*scale for v in delta])
        return result
