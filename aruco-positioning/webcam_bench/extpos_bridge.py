"""Diagnostic external-position adapter; no radio or aircraft imports.

Transforms accepted marker-center positions into a user-defined Z-up frame.
Unknown sensor age and marker/body offset keep flight eligibility false.
"""
import math


def vector(values):
    if not isinstance(values,(list,tuple)) or len(values)!=3 or not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in values):
        raise ValueError('expected three finite coordinates')
    return list(values)


class ExtposBridge:
    def __init__(self,config,max_host_age_ms=200,max_gap_s=.25):
        self.origin=vector(config['origin_marker_camera_m'])
        self.rotation=[vector(row) for row in config['camera_to_world_rotation']]
        if len(self.rotation)!=3:raise ValueError('rotation must be 3x3')
        for i in range(3):
            for j in range(3):
                dot=sum(a*b for a,b in zip(self.rotation[i],self.rotation[j]))
                if abs(dot-(1 if i==j else 0))>1e-6:raise ValueError('rotation must be orthonormal')
        r=self.rotation
        det=r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])-r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])+r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0])
        if abs(det-1)>1e-6:raise ValueError('rotation must be right-handed')
        if config.get('alignment_confirmed') is not True:raise ValueError('camera/world alignment must be explicitly confirmed; do not guess axes')
        if not isinstance(config.get('alignment_notes'),str) or not config['alignment_notes'].strip():raise ValueError('alignment provenance notes required')
        self.limits=vector(config['max_abs_world_position_m'])
        if any(v<=0 for v in self.limits):raise ValueError('positive diagnostic bounds required')
        if not all(math.isfinite(v) and v>0 for v in (max_host_age_ms,max_gap_s)):raise ValueError('positive freshness/gap limits required')
        self.max_host_age_ms=max_host_age_ms;self.max_gap_s=max_gap_s;self.last_index=None;self.last_received=None

    def update(self,row,now_s):
        result=dict(status='blocked',reason=None,world_marker_m=None,bench_eligible=False,flight_send_allowed=False,
                    valid_for_control=False,sensor_age_known=False,body_offset_applied=False,
                    scope='propulsion-disabled estimator diagnostic only; marker-center relative coordinates')
        received=row.get('host_payload_received_s')
        if not isinstance(received,(int,float)) or not math.isfinite(received) or not math.isfinite(now_s):
            result['reason']='invalid_time';return result
        age=(now_s-received)*1000;result['host_age_ms']=age
        if age<0 or age>self.max_host_age_ms:result['reason']='host_age';return result
        index=row.get('capture_index')
        if not isinstance(index,int) or index<0:result['reason']='invalid_capture_index';return result
        if self.last_index is not None and (index<=self.last_index or received<=self.last_received):
            result['reason']='old_or_duplicate_frame';return result
        previous=self.last_received;self.last_received=received;self.last_index=index
        quality=row.get('pose_quality') or {}
        if quality.get('position_eligible') is not True:result['reason']='XYZ_rejected';return result
        try:p=vector(quality.get('translation_m'))
        except ValueError:result['reason']='invalid_XYZ';return result
        if previous is not None and received-previous>self.max_gap_s:result['reason']='receipt_gap';return result
        delta=[v-o for v,o in zip(p,self.origin)]
        world=[sum(a*b for a,b in zip(axis,delta)) for axis in self.rotation]
        if not all(math.isfinite(v) and abs(v)<=limit for v,limit in zip(world,self.limits)):
            result['reason']='outside_diagnostic_bounds';return result
        result.update(status='diagnostic_position',reason='accepted_marker_center_only',world_marker_m=world,bench_eligible=True)
        return result


def deliver_diagnostic(result,send_extpos):
    """Injected sink is fake in offline tests; live use requires separate bench opt-in."""
    if result['status']!='diagnostic_position' or result.get('bench_eligible') is not True:return False
    send_extpos(*result['world_marker_m'])
    return True
