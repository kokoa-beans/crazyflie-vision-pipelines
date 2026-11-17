"""Manual diagnostic frame fitting, not a flight calibration. No hardware APIs."""
import math
import statistics

from .extpos_bridge import vector


def subtract(a, b):
    return [x-y for x, y in zip(vector(a), vector(b))]


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    length = norm(a)
    if not math.isfinite(length) or length < .08:
        raise ValueError('Direction shift is too small (<0.08 model-m); move farther and repeat.')
    return [x/length for x in a]


def stable_center(samples):
    if len(samples) < 12:
        raise ValueError('Need at least 12 consecutive fresh, accepted XYZ samples.')
    points = [vector(sample) for sample in samples]
    center = [statistics.median(axis) for axis in zip(*points)]
    radius = max(norm(subtract(p, center)) for p in points)
    if radius > .03:
        raise ValueError('Marker moved or varied by >0.03 model-m during the stationary sample.')
    return center


def fit_diagnostic_frame(origin, up, forward, left):
    z = unit(subtract(up, origin))
    forward_delta = subtract(forward, origin)
    forward_unit = unit(forward_delta)
    if abs(dot(z, forward_unit)) > .25:
        raise ValueError('UP and FORWARD are not approximately perpendicular; repeat directions.')
    x = unit([v-dot(forward_delta, z)*a for v, a in zip(forward_delta, z)])
    y = [z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0]]
    left_delta = subtract(left, origin)
    if dot(unit(left_delta), y) < math.cos(math.radians(20)):
        raise ValueError('LEFT does not agree with UP/FORWARD (within 20 degrees); repeat directions.')
    rotation = [x, y, z]
    return dict(
        alignment_confirmed=False,
        alignment_notes='Manual hand-movement diagnostic fit; awaiting operator confirmation. Not a flight calibration.',
        origin_marker_camera_m=vector(origin), camera_to_world_rotation=rotation,
        max_abs_world_position_m=[.75, .75, .75],
        diagnostic_direction_checks={
            name: [dot(axis, subtract(point, origin)) for axis in rotation]
            for name, point in [('up', up), ('forward', forward), ('left', left)]
        },
        metric_accuracy_validated=False, body_offset_applied=False, valid_for_control=False,
    )
