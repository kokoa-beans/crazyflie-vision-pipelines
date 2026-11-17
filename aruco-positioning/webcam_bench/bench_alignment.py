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


def stable_center(samples, diagnostics=None):
    if len(samples) < 12:
        raise ValueError('Need at least 12 consecutive fresh, accepted XYZ samples.')
    points = [vector(sample) for sample in samples]
    center = [statistics.median(axis) for axis in zip(*points)]
    radius = max(norm(subtract(p, center)) for p in points)
    if diagnostics is not None:
        diagnostics.update(sample_count=len(points), center_camera_m=center, max_radius_model_m=radius)
    if radius > .03:
        raise ValueError(f'Marker moved or varied by {radius:.3f} model-m; stationary limit is 0.030 model-m.')
    return center


class DirectionAlignmentError(ValueError):
    """A hand-movement pair failed its diagnostic geometry check."""


def diagnostic_axes(up_delta, forward_delta, left_delta=None):
    z = unit(up_delta)
    forward_unit = unit(forward_delta)
    cosine = max(-1, min(1, dot(z, forward_unit)))
    angle = math.degrees(math.acos(cosine))
    if abs(cosine) > .25:
        raise DirectionAlignmentError(f'UP/FORWARD angle is {angle:.1f} degrees; allowed 75.5-104.5. '
                                      'Repeat FORWARD horizontally, without tilting or changing height.')
    x = unit([v-dot(forward_delta, z)*a for v, a in zip(forward_delta, z)])
    y = [z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0]]
    if left_delta is not None:
        left_cosine = max(-1, min(1, dot(unit(left_delta), y)))
        if left_cosine < math.cos(math.radians(20)):
            raise DirectionAlignmentError(f'LEFT differs from expected +Y by {math.degrees(math.acos(left_cosine)):.1f} degrees; '
                                          'limit is 20. Repeat LEFT relative to the initial nose heading.')
    return [x, y, z]


def fit_diagnostic_frame(origin, up, forward, left, direction_origins=None):
    starts = direction_origins or {}
    deltas = {name: subtract(point, starts.get(name, origin))
              for name, point in [('up', up), ('forward', forward), ('left', left)]}
    rotation = diagnostic_axes(deltas['up'], deltas['forward'], deltas['left'])
    return dict(
        alignment_confirmed=False,
        alignment_notes='Manual hand-movement diagnostic fit; awaiting operator confirmation. Not a flight calibration.',
        origin_marker_camera_m=vector(origin), camera_to_world_rotation=rotation,
        max_abs_world_position_m=[.75, .75, .75],
        direction_origins_camera_m={name: vector(starts.get(name, origin)) for name in deltas},
        diagnostic_direction_checks={
            name: [dot(axis, delta) for axis in rotation] for name, delta in deltas.items()
        },
        metric_accuracy_validated=False, body_offset_applied=False, valid_for_control=False,
    )
