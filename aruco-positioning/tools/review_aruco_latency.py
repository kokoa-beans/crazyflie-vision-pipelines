"""Report timing from a saved ArUco estimator bench. No camera or radio I/O."""

import argparse
from bisect import bisect_left
import csv
import json
import math
from pathlib import Path
import statistics
import time


def rows(path):
    with path.open() as source:
        return [json.loads(line) for line in source]


def stats(samples):
    if not samples:
        return None
    ordered = sorted(samples)
    return dict(count=len(ordered), median_ms=statistics.median(ordered),
                p95_ms=ordered[math.ceil(.95 * len(ordered)) - 1], max_ms=ordered[-1])


def show_clock():
    import tkinter as tk

    root = tk.Tk()
    root.title('Bench clock · host monotonic seconds')
    root.attributes('-topmost', True)
    label = tk.Label(root, background='black', foreground='white', font=('DejaVu Sans Mono', 32), padx=24, pady=12)
    label.pack()

    def refresh():
        label.configure(text=f'{time.monotonic():.3f} s')
        root.after(16, refresh)

    refresh()
    root.mainloop()


def paired_sends(frames, events):
    by_index = {row['capture_index']: row for row in frames}
    paired = []
    for event in events:
        if event['phase'] not in ('latency_sweep', 'latency_steps') or 'host_send_call_started_s' not in event:
            continue
        frame = by_index[event['capture_index']]
        received, solved = (frame[key] for key in ('host_payload_received_s', 'host_processing_finished_s'))
        start, finished = (event[key] for key in ('host_send_call_started_s', 'host_send_call_finished_s'))
        if not all(math.isfinite(t) for t in (received, solved, start, finished)) or not received <= solved <= start <= finished:
            raise ValueError(f"invalid timestamps for capture index {event['capture_index']}")
        paired.append(dict(capture_index=event['capture_index'], z_m=event['world_marker_m'][2],
                           jpeg_received_s=received, pose_ready_s=solved, send_started_s=start, send_finished_s=finished))
    return paired


def crossing(samples, event_s, direction, height_m):
    """Return the bracket of the first observed crossing near the physical crossing."""
    sign = 1 if direction == 'up' else -1
    for before, after in zip(samples, samples[1:]):
        if not event_s - .25 <= after[0] <= event_s + 2 or before[0] < event_s - 2:
            continue
        if sign * (before[1] - height_m) < 0 <= sign * (after[1] - height_m):
            return dict(before_s=before[0], first_observed_s=after[0], delay_ms=(after[0] - event_s) * 1000,
                        bracket_ms=(after[0] - before[0]) * 1000)
    return None


def review_hover(session):
    """Compare launch stages on their logged clocks and report sampling limits."""
    summary = json.loads((session / 'summary.json').read_text())
    trace = rows(session / 'launch_telemetry.jsonl')
    start = summary.get('takeoff_host_s')
    if start is None or not trace:
        raise ValueError('the run has no timed takeoff telemetry')
    end = (summary.get('stop') or {}).get('host_s', trace[-1]['host_s'])
    powered_seen = False
    for row in trace:
        if row['kind'] != 'liftoff' or not start <= row['host_s'] <= end:
            continue
        if row['stabilizer.liftCmd'] > 0:
            powered_seen = True
        elif powered_seen:
            end = row['host_s']
            break

    window = [r for r in trace if start <= r['host_s'] <= end]
    sends = [r for r in window if r['kind'] == 'aruco_sent']
    states = [r for r in window if r['kind'] == 'state']
    attitudes = [r for r in window if r['kind'] == 'attitude']
    motors = [r for r in window if r['kind'] == 'lift']
    state_times = [r['host_s'] for r in states]
    horizontal_error_mm = []
    for send in sends:
        i = bisect_left(state_times, send['host_s'])
        nearest = min(states[max(0, i - 1):i + 1], key=lambda r: abs(r['host_s'] - send['host_s']), default=None)
        if nearest and abs(nearest['host_s'] - send['host_s']) <= .030:
            x, y, _ = send['xyz_m']
            horizontal_error_mm.append(1000 * math.hypot(x - nearest['stateEstimate.x'], y - nearest['stateEstimate.y']))

    tracked_keys = {r['capture_index'] & 0xfffff for r in sends if r.get('timed_xyz')}
    fused = {r['aruco_fused_index']: r for r in window
             if r['kind'] == 'liftoff' and r.get('aruco_fused_index') in tracked_keys}
    pose_ready = [r for r in sends if r.get('camera_pose_ready_s') is not None]

    def in_units(values, unit):
        summary = stats(values)
        return None if summary is None else {k.replace('_ms', f'_{unit}'): v for k, v in summary.items()}

    return dict(
        session=session.name, seconds_reviewed=end - start,
        jpeg_receipt_to_send_call=stats([(r['host_s'] - r['camera_host_s']) * 1000 for r in sends]),
        jpeg_receipt_to_pose_ready=stats([(r['camera_pose_ready_s'] - r['camera_host_s']) * 1000 for r in pose_ready]),
        pose_ready_to_send_call=stats([(r['host_s'] - r['camera_pose_ready_s']) * 1000 for r in pose_ready]),
        timed_frames_sent=len(tracked_keys), timed_fusions_observed=len(fused),
        onboard_dispatch_to_fusion=stats([r['aruco_dispatch_to_fusion_ms'] for r in fused.values()]),
        jpeg_receipt_to_fusion_upper_bound=stats(
            [r['aruco_dispatch_to_fusion_ms'] + r['aruco_receipt_age_ms'] for r in fused.values()]),
        camera_to_onboard_xy_difference=in_units(horizontal_error_mm, 'mm'),
        pitch_tracking_error=in_units(
            [abs(r['controller.pitch'] - r['stabilizer.pitch']) for r in attitudes
             if 'controller.pitch' in r and 'stabilizer.pitch' in r], 'deg'),
        full_pwm_samples=sum(any(r[f'motor.m{i}'] == 65535 for i in range(1, 5)) for r in motors),
        sampled_motor_rows=len(motors),
        scope='Host timing starts at JPEG receipt. Fusions are sampled in radio telemetry. '
              'XY differences pair host send times with received state telemetry within 30 ms. '
              'Pitch error and full PWM counts use sampled telemetry.')


def review(pairs, telemetry, references):
    count = len(pairs)
    metrics = {
        'jpeg_to_pose_ready': stats([(p['pose_ready_s'] - p['jpeg_received_s']) * 1000 for p in pairs]),
        'pose_ready_to_send_call': stats([(p['send_started_s'] - p['pose_ready_s']) * 1000 for p in pairs]),
        'send_call_duration': stats([(p['send_finished_s'] - p['send_started_s']) * 1000 for p in pairs]),
        'jpeg_to_send_call': stats([(p['send_started_s'] - p['jpeg_received_s']) * 1000 for p in pairs]),
        'between_send_calls': stats([(b['send_started_s'] - a['send_started_s']) * 1000
                                     for a, b in zip(pairs, pairs[1:])]),
    }
    observations = {
        'camera_pose_forwarded': [(p['pose_ready_s'], p['z_m']) for p in pairs],
        'host_send_call': [(p['send_started_s'], p['z_m']) for p in pairs],
    }
    if pairs:
        for label, field in [('onboard_input_telemetry', 'locSrv.z'), ('onboard_estimate_telemetry', 'stateEstimate.z')]:
            observations[label] = [
                (r['host_received_s'], r['state'][field]) for r in telemetry
                if pairs[0]['send_started_s'] <= r['host_received_s'] <= pairs[-1]['send_finished_s']
                and r['state'].get(field) is not None and math.isfinite(r['state'][field])
            ]
    crossings = []
    for event_s, direction, height_m in references:
        if not pairs or not pairs[0]['send_started_s'] <= event_s <= pairs[-1]['send_finished_s']:
            raise ValueError(f'reference time {event_s:g} must be inside the timed feed')
        crossings.append(dict(reference_host_s=event_s, direction=direction, reference_height_m=height_m, crossings={
            label: crossing(samples, event_s, direction, height_m) for label, samples in observations.items()
        }))
    return dict(attempted_reference_crossings=len(crossings),
                timed_send_calls=count, host_timing_ms=metrics, reference_crossings=crossings,
                reference_timing_ms={label: stats([event['crossings'][label]['delay_ms'] for event in crossings
                                                   if event['crossings'][label] is not None])
                                     for label in observations},
                timing_scope='Send calls are host queue submissions. Onboard crossings use telemetry receipt and include sampling and return-link time.',
                reference_scope='Reference crossing times are user-measured; clock display and video delay are uncalibrated. Missing crossings remain null.',
                motor_response_measured=False, valid_for_control=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sessions = parser.add_mutually_exclusive_group()
    sessions.add_argument('--session', type=Path, help='saved integrated estimator run with --latency-log')
    sessions.add_argument('--hover-session', type=Path, nargs='+', help='one or more saved hover runs with --log-lift')
    parser.add_argument('--reference', type=Path, help='optional CSV with host_s,direction,height_cm from a reference video')
    parser.add_argument('--midpoint-cm', type=float, help='common measured crossing height for older reference CSVs')
    parser.add_argument('--show-clock', action='store_true', help='show the laptop clock for a separate reference camera')
    args = parser.parse_args()
    if args.show_clock:
        show_clock()
        return
    try:
        if args.hover_session:
            print(json.dumps([review_hover(session) for session in args.hover_session], indent=2, allow_nan=False))
            return
        if not args.session:
            parser.error('supply a saved session')
        references = []
        if args.reference:
            with args.reference.open(newline='') as source:
                for row in csv.DictReader(source):
                    host_s, direction = float(row['host_s']), row['direction'].strip().lower()
                    height_text = row.get('height_cm')
                    height_cm = float(height_text) if height_text else args.midpoint_cm
                    if (not math.isfinite(host_s) or direction not in ('up', 'down')
                            or height_cm is None or not math.isfinite(height_cm)):
                        raise ValueError('reference rows require finite host_s and measured height_cm, plus direction up or down')
                    references.append((host_s, direction, height_cm / 100))
        pairs = paired_sends(rows(args.session / 'camera/frames.jsonl'), rows(args.session / 'events.jsonl'))
        report = review(pairs, rows(args.session / 'estimator.jsonl'), references)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
