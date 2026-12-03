"""Measure ArUco position and orientation above a fixed, upward-facing iPhone."""

import argparse
from collections import Counter
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import sys
import time

from distance_test import CALIBRATION, ROOT
from webcam_bench.core import CORNER_MODES, TARGET_ID, percentile
from webcam_bench.files import safe_new_directory
from webcam_bench.pose import load_preview_calibration, write_json


def summarize_frames(frames, reference_cm, settle_s):
    settled = [row for row in frames if row['stream_elapsed_s'] >= settle_s]
    detections = [row for row in settled if row['marker']['detected']]
    accepted = [row for row in settled if row['pose_quality']['position_eligible']]
    raw_depths_cm = [100 * row['pose']['depth_m'] for row in settled if 'depth_m' in row['pose']]
    depths_cm = [100 * row['pose_quality']['translation_m'][2] for row in accepted]
    median_cm = percentile(depths_cm, 50)
    time_bounds = [settled[0]['stream_elapsed_s'], settled[-1]['stream_elapsed_s']] if settled else []
    analyzed_duration_s = time_bounds[1] - time_bounds[0] if time_bounds else 0
    screened_times = [row['stream_elapsed_s'] for row in accepted]
    gap_bounds = time_bounds[:1] + screened_times + time_bounds[1:]
    return dict(
        processed_frames=len(frames),
        analyzed_frames=len(settled),
        detected_frames=len(detections),
        position_eligible_frames=len(accepted),
        analyzed_duration_s=analyzed_duration_s,
        screened_xyz_per_s=len(accepted) / analyzed_duration_s if analyzed_duration_s > 0 else None,
        longest_screened_xyz_gap_s=max((b - a for a, b in zip(gap_bounds, gap_bounds[1:])), default=None),
        jpeg_to_pose_p95_ms=percentile([row['host_residence_at_processing_end_ms'] for row in settled
                                      if 'host_residence_at_processing_end_ms' in row], 95),
        orientation_eligible_frames=sum(row['pose_quality']['orientation_eligible'] for row in settled),
        planar_ambiguity_frames=sum(row['pose'].get('orientation_ambiguous', False) for row in settled),
        median_short_edge_px=percentile([row['marker']['min_edge_px'] for row in detections], 50),
        raw_depth_samples=len(raw_depths_cm),
        raw_median_depth_cm=percentile(raw_depths_cm, 50),
        screened_median_depth_cm=median_cm,
        screened_depth_range_cm=[min(depths_cm), max(depths_cm)] if depths_cm else None,
        screened_depth_percentiles_cm={f'p{p:02d}': percentile(depths_cm, p) for p in (5, 95)},
        screened_median_depth_error_cm=(median_cm - reference_cm
                                        if median_cm is not None and reference_cm is not None else None),
        position_rejection_reasons=dict(Counter(
            reason for row in settled if not row['pose_quality']['position_eligible']
            for reason in row['pose_quality']['reasons'])),
    )


def write_pose_trace(path, frames, capture_folder):
    with path.open('x', newline='') as trace:
        writer = csv.writer(trace)
        writer.writerow(('stream_elapsed_s', 'capture_index', 'detected', 'position_eligible', 'raw_height_cm',
                         'screened_x_cm', 'screened_y_cm', 'screened_height_cm',
                         'yaw_deg', 'pitch_deg', 'roll_deg', 'orientation_status', 'saved_photo'))
        for row in frames:
            raw_depth = row['pose'].get('depth_m')
            quality = row['pose_quality']
            xyz = [100 * value for value in quality['translation_m']] if quality['position_eligible'] else (None,) * 3
            angles = row.get('underside_angles_deg') or {}
            photo = row.get('saved_frame')
            writer.writerow((row['stream_elapsed_s'], row['capture_index'], int(row['marker']['detected']),
                             int(quality['position_eligible']),
                             100 * raw_depth if raw_depth is not None else None, *xyz,
                             angles.get('yaw'), angles.get('pitch'), angles.get('roll'),
                             quality['orientation_status'], str(Path(capture_folder) / photo) if photo else None))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--heights-cm', type=float, nargs='+',
                        help='record separate stationary clips at these measured heights instead of one sweep')
    parser.add_argument('--marker-mm', type=float, required=True, help='measured black-square side in mm')
    parser.add_argument('--corner-mode', choices=CORNER_MODES, default='legacy', help='marker detector/corner mode')
    parser.add_argument('--seconds', type=int, help='capture seconds (default 60 for a sweep, 10 per stationary clip)')
    parser.add_argument('--photo-every-s', type=float, default=2, help='seconds between saved JPEGs (default 2)')
    parser.add_argument('--settle-s', type=float, default=2, help='skip first seconds of each clip (default 2)')
    parser.add_argument('--stage-delay', type=int, default=10, help='seconds to position the tag (default 10)')
    parser.add_argument('--manual-stages', action='store_true', help='take as long as needed before each clip')
    parser.add_argument('--calibration', type=Path, default=CALIBRATION, help='matching camera calibration JSON')
    parser.add_argument('--host', default='172.20.10.1', help='DroidCam USB tether address')
    parser.add_argument('--output', type=Path, help='new output folder (default: timestamped folder under data/)')
    parser.add_argument('--no-preview', action='store_true', help='use terminal only')
    parser.add_argument('--plan-only', action='store_true', help='save the plan without starting captures')
    args = parser.parse_args()
    sweep = args.heights_cm is None
    references_cm = [None] if sweep else args.heights_cm
    seconds = args.seconds if args.seconds is not None else (60 if sweep else 10)
    if any(not math.isfinite(value) or value <= 0 for value in [args.marker_mm, *(args.heights_cm or [])]):
        parser.error('heights and marker size must be finite and positive')
    if not 0 <= args.settle_s < seconds <= 3600:
        parser.error('choose 0 <= settle-s < seconds <= 3600')
    if args.stage_delay < 1:
        parser.error('stage-delay must be a positive number of seconds')
    if not math.isfinite(args.photo_every_s) or args.photo_every_s <= 0:
        parser.error('photo-every-s must be finite and positive')

    calibration = args.calibration.resolve()
    try:
        _, _, (width, height), calibration_metadata = load_preview_calibration(calibration)
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        output = safe_new_directory(args.output or ROOT / 'data' / f'iphone-aruco-height-{stamp}')
    except (OSError, ValueError) as error:
        parser.error(str(error))

    report_path = output / 'height_report.json'
    report = dict(
        schema_version='iphone-aruco-height-test.v1', status='planned',
        mode='continuous_sweep' if sweep else 'stationary_heights', capture_seconds=seconds,
        marker_id=TARGET_ID, marker_black_side_mm=args.marker_mm, corner_mode=args.corner_mode,
        calibration=str(calibration), **calibration_metadata,
        reference=('Height is camera Z with the camera aimed straight up. Sweep has no independent height reference.'
                   if sweep else 'Compared to operator-measured vertical distance from lens to tag plane.'),
        analysis='Summary excludes startup. Counts use processed frames. Error requires a measured stationary reference.',
        settle_s=args.settle_s, valid_for_control=False, trials=[],
    )
    for index, reference_cm in enumerate(references_cm, 1):
        folder = output / f'trial-{index:02d}'
        command = [sys.executable, '-B', '-m', 'webcam_bench', 'usb-stream',
                   '--host', args.host, '--width', str(width), '--height', str(height),
                   '--seconds', str(seconds), '--calibration', str(calibration),
                   '--marker-mm', str(args.marker_mm), '--corner-mode', args.corner_mode,
                   '--save-frame-every', str(args.photo_every_s),
                   '--output', str(folder)]
        if sweep:
            command.append('--underside-angles')
        if not args.no_preview:
            command.append('--preview')
        report['trials'].append(dict(folder=folder.name, reference_cm=reference_cm, status='planned', command=command))

    write_json(report_path, report)
    print(f'Report: {report_path}', flush=True)
    if args.plan_only:
        return 0

    print('Fix the phone facing straight up. Start with the tag level above the lens.')
    if sweep:
        print('Hold still for the angle reference, then try vertical, sideways, yaw and tilt movements one at a time.')
        print('Keep the printed top of the downward-facing tag pointing toward the drone nose.')
    else:
        print('Keep the tag level and still during each clip.')
    print('If attached to the Crazyflie, disconnect its battery and remove all four propellers.')
    print('Q or Escape in the preview ends the run. Ctrl+C works in the terminal.', flush=True)
    report['status'] = 'in_progress'
    try:
        for trial in report['trials']:
            reference_cm = trial['reference_cm']
            label = 'continuous pose sweep' if sweep else f"{trial['folder']}: {reference_cm:g} cm above the lens"
            if args.manual_stages:
                if input(f'{label}. Press Enter once the tag is steady, or q to finish: ').strip():
                    report['status'] = 'operator_stopped'
                    break
            else:
                for remaining in range(args.stage_delay, 0, -1):
                    print(f'SET {label} | recording in {remaining} s', flush=True)
                    time.sleep(1)
            action = 'START LEVEL, THEN MOVE ONE AXIS AT A TIME' if sweep else 'HOLD STILL'
            print(f'{action} | {label} | recording for {seconds} s', flush=True)
            trial['status'] = 'recording'
            write_json(report_path, report)
            result = subprocess.run(trial['command'], cwd=ROOT)
            folder = output / trial['folder']
            capture_path = folder / 'summary.json'
            capture = json.loads(capture_path.read_text()) if capture_path.is_file() else {}
            trial['capture_returncode'] = result.returncode
            frames_path = folder / 'frames.jsonl'
            if frames_path.is_file():
                with frames_path.open() as log:
                    frames = [json.loads(line) for line in log]
                trial['summary'] = summarize_frames(frames, reference_cm, args.settle_s)
                if sweep:
                    trace = output / 'pose_trace.csv'
                    write_pose_trace(trace, frames, trial['folder'])
                    report['pose_trace'] = trace.name
                    report['angle_reference_capture_index'] = capture.get('underside_angle_reference_capture_index')
            if capture.get('stop_reason') == 'operator_preview_stop':
                trial['status'] = report['status'] = 'operator_stopped'
                break
            if result.returncode != 0 or capture.get('status') != 'completed':
                trial['status'] = report['status'] = 'capture_incomplete'
                trial['error'] = capture.get('error', 'Capture did not complete. Check its console output.')
                print(trial['error'], file=sys.stderr)
                break
            if not trial.get('summary', {}).get('processed_frames'):
                trial['status'] = report['status'] = 'capture_incomplete'
                trial['error'] = 'No processed frames were saved.'
                print(trial['error'], file=sys.stderr)
                break
            trial['status'] = 'completed'
            summary = trial['summary']
            error_cm = summary['screened_median_depth_error_cm']
            bounds = summary['screened_depth_range_cm']
            if sweep and bounds is not None:
                depth = f'screened height range {bounds[0]:.1f} to {bounds[1]:.1f} cm'
            else:
                depth = f'median error {error_cm:+.1f} cm' if error_cm is not None else 'no screened depth'
            print(f"{label} | {summary['detected_frames']}/{summary['analyzed_frames']} detected | "
                  f"{summary['position_eligible_frames']} screened | {depth}", flush=True)
            write_json(report_path, report)
        else:
            report['status'] = 'completed'
    except (KeyboardInterrupt, EOFError):
        if trial['status'] == 'recording':
            trial['status'] = 'operator_stopped'
        report['status'] = 'operator_stopped'
    except (OSError, ValueError) as error:
        trial.update(status='failed', error=str(error))
        report['status'] = 'failed'
        print(error, file=sys.stderr)
    finally:
        write_json(report_path, report)
        print(f'Report ({report["status"]}): {report_path}', flush=True)
    return 0 if report['status'] == 'completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
