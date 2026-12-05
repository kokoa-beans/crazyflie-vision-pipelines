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


def summarize_frames(frames, settle_s):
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
    summary = dict(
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
        position_rejection_reasons=dict(Counter(
            reason for row in settled if not row['pose_quality']['position_eligible']
            for reason in row['pose_quality']['reasons'])),
    )
    if any('flex_preview' in row for row in frames):
        fitted = [row for row in settled if row.get('flex_preview')]
        previews = [row for row in fitted if row['flex_preview']['status'] == 'preview_estimate'
                    and row.get('host_residence_eligible', False)]
        preview_depths_cm = [100 * row['flex_preview']['translation_m'][2] for row in previews]
        combined_times = sorted(set(screened_times) | {row['stream_elapsed_s'] for row in previews})
        combined_bounds = time_bounds[:1] + combined_times + time_bounds[1:]
        summary['flex_preview'] = dict(
            attempted_frames=len(fitted), preview_frames=len(previews), valid_for_control=False,
            depth_range_cm=[min(preview_depths_cm), max(preview_depths_cm)] if preview_depths_cm else None,
            outcomes=dict(Counter(row['flex_preview']['status'] for row in fitted)),
            longest_gap_with_preview_s=max((b - a for a, b in zip(combined_bounds, combined_bounds[1:])),
                                           default=None),
        )
    return summary


def write_pose_trace(path, frames, capture_folder):
    flex_enabled = any('flex_preview' in row for row in frames)
    with path.open('x', newline='') as trace:
        writer = csv.writer(trace)
        columns = ['stream_elapsed_s', 'capture_index', 'detected', 'position_eligible', 'raw_height_cm',
                   'screened_x_cm', 'screened_y_cm', 'screened_height_cm',
                   'yaw_deg', 'pitch_deg', 'roll_deg', 'orientation_status', 'saved_photo']
        if flex_enabled:
            columns.extend(('flex_preview_height_cm', 'flex_preview_status', 'flex_held_out_edge_rms_px'))
        writer.writerow(columns)
        for row in frames:
            raw_depth = row['pose'].get('depth_m')
            quality = row['pose_quality']
            xyz = [100 * value for value in quality['translation_m']] if quality['position_eligible'] else (None,) * 3
            angles = row.get('underside_angles_deg') or {}
            photo = row.get('saved_frame')
            values = [row['stream_elapsed_s'], row['capture_index'], int(row['marker']['detected']),
                      int(quality['position_eligible']),
                      100 * raw_depth if raw_depth is not None else None, *xyz,
                      angles.get('yaw'), angles.get('pitch'), angles.get('roll'),
                      quality['orientation_status'], str(Path(capture_folder) / photo) if photo else None]
            if flex_enabled:
                fit = row.get('flex_preview') or {}
                fresh = row.get('host_residence_eligible', False)
                height = 100 * fit['translation_m'][2] if fresh and fit.get('status') == 'preview_estimate' else None
                values.extend((height, fit.get('status'), fit.get('held_out_rms_px')))
            writer.writerow(values)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--marker-mm', type=float, required=True, help='measured black-square side in mm')
    parser.add_argument('--corner-mode', choices=CORNER_MODES, default='legacy', help='marker detector/corner mode')
    parser.add_argument('--flex-preview', action='store_true', help='compare a curved-tag position in the camera preview')
    parser.add_argument('--seconds', type=int, default=60, help='capture seconds for the sweep (default 60)')
    parser.add_argument('--photo-every-s', type=float, default=2, help='seconds between saved JPEGs (default 2)')
    parser.add_argument('--settle-s', type=float, default=0, help='exclude initial seconds from the summary (default 0)')
    parser.add_argument('--stage-delay', type=int, default=10, help='seconds to position the tag (default 10)')
    parser.add_argument('--manual-stages', action='store_true', help='wait for Enter before recording')
    parser.add_argument('--calibration', type=Path, default=CALIBRATION, help='matching camera calibration JSON')
    parser.add_argument('--host', default='172.20.10.1', help='DroidCam USB tether address')
    parser.add_argument('--output', type=Path, help='new output folder (default: timestamped folder under data/)')
    parser.add_argument('--no-preview', action='store_true', help='use terminal only')
    parser.add_argument('--plan-only', action='store_true', help='save the plan without starting captures')
    args = parser.parse_args()
    if not math.isfinite(args.marker_mm) or args.marker_mm <= 0:
        parser.error('marker size must be finite and positive')
    if not 0 <= args.settle_s < args.seconds <= 3600:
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
    folder = output / 'trial-01'
    command = [sys.executable, '-B', '-m', 'webcam_bench', 'usb-stream', '--host', args.host,
               '--width', str(width), '--height', str(height), '--seconds', str(args.seconds),
               '--calibration', str(calibration), '--marker-mm', str(args.marker_mm),
               '--corner-mode', args.corner_mode, '--save-frame-every', str(args.photo_every_s),
               '--underside-angles', '--output', str(folder)]
    if not args.no_preview:
        command.append('--preview')
    if args.flex_preview:
        command.append('--flex-preview')
    trial = dict(folder=folder.name, status='planned', command=command)
    report = dict(
        schema_version='iphone-aruco-height-test.v1', status='planned',
        mode='continuous_sweep', capture_seconds=args.seconds,
        marker_id=TARGET_ID, marker_black_side_mm=args.marker_mm, corner_mode=args.corner_mode,
        flex_preview_enabled=args.flex_preview,
        calibration=str(calibration), **calibration_metadata,
        reference='Height is the estimated camera Z with the camera aimed straight up.',
        analysis='Counts use processed frames. The trace keeps each processed frame through the sweep.',
        settle_s=args.settle_s, valid_for_control=False, trials=[trial],
    )

    write_json(report_path, report)
    print(f'Report: {report_path}', flush=True)
    if args.plan_only:
        return 0

    print('Fix the phone facing straight up. Start with the tag level above the lens.')
    print('Move smoothly up and down through the range you want to test.')
    print('Keep the printed top of a downward-facing tag pointing toward the drone nose.')
    print('If attached to the Crazyflie, disconnect its battery and remove all four propellers.')
    print('Q or Escape in the preview ends the run. Ctrl+C works in the terminal.', flush=True)
    report['status'] = 'in_progress'
    try:
        if args.manual_stages:
            if input('Press Enter when ready, or q to finish: ').strip():
                raise KeyboardInterrupt
        else:
            for remaining in range(args.stage_delay, 0, -1):
                print(f'GET READY | recording in {remaining} s', flush=True)
                time.sleep(1)
        print(f'SWEEP UP AND DOWN | recording for {args.seconds} s', flush=True)
        trial['status'] = 'recording'
        write_json(report_path, report)
        result = subprocess.run(command, cwd=ROOT)
        capture_path = folder / 'summary.json'
        capture = json.loads(capture_path.read_text()) if capture_path.is_file() else {}
        trial['capture_returncode'] = result.returncode
        frames = []
        frames_path = folder / 'frames.jsonl'
        if frames_path.is_file():
            with frames_path.open() as log:
                frames = [json.loads(line) for line in log]
            trial['summary'] = summarize_frames(frames, args.settle_s)
            trace = output / 'pose_trace.csv'
            write_pose_trace(trace, frames, trial['folder'])
            report['pose_trace'] = trace.name
            report['angle_reference_capture_index'] = capture.get('underside_angle_reference_capture_index')
        if capture.get('stop_reason') == 'operator_preview_stop':
            trial['status'] = report['status'] = 'operator_stopped'
        elif result.returncode != 0 or capture.get('status') != 'completed' or not frames:
            trial['status'] = report['status'] = 'capture_incomplete'
            trial['error'] = capture.get('error', 'Capture did not complete with processed frames.')
            print(trial['error'], file=sys.stderr)
        else:
            trial['status'] = report['status'] = 'completed'
            summary = trial['summary']
            bounds = summary['screened_depth_range_cm']
            depth = f'screened height range {bounds[0]:.1f} to {bounds[1]:.1f} cm' if bounds else 'no screened depth'
            print(f"continuous pose sweep | {summary['detected_frames']}/{summary['analyzed_frames']} detected | "
                  f"{summary['position_eligible_frames']} screened | {depth}", flush=True)
            if args.flex_preview and 'flex_preview' in summary:
                flex = summary['flex_preview']
                print(f"Bent-tag comparison | {flex['preview_frames']}/{flex['attempted_frames']} preview estimates", flush=True)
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
