"""Measure ArUco depth at known heights above a fixed, upward-facing iPhone."""

import argparse
from collections import Counter
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import sys
import time

from distance_test import CALIBRATION, ROOT
from webcam_bench.core import TARGET_ID, percentile
from webcam_bench.files import safe_new_directory
from webcam_bench.pose import load_preview_calibration, write_json


def summarize_frames(path, reference_cm, settle_s):
    with path.open() as log:
        frames = [json.loads(line) for line in log]
    settled = [row for row in frames if row['stream_elapsed_s'] >= settle_s]
    detections = [row for row in settled if row['marker']['detected']]
    accepted = [row for row in settled if row['pose_quality']['position_eligible']]
    raw_depths_cm = [100 * row['pose']['depth_m'] for row in settled if 'depth_m' in row['pose']]
    depths_cm = [100 * row['pose_quality']['translation_m'][2] for row in accepted]
    median_cm = percentile(depths_cm, 50)
    return dict(
        processed_frames=len(frames),
        analyzed_frames=len(settled),
        detected_frames=len(detections),
        position_eligible_frames=len(accepted),
        orientation_eligible_frames=sum(row['pose_quality']['orientation_eligible'] for row in settled),
        planar_ambiguity_frames=sum(row['pose'].get('orientation_ambiguous', False) for row in settled),
        median_short_edge_px=percentile([row['marker']['min_edge_px'] for row in detections], 50),
        raw_depth_samples=len(raw_depths_cm),
        raw_median_depth_cm=percentile(raw_depths_cm, 50),
        screened_median_depth_cm=median_cm,
        screened_depth_percentiles_cm={f'p{p:02d}': percentile(depths_cm, p) for p in (5, 95)},
        screened_median_depth_error_cm=median_cm - reference_cm if median_cm is not None else None,
        position_rejection_reasons=dict(Counter(
            reason for row in settled if not row['pose_quality']['position_eligible']
            for reason in row['pose_quality']['reasons'])),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--heights-cm', type=float, nargs='+', required=True,
                        help='measured vertical lens-to-tag heights in order; repeats are allowed')
    parser.add_argument('--marker-mm', type=float, required=True, help='measured black-square side in mm')
    parser.add_argument('--seconds', type=int, default=10, help='capture seconds per height (default 10)')
    parser.add_argument('--settle-s', type=float, default=2, help='skip first seconds of each clip (default 2)')
    parser.add_argument('--stage-delay', type=int, default=10, help='seconds to position the tag (default 10)')
    parser.add_argument('--manual-stages', action='store_true', help='take as long as needed before each clip')
    parser.add_argument('--calibration', type=Path, default=CALIBRATION, help='matching camera calibration JSON')
    parser.add_argument('--host', default='172.20.10.1', help='DroidCam USB tether address')
    parser.add_argument('--output', type=Path, help='new output folder (default: timestamped folder under data/)')
    parser.add_argument('--no-preview', action='store_true', help='use terminal only')
    parser.add_argument('--plan-only', action='store_true', help='save the plan without starting captures')
    args = parser.parse_args()
    if any(not math.isfinite(value) or value <= 0 for value in [args.marker_mm, *args.heights_cm]):
        parser.error('heights and marker size must be finite and positive')
    if not 0 <= args.settle_s < args.seconds <= 3600:
        parser.error('choose 0 <= settle-s < seconds <= 3600')
    if args.stage_delay < 1:
        parser.error('stage-delay must be a positive number of seconds')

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
        marker_id=TARGET_ID, marker_black_side_mm=args.marker_mm,
        calibration=str(calibration), **calibration_metadata,
        reference='Operator-measured vertical distance from lens to tag plane. Compared to camera Z with the camera aimed straight up.',
        analysis='Each clip excludes startup. Counts use processed frames. Depth error is screened median minus entered reference.',
        settle_s=args.settle_s, valid_for_control=False, trials=[],
    )
    for index, reference_cm in enumerate(args.heights_cm, 1):
        folder = output / f'trial-{index:02d}'
        command = [sys.executable, '-B', '-m', 'webcam_bench', 'usb-stream',
                   '--host', args.host, '--width', str(width), '--height', str(height),
                   '--seconds', str(args.seconds), '--calibration', str(calibration),
                   '--marker-mm', str(args.marker_mm), '--save-frame-every', '2', '--output', str(folder)]
        if not args.no_preview:
            command.append('--preview')
        report['trials'].append(dict(folder=folder.name, reference_cm=reference_cm, status='planned', command=command))

    write_json(report_path, report)
    print(f'Report: {report_path}', flush=True)
    if args.plan_only:
        return 0

    print('Fix the phone facing straight up. Keep the tag flat, centered above the lens and still during each clip.')
    print('If attached to the Crazyflie, disconnect its battery and remove all four propellers.')
    print('Q or Escape in the preview ends the run. Ctrl+C works in the terminal.', flush=True)
    report['status'] = 'in_progress'
    try:
        for trial in report['trials']:
            reference_cm = trial['reference_cm']
            label = f"{trial['folder']}: {reference_cm:g} cm above the lens"
            if args.manual_stages:
                if input(f'{label}. Press Enter once the tag is steady, or q to finish: ').strip():
                    report['status'] = 'operator_stopped'
                    break
            else:
                for remaining in range(args.stage_delay, 0, -1):
                    print(f'SET {label} | recording in {remaining} s', flush=True)
                    time.sleep(1)
            print(f'HOLD STILL | {label} | recording for {args.seconds} s', flush=True)
            trial['status'] = 'recording'
            write_json(report_path, report)
            result = subprocess.run(trial['command'], cwd=ROOT)
            folder = output / trial['folder']
            capture_path = folder / 'summary.json'
            capture = json.loads(capture_path.read_text()) if capture_path.is_file() else {}
            trial['capture_returncode'] = result.returncode
            if capture.get('stop_reason') == 'operator_preview_stop':
                trial['status'] = report['status'] = 'operator_stopped'
                break
            if result.returncode != 0 or capture.get('status') != 'completed':
                trial['status'] = report['status'] = 'capture_incomplete'
                trial['error'] = capture.get('error', 'Capture did not complete. Check its console output.')
                print(trial['error'], file=sys.stderr)
                break
            summary = summarize_frames(folder / 'frames.jsonl', reference_cm, args.settle_s)
            trial.update(status='completed', summary=summary)
            error_cm = summary['screened_median_depth_error_cm']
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
