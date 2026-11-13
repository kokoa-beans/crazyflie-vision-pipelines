"""User-run, three-position stationary camera test. No drone interface.

--plan-only writes a plan without prompts, GUI, route queries or camera access.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from webcam_bench.files import safe_new_directory

CALIBRATION = ROOT/'data/iphone-calibration-fit-20261111-015359-refined/calibration.json'
CALIBRATION_HASH = 'b362533e3c00e9e3d383d8283e2c3c23b0a3e14224f3f9e3831ed7885adb1ccd'
LABELS = ('close', 'medium', 'far')


def command(output, host):
    return [sys.executable, '-B', '-m', 'webcam_bench', 'usb-stream',
            '--host', host, '--width', '1920', '--height', '1080', '--seconds', '30',
            '--preview', '--track-marker', '--save-frame-every', '1',
            '--receive-mode', 'latest', '--calibration', str(CALIBRATION),
            '--marker-mm', '80', '--pose-min-edge-px', '30',
            '--pose-max-error-px', '2', '--max-host-frame-age-ms', '200',
            '--output', str(output)]


def measured_distance(label):
    while True:
        value = input(f'{label}: measured lens-to-marker distance in metres [Enter = unknown]: ').strip()
        if not value:
            return None
        try:
            number = float(value)
            if math.isfinite(number) and number > 0:
                return number
        except ValueError:
            pass
        print('Enter a positive number in metres, or leave blank.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--host', default='172.20.10.1', help='USB tether phone address; route verified by receiver')
    parser.add_argument('--plan-only', action='store_true', help='write plan only; never open camera or GUI')
    args = parser.parse_args()
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest() != CALIBRATION_HASH:
        raise SystemExit('Calibration differs from the reviewed provisional calibration.')
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    output = safe_new_directory(args.output or ROOT/'data'/f'iphone-distance-{stamp}')
    plan_path = output/'test_plan.json'
    plan = dict(schema_version='iphone-distance-test.v1', created_utc=datetime.now(timezone.utc).isoformat(),
                status='planned', calibration=str(CALIBRATION), calibration_sha256=CALIBRATION_HASH,
                camera='fixed raised rear main 1x; autofocus enabled; keep all camera settings unchanged',
                marker_black_side_mm=80, marker_id=1, drone_off=True,
                distance_definition='Operator measured lens-to-marker-center slant range; NOT automatically camera-axis Z.',
                spacing='Operator selects three equally spaced positions; unknown distances remain unknown.',
                analysis_windows={'full':'all processed frames', 'settled':'host stream_elapsed_s >= 10'},
                duration_seconds=30, stationary_protocol='Attach marker before each capture. Same height and facing direction, near image center. No tilt, rotation, covering or movement during capture.',
                accuracy_limit='Range bias needs measured range; full XYZ accuracy needs independently measured XYZ. Three positions do not validate an entire flight volume.',
                trials=[dict(label=label, output=str(output/label), measured_range_m=None,
                             stationary_confirmed=None, status='planned', command=command(output/label,args.host)) for label in LABELS])

    def save():
        plan_path.write_text(json.dumps(plan, indent=2)+'\n')

    save()
    print(f'Test folder: {output}', flush=True)
    if args.plan_only:
        print('Plan only: no camera, display, route query or subprocess opened.')
        return 0
    print('Keep the drone OFF. Fix the phone, rear main 1x, autofocus enabled, USB tethering on, DroidCam foreground.')
    print('Attach only the measured 80 mm ID 1 marker. Keep the smaller copy covered.')
    print('Choose equally spaced close/medium/far positions at the same height and facing direction.')
    print('Each capture is 30 seconds. Remain still throughout; first 10 seconds are analyzed separately as startup.')
    try:
        while True:
            distances = [measured_distance(label) for label in LABELS]
            known = [d for d in distances if d is not None]
            if all(b > a for a,b in zip(known,known[1:])):
                break
            print('Known distances must increase from close to far. Please enter them again.')
        for trial, distance in zip(plan['trials'], distances):
            trial['measured_range_m'] = distance
        save()
        plan['status'] = 'in_progress'
        for trial in plan['trials']:
            label = trial['label']
            print(f'\n{label.upper()}: attach the marker at this position, keep it flat and stationary, and step clear.')
            response = input('Press Enter when ready to START this camera capture, or q to stop: ').strip().lower()
            if response == 'q':
                plan['status'] = 'operator_stopped'
                break
            if response:
                plan['status'] = 'operator_stopped'
                print('Unexpected response; stopping without starting this capture.')
                break
            trial['status'] = 'requested'
            save()
            result = subprocess.run(trial['command'], cwd=ROOT)
            trial['returncode'] = result.returncode
            summary_path = Path(trial['output'])/'summary.json'
            summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
            trial['status'] = summary.get('status','failed_without_summary')
            save()
            if result.returncode != 0 or trial['status'] != 'completed':
                plan['status'] = 'capture_incomplete'
                print('Capture incomplete; preserving all results and stopping before the next position.')
                break
            response = input('Were phone and marker fixed throughout the capture? [y/n/Enter=unsure]: ').strip().lower()
            trial['stationary_confirmed'] = True if response == 'y' else False if response == 'n' else None
            trial['operator_notes'] = input('Any obstruction, movement, early stop or other issue? [Enter=none reported]: ').strip()
            save()
        else:
            plan['status'] = 'three_captures_completed'
    except (KeyboardInterrupt, EOFError):
        plan['status'] = 'operator_interrupted'
        print('\nInterrupted; partial data and plan retained.')
    finally:
        save()
        print(f'\nSend this folder for analysis: {output}', flush=True)
    return 0 if plan['status']=='three_captures_completed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
