"""USER-RUN medium A/B/A relative-displacement test; no aircraft interface.

--plan-only never prompts, queries routes, opens a GUI or launches capture.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

from distance_test import ROOT, CALIBRATION, CALIBRATION_HASH, command

LABELS=('medium_A_start','medium_B_shifted','medium_A_return')


def number(prompt, default=None):
    while True:
        text=input(prompt).strip()
        if not text:
            return default
        try:
            value=float(text)
            if math.isfinite(value) and value>0:
                return value
        except ValueError:
            pass
        print('Enter a positive number or leave blank as described.')


def capture_command(output,host):
    return command(output,host)+['--corner-mode','scale-aware-v2']


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--host',default='172.20.10.1')
    parser.add_argument('--plan-only',action='store_true')
    args=parser.parse_args()
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest()!=CALIBRATION_HASH:
        raise SystemExit('Reviewed calibration hash differs; stop and review before capture.')
    stamp=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    sys.path.insert(0,str(ROOT))
    from webcam_bench.files import safe_new_directory
    output=safe_new_directory(args.output or ROOT/'data'/f'iphone-medium-displacement-{stamp}')
    path=output/'test_plan.json'
    plan=dict(schema_version='iphone-medium-displacement.v1',created_utc=datetime.now(timezone.utc).isoformat(),
              status='planned',purpose='Relative XYZ displacement scale and return repeatability at the fixed medium location; not absolute medium range.',
              reference_displacement_mm=None,reference_uncertainty_mm=None,reference_method=None,
              suggested_displacement_mm=240,absolute_camera_to_marker_distance_m=None,
              axis='Sideways along the same flat reference surface; phone and marker facing direction fixed. Magnitude compared in 3D camera coordinates; room-axis alignment not assumed.',
              duration_seconds=30,settled_window='stream_elapsed_s >=10; also report whole clip',
              corner_mode='scale-aware-v2',marker_black_side_mm=80,
              calibration=str(CALIBRATION),calibration_sha256=CALIBRATION_HASH,
              original_medium_location='Keep same medium base position as prior three-distance experiment.',
              preview_expectation='Medium may still show rejected/uncertain XYZ due to unchanged 30 px size screen. Independent raw poses remain logged for analysis. No control eligibility.',
              source_sha256={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in
                  ['webcam_bench/core.py','webcam_bench/corner_probe.py','webcam_bench/usb.py','webcam_bench/__main__.py','webcam_bench/pose.py','webcam_bench/pose_quality.py','tools/medium_displacement_test.py','tools/distance_test.py']},
              trials=[dict(label=label,output=str(output/label),status='planned',stationary_confirmed=None,
                           placement_confirmed=None,command=capture_command(output/label,args.host)) for label in LABELS])

    def save():
        path.write_text(json.dumps(plan,indent=2)+'\n')

    save();print(f'Test folder: {output}',flush=True)
    if args.plan_only:
        print('Plan only; no prompts, camera, GUI, route query or subprocess opened.')
        return 0
    print('Drone OFF. Fix phone, rear main 1x, autofocus enabled, unchanged settings; USB tethering on and DroidCam foreground.')
    print('Use one measured 80 mm black-square marker, smaller copy covered. Keep paper flat and facing the same direction.')
    print('Mark A at the SAME medium location as before. Mark B sideways along the same surface, at the same height.')
    print('Suggested A-to-B offset: 240 mm, three widths of the measured 80 mm black square. Measure on the physical surface, not the preview.')
    print('Use an existing ruler/tape if available, or mark three successive black-square widths as a placement guide.')
    print('Move only BETWEEN recordings. Each recording: attach marker at its mark and remain stationary for all 30 seconds.')
    print('Rejected XYZ in the preview can be expected: thresholds remain unchanged and raw estimates are still logged.')
    try:
        offset=number('Actual marked A-to-B separation, mm [Enter=240]: ',240)
        method=input('Reference method: 1=ruler/tape, 2=measured marker-width guide, q=stop: ').strip().lower()
        if method not in ('1','2'):
            plan['status']='operator_stopped_before_reference'
            return 1
        plan.update(reference_displacement_mm=offset,
                    reference_method='ruler_or_tape' if method=='1' else 'measured_80mm_marker_width_placement_guide',
                    reference_uncertainty_mm=number('Estimated placement uncertainty in mm [Enter=unknown]: '))
        plan['reference_notes']=input('Any reference/placement limitations? [Enter=none reported]: ').strip()
        plan['status']='in_progress';save()
        for trial in plan['trials']:
            label=trial['label']
            instruction={'medium_A_start':'Attach marker at A: original medium position.',
                         'medium_B_shifted':f'Attach marker at B: {offset:g} mm sideways from A, same height and facing direction.',
                         'medium_A_return':'Return marker to its original A mark, same height and facing direction.'}[label]
            print(f'\n{label}: {instruction}')
            response=input('Step clear. Press Enter when ready to START capture, or q to stop: ').strip().lower()
            if response:
                plan['status']='operator_stopped'
                break
            trial['status']='requested';save()
            result=subprocess.run(trial['command'],cwd=ROOT)
            trial['returncode']=result.returncode
            summary_path=Path(trial['output'])/'summary.json'
            summary=json.loads(summary_path.read_text()) if summary_path.exists() else {}
            trial['status']=summary.get('status','failed_without_summary');save()
            if trial['status']=='completed' and summary.get('marker_corner_mode')!=plan['corner_mode']:
                trial['status']='configuration_mismatch'
                trial['error']='Capture did not report the requested experimental corner mode.'
                save()
            if result.returncode!=0 or trial['status']!='completed':
                plan['status']='capture_incomplete'
                print('Incomplete capture retained; stopping before the next position.')
                break
            for field,prompt in [('stationary_confirmed','Phone and marker fixed throughout this clip?'),
                                 ('placement_confirmed','Marker center at the intended marked position, same facing direction?')]:
                answer=input(prompt+' [y/n/Enter=unsure]: ').strip().lower()
                trial[field]=True if answer=='y' else False if answer=='n' else None
            trial['operator_notes']=input('Any movement, obstruction or early stop? [Enter=none reported]: ').strip()
            save()
        else:
            plan['status']='three_captures_completed'
    except (KeyboardInterrupt,EOFError):
        plan['status']='operator_interrupted'
        print('\nInterrupted; partial data retained.')
    finally:
        save();print(f'\nSend this folder for analysis: {output}',flush=True)
    return 0 if plan['status']=='three_captures_completed' else 1


if __name__=='__main__':
    raise SystemExit(main())
