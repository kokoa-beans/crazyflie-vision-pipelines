"""USER-RUN separately gated medium movement checks; no aircraft interface."""
import argparse
from datetime import datetime,timezone
import json
from pathlib import Path
import subprocess
import sys
import time

from distance_test import ROOT,CALIBRATION,CALIBRATION_HASH,command
import hashlib


def main(protocol='medium-motion'):
    if protocol not in ('medium-motion','mounted-axes'):
        raise ValueError('Unknown camera-only protocol.')
    mounted=protocol=='mounted-axes'
    parser=argparse.ArgumentParser(description=(
        'USER-RUN unpowered close mounted-marker axis/visibility check; no aircraft interface.'
        if mounted else __doc__))
    parser.add_argument('--output',type=Path)
    parser.add_argument('--host',default='172.20.10.1')
    parser.add_argument('--plan-only',action='store_true')
    args=parser.parse_args()
    sys.path.insert(0,str(ROOT))
    from webcam_bench.files import safe_new_directory
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest()!=CALIBRATION_HASH:
        raise SystemExit('Reviewed calibration hash differs.')
    prefix='iphone-mounted-axes-' if mounted else 'iphone-medium-motion-'
    folder=safe_new_directory(args.output or ROOT/'data'/(prefix+datetime.now().strftime('%Y%m%d-%H%M%S-%f')))
    phases=[
        ('still','Hold the marker stationary at the usual medium position for the whole clip.'),
        ('translation','Slowly move sideways and back, then nearer/farther and back. Keep facing direction steady.'),
        ('tilt_rotation','Gently tilt and rotate while keeping the marker visible near medium.'),
        ('return_still','Return to the original medium mark, then hold stationary for the whole clip.'),
        ('cover_recovery','Use preview time: show marker for 5 s, cover around 5-7 s, then uncover and hold until the clip ends.'),
    ]
    if mounted:
        timing='First 5 preview seconds: hold at START. From 5-10 s move slowly; from 10-20 s hold the new position. '
        phases=[
            ('still','Keep the unpowered drone level at your close START position, upright marker facing the phone. Hold still for the whole clip.'),
            ('world_up',timing+'Move straight UP, without tilting or changing facing direction.'),
            ('world_forward',timing+'Move horizontally along your chosen room FORWARD direction. Keep level and facing direction unchanged.'),
            ('world_left',timing+'Move horizontally LEFT relative to that chosen FORWARD direction (not screen-left). Keep level and facing direction unchanged.'),
            ('tilt_rotation','At START, hold level for the first 5 preview seconds, then gently tilt and rotate a little while keeping the marker visible. Return level for the last 5 s.'),
        ]
    trials=[]
    for label,instruction in phases:
        cmd=command(folder/label,args.host)+['--corner-mode','scale-aware-v2']
        cmd[cmd.index('--seconds')+1]='20'
        trials.append(dict(label=label,instruction=instruction,seconds=20,status='planned',
                           command=cmd,operator_ready_confirmed=False))
    plan=dict(schema_version='medium-motion.v2',status='planned',created_utc=datetime.now(timezone.utc).isoformat(),
              purpose='Unmeasured relative-motion sanity checks; not a metric calibration or aircraft test.',
              trials=trials,reference_displacement_m=None,thresholds_unchanged=True,
              readiness_required='type ready independently before EACH test type',start_delay_seconds=5,
              phase_timing='Five separate clips; stream/quality history restarts between clips. Cover/recovery stays within one continuous clip. Confirm actual timing before jitter/recovery claims.')
    if mounted:
        plan.update(schema_version='mounted-axes.v1',
                    purpose='Unpowered mounted-marker visibility and movement-direction check. Not metric accuracy, a confirmed room transform, estimator validation or flight.',
                    aircraft_unpowered_confirmed=False,alignment_confirmed=False,
                    phase_timing='Separate 20 s clips; reset to the same START position/heading between clips. Direction clips hold START at 0-5 s, move at 5-10 s, hold endpoint at 10-20 s; operator must confirm actual timing. Each stream resets quality history.')
    path=folder/'test_plan.json'
    def save():path.write_text(json.dumps(plan,indent=2)+'\n')
    save();print('Test folder:',folder,flush=True)
    if args.plan_only:
        print('Plan only: no prompts, stream, GUI or subprocess opened.');return 0
    print('Keep drone OFF. Fix phone, rear main 1x, autofocus enabled, USB tether on, DroidCam foreground.')
    print('Only one 80 mm black-square ID 1 marker visible. No ruler or measured displacement required.')
    print('Five separate 20-second clips; EACH waits for ready and its own five-second countdown.')
    print('Raw estimates are saved even when XYZ is rejected; screening is unchanged.')
    if mounted:
        print('Battery disconnected AND no USB/other power to drone. This script never connects to the aircraft.')
        print('Marker upright facing phone. Choose a horizontal room FORWARD direction; LEFT is relative to it.')
        print('Use the same close START position and drone heading for each clip. No measured shift required.')
    current=None
    try:
        if mounted:
            plan['status']='waiting_for_unpowered_confirmation';save()
            while True:
                answer=input('Type unpowered when drone has NO power, or q to stop: ').strip().lower()
                if answer in ('q','quit'):
                    plan['status']='operator_stopped';return 1
                if answer=='unpowered':break
                print('Drone must have no battery, USB or other power for this check.')
            plan['aircraft_unpowered_confirmed']=True
            plan['mounting_description']=input('Describe marker mounting [e.g. upright, facing phone]: ').strip() or None
            plan['forward_reference']=input('Describe chosen room FORWARD [e.g. toward window; not image coordinates]: ').strip() or None
        plan['status']='in_progress';save()
        for trial in trials:
            current=trial
            print(f"\nNEXT TEST: {trial['label']} ({trial['seconds']} seconds)")
            if mounted:print('Reset to the same close START position and heading before typing ready.')
            print(trial['instruction'])
            trial['status']='waiting_for_ready';save()
            while True:
                answer=input('Type ready for THIS test, or q to stop: ').strip().lower()
                if answer in ('q','quit'):
                    trial['status']='operator_stopped';plan['status']='operator_stopped';return 1
                if answer=='ready':break
                print('Waiting for you: type ready when prepared. Enter alone does not start recording.')
            trial.update(status='countdown',operator_ready_confirmed=True,
                         ready_utc=datetime.now(timezone.utc).isoformat());save()
            for remaining in range(5,0,-1):
                print(f"{trial['label']} starts in {remaining}...",flush=True)
                time.sleep(1)
            print('Starting this clip. Use the preview elapsed time.',flush=True)
            trial['status']='requested';save()
            result=subprocess.run(trial['command'],cwd=ROOT)
            trial['returncode']=result.returncode
            summary=folder/trial['label']/'summary.json'
            status=json.loads(summary.read_text()) if summary.exists() else {}
            trial['status']=status.get('status','failed_without_summary')
            if status.get('marker_corner_mode')!='scale-aware-v2' and trial['status']=='completed':
                trial['status']='configuration_mismatch'
            save()
            if result.returncode!=0 or trial['status']!='completed':
                plan['status']='capture_incomplete'
                print('Incomplete clip preserved; stopping before the next test.')
                break
            trial['operator_notes']=input('Any movement, obstruction or timing deviations for this clip? [Enter=none reported]: ').strip()
            if trial['label'] in ('still','return_still'):
                answer=input('Did phone and marker stay fixed throughout? [y/n/Enter=unsure]: ').strip().lower()
                trial['stationary_confirmed']=True if answer=='y' else False if answer=='n' else None
            save()
        else:
            plan['status']='all_tests_completed'
    except (KeyboardInterrupt,EOFError):
        plan['status']='operator_interrupted'
        if current is not None and current['status']!='completed':current['status']='operator_interrupted'
    finally:
        save();print('Send this test folder for review:',folder,flush=True)
    return 0 if plan['status']=='all_tests_completed' else 1


if __name__=='__main__':raise SystemExit(main())
