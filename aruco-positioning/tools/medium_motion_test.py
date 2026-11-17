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


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--host',default='172.20.10.1')
    parser.add_argument('--plan-only',action='store_true')
    args=parser.parse_args()
    sys.path.insert(0,str(ROOT))
    from webcam_bench.files import safe_new_directory
    if hashlib.sha256(CALIBRATION.read_bytes()).hexdigest()!=CALIBRATION_HASH:
        raise SystemExit('Reviewed calibration hash differs.')
    folder=safe_new_directory(args.output or ROOT/'data'/('iphone-medium-motion-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')))
    phases=[
        ('still','Hold the marker stationary at the usual medium position for the whole clip.'),
        ('translation','Slowly move sideways and back, then nearer/farther and back. Keep facing direction steady.'),
        ('tilt_rotation','Gently tilt and rotate while keeping the marker visible near medium.'),
        ('return_still','Return to the original medium mark, then hold stationary for the whole clip.'),
        ('cover_recovery','Use preview time: show marker for 5 s, cover around 5-7 s, then uncover and hold until the clip ends.'),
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
    path=folder/'test_plan.json'
    def save():path.write_text(json.dumps(plan,indent=2)+'\n')
    save();print('Test folder:',folder,flush=True)
    if args.plan_only:
        print('Plan only: no prompts, stream, GUI or subprocess opened.');return 0
    print('Keep drone OFF. Fix phone, rear main 1x, autofocus enabled, USB tether on, DroidCam foreground.')
    print('Only one measured 80 mm ID 1 marker visible. No ruler or measured displacement required.')
    print('Five separate 20-second clips; EACH waits for ready and its own five-second countdown.')
    print('XYZ may remain rejected at medium: raw estimates are still saved; screening is unchanged.')
    current=None
    try:
        plan['status']='in_progress';save()
        for trial in trials:
            current=trial
            print(f"\nNEXT TEST: {trial['label']} ({trial['seconds']} seconds)")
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
