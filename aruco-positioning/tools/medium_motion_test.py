"""USER-RUN 60-second medium movement sanity check; no aircraft interface."""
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
    cmd=command(folder/'capture',args.host)+['--corner-mode','scale-aware-v2']
    cmd[cmd.index('--seconds')+1]='60'
    plan=dict(schema_version='medium-motion.v1',status='planned',created_utc=datetime.now(timezone.utc).isoformat(),
              purpose='Unmeasured relative-motion sanity check; not a metric calibration or aircraft test.',
              protocol=['0-10 s: hold stationary at usual medium position',
                        '10-25 s: slowly move sideways and back, then nearer/farther and back',
                        '25-40 s: gentle tilt/rotation while marker remains visible',
                        '40-50 s: return near initial mark and hold still',
                        '50-52 s: cover marker for about two seconds',
                        '52-60 s: uncover, return to initial mark and hold still'],
              phase_timing='Operator approximate timing from preview startup; actual intervals must be confirmed before jitter claims.',
              reference_displacement_m=None,thresholds_unchanged=True,command=cmd,
              readiness_required='type ready before every invocation',start_delay_seconds=5,
              operator_ready_confirmed=False)
    path=folder/'test_plan.json'
    def save():path.write_text(json.dumps(plan,indent=2)+'\n')
    save();print('Test folder:',folder,flush=True)
    if args.plan_only:
        print('Plan only: no prompts, stream, GUI or subprocess opened.');return 0
    print('Keep drone OFF. Fix phone, rear main 1x, autofocus enabled, USB tether on, DroidCam foreground.')
    print('Only one measured 80 mm ID 1 marker visible. No ruler or measured displacement required.')
    for step in plan['protocol']:print(step)
    print('XYZ may remain rejected at medium: raw estimates are still saved; screening is unchanged.')
    try:
        plan['status']='waiting_for_ready';save()
        while True:
            answer=input('Type ready to start the 5-second countdown, or q to stop: ').strip().lower()
            if answer in ('q','quit'):
                plan['status']='operator_stopped';return 1
            if answer=='ready':break
            print('Waiting for you: type ready when prepared. Enter alone does not start recording.')
        plan.update(status='countdown',operator_ready_confirmed=True,
                    ready_utc=datetime.now(timezone.utc).isoformat());save()
        for remaining in range(5,0,-1):
            print(f'Capture starts in {remaining}...',flush=True)
            time.sleep(1)
        print('Starting capture. Follow the preview elapsed time for the movement sequence.',flush=True)
        plan['status']='requested';save()
        result=subprocess.run(cmd,cwd=ROOT)
        plan['returncode']=result.returncode
        summary=folder/'capture/summary.json'
        status=json.loads(summary.read_text()) if summary.exists() else {}
        plan['status']=status.get('status','failed_without_summary')
        if status.get('marker_corner_mode')!='scale-aware-v2' and plan['status']=='completed':
            plan['status']='configuration_mismatch'
        if result.returncode==0 and plan['status']=='completed':
            plan['operator_notes']=input('Which intervals were still, moved, covered or interrupted? [Enter=timing unknown]: ').strip()
    except (KeyboardInterrupt,EOFError):
        plan['status']='operator_interrupted'
    finally:
        save();print('Send this test folder for review:',folder,flush=True)
    return 0 if plan['status']=='completed' else 1


if __name__=='__main__':raise SystemExit(main())
