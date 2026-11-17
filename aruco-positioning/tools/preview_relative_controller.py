"""OFFLINE replay: raw relative motion and quality-gated correction proposals."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from webcam_bench.relative_preview import RelativePreview
from webcam_bench.files import safe_new_directory


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,required=True,help='capture folder with frames.jsonl')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    source=args.session/'frames.jsonl'
    rows=[json.loads(line) for line in source.read_text().splitlines()]
    if not rows or any('pose_quality' not in r for r in rows):raise SystemExit('A nonempty quality-logged pose capture is required.')
    output=safe_new_directory(args.output);controller=RelativePreview()
    origin_raw=None;raw_deltas=[];proposals=[]
    with (output/'proposals.jsonl').open('x') as log:
        for row in rows:
            proposal=controller.update(row['pose_quality'],row['host_payload_received_s'],row['host_processing_finished_s'])
            proposal.update(index=row['index'],stream_elapsed_s=row['stream_elapsed_s'])
            log.write(json.dumps(proposal,allow_nan=False)+'\n');proposals.append(proposal)
            raw=row['pose'].get('translation_m')
            if raw is not None and np.asarray(raw).shape==(3,) and np.isfinite(raw).all():
                if origin_raw is None:origin_raw=np.array(raw)
                raw_deltas.append((np.array(raw)-origin_raw).tolist())
            else:raw_deltas.append([np.nan]*3)
    t=[r['stream_elapsed_s'] for r in rows];raw=np.array(raw_deltas)
    fig,axes=plt.subplots(3,1,figsize=(11,9),sharex=True,constrained_layout=True)
    for axis,name in enumerate('XYZ'):axes[0].plot(t,raw[:,axis],label=name)
    axes[0].set_ylabel('Raw delta (model metres)');axes[0].set_title('Unscreened raw motion; origin = first raw pose. Not controller input.');axes[0].legend()
    axes[1].step(t,[int(r['pose_quality']['position_eligible']) for r in rows],where='post')
    axes[1].set_ylabel('XYZ eligible');axes[1].set_yticks([0,1])
    v=np.array([p['proposed_camera_velocity_m_s'] for p in proposals])
    for axis,name in enumerate('XYZ'):axes[2].plot(t,v[:,axis],label=name)
    axes[2].set_ylabel('Proposed camera m/s');axes[2].set_xlabel('Host elapsed seconds');axes[2].legend()
    for ax in axes:ax.grid(alpha=.2)
    fig.suptitle('OFFLINE ONLY — no aircraft interface; unknown sensor age; camera frame is not room/body frame')
    fig.savefig(output/'relative_preview.png',dpi=150);plt.close(fig)
    summary=dict(scope='Offline diagnostic replay only; no camera or aircraft connection.',frames=len(rows),
                 source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                 status_counts=dict(Counter(p['status'] for p in proposals)),
                 reason_counts=dict(Counter(p['reason'] for p in proposals)),
                 controller_origin_camera_m=controller.origin,raw_origin_camera_m=origin_raw.tolist() if origin_raw is not None else None,
                 origin_limit='Raw plot origin is first raw pose; correction origin is separately first eligible pose. No origin is a verified room/body transform.',
                 parameters=dict(gain_per_s=.4,max_speed_m_s=.1,deadband_m=.03,max_host_age_ms=200,max_gap_s=.25),
                 time_scope='Historical host receipt/processing times replayed; not current or sensor age.',
                 limitations=['No smoothing or prediction.','Every rejected/stale/gap sample produces zero proposal.','Proposal entries describe samples; they are not an asynchronous live watchdog.','Missing periods between samples are not filled or held.','No measurement scale validation, gravity/heading alignment or aircraft control eligibility.'],
                 send_allowed=False,valid_for_control=False)
    (output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'output':str(output),'status_counts':summary['status_counts'],'controller_origin_camera_m':controller.origin},indent=2))


if __name__=='__main__':main()
