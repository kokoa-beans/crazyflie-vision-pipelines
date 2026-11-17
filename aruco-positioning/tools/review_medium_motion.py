"""Offline review/export of five medium-motion clips. No capture or aircraft API."""
import argparse
from collections import Counter
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from webcam_bench.files import safe_new_directory
from webcam_bench.pose_quality import PoseQuality
from webcam_bench.relative_preview import RelativePreview
from review_latest_pose import outages


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def describe(values):
    return {str(q):float(np.percentile(values,q)) for q in (0,50,95,100)} if len(values) else None


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--public-json',type=Path)
    parser.add_argument('--cover-duration-s',type=float,help='operator-reported approximate cover duration, not measured recovery latency')
    parser.add_argument('--return-note',default='Exact repeated marker-center/facing position not confirmed.')
    args=parser.parse_args()
    if args.public_json and args.public_json.exists():raise SystemExit('Use a fresh public summary filename.')
    source=args.session
    plan=json.loads((source/'test_plan.json').read_text())
    output=safe_new_directory(args.output)
    report=dict(schema_version='medium-motion-review.v1',experiment=source.name,
                scope='Physical user-run medium clips; full-clip processed-frame denominators, including startup.',
                source_sha256={'test_plan.json':sha(source/'test_plan.json')},
                operator_followup={'cover_duration_s_approx':args.cover_duration_s,'cover_confirmation':'Operator-reported approximate duration supplied to review; not an exposure timestamp.',
                                   'return':args.return_note},
                screening_changed=False,coordinate_or_metric_accuracy_validated=False,flight_ready=False,trials=[])
    private=dict(raw_stationary_medians_camera_m={})
    for trial in plan['trials']:
        label=trial['label'];folder=source/label
        summary=json.loads((folder/'summary.json').read_text())
        for filename in ('summary.json','frames.jsonl','host_rejections.jsonl'):
            report['source_sha256'][label+'/'+filename]=sha(folder/filename)
        rows=[json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
        if not rows:raise ValueError('Empty capture: '+label)
        conserved=summary['capture_received_frames']==sum(summary[k] for k in ('capture_taken_frames','capture_superseded_frames','capture_pending_frames'))
        if not conserved or len(rows)!=summary['frames'] or summary['capture_taken_frames']!=len(rows):
            raise ValueError('Receiver accounting/row count mismatch: '+label)
        quality=PoseQuality();controller=RelativePreview();mismatches=[];preview=[];samples=[]
        for row in rows:
            if quality.update(row['pose'],row['host_payload_received_s'],row['host_residence_at_processing_end_ms'])!=row['pose_quality']:
                mismatches.append(row['index'])
            preview.append(controller.update(row['pose_quality'],row['host_payload_received_s'],row['host_processing_finished_s']))
            if row.get('saved_frame'):
                path=folder/row['saved_frame']
                if sha(path)!=row['jpeg_sha256']:raise ValueError('JPEG hash differs: '+str(path))
                with Image.open(path) as im:
                    im.load()
                    if list(im.size)!=row['source_dimensions']:raise ValueError('JPEG dimensions differ')
                samples.append(row['saved_frame'])
        assert not mismatches,(label,mismatches)
        assert len(rows)==summary['frames']==summary['capture_taken_frames']
        assert [r['index'] for r in rows]==list(range(len(rows)))
        assert all(b['capture_index']>a['capture_index'] for a,b in zip(rows,rows[1:]))
        assert summary['capture_received_frames']==summary['capture_taken_frames']+summary['capture_superseded_frames']+summary['capture_pending_frames']
        assert summary['marker_corner_mode']=='scale-aware-v2'
        assert summary['pose_configuration']['min_edge_px']==30
        assert not any(p['send_allowed'] or p['valid_for_control'] for p in preview)
        for name in ['summary.json','frames.jsonl','host_rejections.jsonl']:
            report['source_sha256'][label+'/'+name]=sha(folder/name)
        hits=[r for r in rows if r['pose'].get('translation_m') is not None]
        result=dict(label=label,frames=len(rows),detected=sum(r['marker']['detected'] for r in rows),
                    raw_XYZ_frames=sum(r['pose'].get('translation_m') is not None for r in rows),
                    raw_xyz_frames=len(hits),xyz_accepted=sum(r['pose_quality']['position_eligible'] for r in rows),
                    orientation_accepted=sum(r['pose_quality']['orientation_eligible'] for r in rows),
                    quality_reasons=dict(Counter(reason for r in rows for reason in r['pose_quality']['reasons'])),
                    shortest_edge_px=describe([r['marker']['min_edge_px'] for r in hits]),
                    loss_intervals=outages(rows,lambda r:r['marker']['detected']),
                    capture_fps=summary['capture_received_fps'],processed_fps=summary['processed_fps'],
                    host_queue_p95_ms=summary['host_queue_age_p95_ms'],host_residence_p95_ms=summary['host_residence_at_processing_end_p95_ms'],
                    host_residence_max_ms=max(r['host_residence_at_processing_end_ms'] for r in rows),
                    receiver_error=summary['capture_error'],status=summary['status'],host_rejections=summary['host_stale_frames_skipped'],
                    original_samples_verified=len(samples),quality_replay_mismatches=0,
                    frame_accounting_conserved=conserved,preview_counts=dict(Counter(p['status'] for p in preview)),
                    preview_origin_acquired=controller.origin is not None,stationary_confirmed=trial.get('stationary_confirmed'),
                    ready_confirmed=trial['operator_ready_confirmed'],
                    seconds_from_ready_to_capture_initialization=(datetime.fromisoformat(summary['created_utc'])-datetime.fromisoformat(trial['ready_utc'])).total_seconds())
        if trial.get('stationary_confirmed'):
            settled=[r for r in hits if r['stream_elapsed_s']>=10]
            xyz=np.array([r['pose']['translation_m'] for r in settled])
            if len(xyz):
                private['raw_stationary_medians_camera_m'][label]=np.median(xyz,axis=0).tolist()
                result['stationary_settled']=dict(detected_frames=len(xyz),
                  xyz_population_std_mm=(np.std(xyz,axis=0)*1000).tolist(),
                  range_population_std_mm=float(np.std(np.linalg.norm(xyz,axis=1))*1000),
                  interpretation='Raw estimate spread with operator holding still; possible hand motion included, not absolute accuracy.')
        report['trials'].append(result)
    med=private['raw_stationary_medians_camera_m']
    if all(label in med for label in ('still','return_still')):
        report['between_still_clips_raw_median_separation_m']=float(np.linalg.norm(np.array(med['still'])-med['return_still']))
    report['limits']=['Physical displacement and exact repeated marker-center/orientation were not measured; median separation is not a measured return error.',
                     'Observed detection gaps can overlap operator-reported cover; exact exposure/uncover/recovery latency is unknown.',
                     'Every clip restarts stream and quality history. Do not treat inter-clip time as continuous tracking.',
                     'All raw XYZ were screened out; raw continuity does not establish position accuracy or aircraft readiness.',
                     'Private images, raw frame logs, coordinates and derived contact sheets remain local.']
    private['public_summary']=report
    (output/'review.json').write_text(json.dumps(private,indent=2,allow_nan=False)+'\n')
    if args.public_json:args.public_json.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    fig,ax=plt.subplots(figsize=(10,5.5));fig.subplots_adjust(top=.78,bottom=.25,left=.09,right=.98)
    fig.text(.09,.94,'Medium tracking: physical movement checks',fontsize=17,weight='bold')
    fig.text(.09,.86,source.name+' • full clips including startup',fontsize=9)
    for offset,key,color,name in [(-.18,'detected','#087f8c','Detected / raw XYZ'),(.18,'xyz_accepted','#d97706','XYZ accepted')]:
        for i,r in enumerate(report['trials']):
            value=100*r[key]/r['frames'];ax.bar(i+offset,value,width=.34,color=color,label=name if i==0 else None)
            ax.text(i+offset,value+2,f"{r[key]}/{r['frames']}\n{value:.1f}%",ha='center',fontsize=9)
    ax.set_xticks(range(5),['Still','Movement','Tilt / rotation','Return still','Cover / recovery'])
    ax.set_ylabel('Processed frames (%)');ax.set_ylim(0,120);ax.set_yticks([0,25,50,75,100]);ax.legend(frameon=False)
    ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True);ax.spines[['top','right']].set_visible(False)
    fig.text(.09,.065,'XYZ acceptance is diagnostic screening, not metric accuracy.\nThe cover/recovery clip includes deliberate cover; exact uncover/recovery timing remains unknown.',fontsize=10)
    fig.savefig(output/'availability.png',dpi=170);plt.close(fig)
    print(json.dumps({'trials':[{k:r[k] for k in ['label','frames','detected','xyz_accepted','original_samples_verified','preview_counts']} for r in report['trials']],
                      'return_median_difference_is_not_ground_truth_error':report.get('between_still_clips_raw_median_separation_m')},indent=2))


if __name__=='__main__':main()
