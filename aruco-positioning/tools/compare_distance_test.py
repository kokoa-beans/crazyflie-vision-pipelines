"""Offline three-position availability/spread review and saved-image detector probe."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from webcam_bench.core import dictionary
from webcam_bench.pose import PoseEstimator
from review_latest_pose import stats, outages


def spread(rows, accepted=False):
    xyz = np.array([r['pose_quality']['translation_m'] if accepted else r['pose']['translation_m']
                    for r in rows if (r['pose_quality']['position_eligible'] if accepted else r['pose'].get('translation_m') is not None)])
    if not len(xyz):
        return None
    ranges=np.linalg.norm(xyz,axis=1)
    return dict(count=len(xyz), median_xyz_m=np.median(xyz,axis=0).tolist(),
                xyz_population_std_mm=(np.std(xyz,axis=0)*1000).tolist(),
                deviation_from_median_xyz_p95_mm=float(np.percentile(np.linalg.norm(xyz-np.median(xyz,axis=0),axis=1),95)*1000),
                median_estimated_range_m=float(np.median(ranges)),
                range_population_std_mm=float(np.std(ranges)*1000), range_estimate_m=stats(ranges))


def window(rows):
    n=len(rows)
    hits=[r for r in rows if r['marker']['detected']]
    times=[r['stream_elapsed_s'] for r in hits]
    bounds=([rows[0]['stream_elapsed_s']]+times+[rows[-1]['stream_elapsed_s']]) if rows else []
    gaps=[b-a for a,b in zip(bounds,bounds[1:])]
    return dict(frames=n, start_s=rows[0]['stream_elapsed_s'] if n else None,
                end_s=rows[-1]['stream_elapsed_s'] if n else None, detections=len(hits),
                detection_fraction=len(hits)/n if n else None,
                raw_XYZ_frames=sum(r['pose'].get('translation_m') is not None for r in rows),
                XYZ_accepted_frames=sum(r['pose_quality']['position_eligible'] for r in rows),
                XYZ_accepted_fraction=sum(r['pose_quality']['position_eligible'] for r in rows)/n if n else None,
                orientation_accepted_frames=sum(r['pose_quality']['orientation_eligible'] for r in rows),
                reasons=dict(Counter(k for r in rows for k in r['pose_quality']['reasons'])),
                detected_short_edge_px=stats([r['marker']['min_edge_px'] for r in hits]),
                detected_max_to_min_edge_ratio=stats([max(np.linalg.norm(np.roll(np.asarray(r['marker']['corners_px']),1,axis=0)-r['marker']['corners_px'],axis=1))/r['marker']['min_edge_px'] for r in hits]),
                max_detection_gap_including_boundaries_s=max(gaps) if gaps else None,
                position_unavailable_intervals=outages(rows,lambda r:r['pose_quality']['position_eligible']),
                raw_pose_spread=spread(rows), accepted_pose_spread=spread(rows,True))


def probe(rows, folder, estimator):
    results={}
    for name,scale,refine,size in [('native_default',1,cv2.aruco.CORNER_REFINE_SUBPIX,5),
                                   ('native_small_window',1,cv2.aruco.CORNER_REFINE_SUBPIX,2),
                                   ('native_no_refinement',1,cv2.aruco.CORNER_REFINE_NONE,5),
                                   ('upscale2_subpixel',2,cv2.aruco.CORNER_REFINE_SUBPIX,5)]:
        observations=[]
        for row in rows:
            if not row['saved_frame']:
                continue
            image=cv2.imread(str(folder/row['saved_frame']),cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ValueError('Cannot decode saved sample')
            par=cv2.aruco.DetectorParameters_create()
            par.cornerRefinementMethod=refine; par.cornerRefinementWinSize=size
            target=cv2.resize(image,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC) if scale!=1 else image
            corners,ids,_=cv2.aruco.detectMarkers(target,dictionary(),parameters=par)
            indices=[] if ids is None else [i for i,v in enumerate(ids.flatten()) if v==1]
            result=dict(time_s=row['stream_elapsed_s'], sample=row['saved_frame'], unique_detection=len(indices)==1)
            if len(indices)==1:
                points=np.asarray(corners[indices[0]],float).reshape(4,2)/scale
                edge=np.linalg.norm(points-np.roll(points,1,axis=0),axis=1)
                pose=estimator.estimate({'target_count':1,'corners_px':points.tolist(),'min_edge_px':float(min(edge))},image.shape[::-1])
                result.update(short_edge_original_px=float(min(edge)),edge_ratio=float(max(edge)/min(edge)),
                              raw_xyz_m=pose.get('translation_m'),raw_range_m=pose.get('range_m'),
                              reprojection_rms_px=pose.get('reprojection_rms_px'),warnings=pose.get('warnings'))
            observations.append(result)
        detected=[o for o in observations if o['unique_detection']]
        results[name]=dict(sample_count=len(observations),detections=len(detected),
                           short_edge_original_px=stats([o['short_edge_original_px'] for o in detected]),
                           edge_ratio=stats([o['edge_ratio'] for o in detected]),
                           raw_range_m=stats([o['raw_range_m'] for o in detected if o['raw_range_m'] is not None]),
                           rows=observations)
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,required=True)
    parser.add_argument('--output-prefix',type=Path,required=True)
    parser.add_argument('--confirmed-stationary',action='store_true',help='supplemental operator confirmation for all three trials')
    args=parser.parse_args(); cv2.setNumThreads(1)
    output=Path(str(args.output_prefix)+'_comparison.json'); plot=Path(str(args.output_prefix)+'_comparison.png')
    if output.exists() or plot.exists():
        raise SystemExit('Choose a fresh output prefix.')
    plan_path=args.session/'test_plan.json'; plan=json.loads(plan_path.read_text())
    estimator=PoseEstimator(plan['calibration'],80,30,2)
    report=dict(source=str(args.session), scope='Offline saved capture analysis only; no stream, GUI or aircraft connection.',
                operator_confirmation=dict(all_stationary=args.confirmed_stationary,
                  provenance='Operator confirmed both medium and far fixed throughout in follow-up; close confirmed in original plan.',
                  distances='Physical distances unknown; user will keep labels consistent; reliable operation through medium is the target.'),
                accuracy_limit='No ground-truth distances or XYZ. Spread is repeatability, never accuracy. Small-marker pose can be consistently biased.',
                probe_limit='Sparse original JPEG samples only. Detector variants are offline hypotheses; no live source, screening or calibration changed. Upscaled coordinates mapped back to original pixels; upscaling adds no sensor detail.',
                original_plan_sha256=hashlib.sha256(plan_path.read_bytes()).hexdigest(),trials={})
    figure,axes=plt.subplots(3,1,figsize=(11,10),constrained_layout=True)
    for trial in plan['trials']:
        label=trial['label']; folder=args.session/label
        rows=[json.loads(l) for l in (folder/'frames.jsonl').read_text().splitlines()]
        summary=json.loads((folder/'summary.json').read_text())
        settled=[r for r in rows if r['stream_elapsed_s']>=10]
        result=dict(stationary_confirmed=args.confirmed_stationary or trial['stationary_confirmed'],
                    measured_range_m=trial['measured_range_m'],full=window(rows),settled=window(settled),
                    capture_received_fps=summary['capture_received_fps'],processed_fps=summary['processed_fps'],
                    host_residence_p95_ms=summary['host_residence_at_processing_end_p95_ms'],
                    original_frame_log_sha256=hashlib.sha256((folder/'frames.jsonl').read_bytes()).hexdigest(),
                    saved_image_probe=probe(rows,folder,estimator))
        report['trials'][label]=result
        times=[r['stream_elapsed_s'] for r in rows]
        axes[0].plot(times,[r['marker']['min_edge_px'] if r['marker']['detected'] else np.nan for r in rows],label=label)
        axes[1].plot(times,[r['pose'].get('range_m',np.nan) for r in rows],label=label)
        print(label,json.dumps({k:result['settled'][k] for k in ['frames','detections','XYZ_accepted_frames','detected_short_edge_px','raw_pose_spread']},indent=2))
    axes[0].axhline(30,color='red',ls='--',label='Current size screen'); axes[0].set_ylabel('Shortest detected edge, px')
    axes[1].set_ylabel('Raw ESTIMATED slant range, m')
    for ax in axes[:2]:
        ax.axvline(10,color='gray',ls=':');ax.set_xlabel('Host receipt elapsed seconds');ax.legend();ax.grid(alpha=.2)
    labels=list(report['trials']); x=np.arange(3)
    axes[2].bar(x-.18,[report['trials'][s]['settled']['detection_fraction']*100 for s in labels],.36,label='Marker detected')
    axes[2].bar(x+.18,[report['trials'][s]['settled']['XYZ_accepted_fraction']*100 for s in labels],.36,label='XYZ accepted')
    axes[2].set_xticks(x,labels);axes[2].set_ylim(0,105);axes[2].set_ylabel('Settled processed frames, %');axes[2].legend()
    figure.suptitle('Stationary close / medium / far | actual distances unknown | no accuracy validation')
    figure.savefig(plot,dpi=130);plt.close(figure)
    report['artifacts']={'comparison':str(output),'plot':str(plot)}
    output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('Saved:',output,plot)


if __name__=='__main__':
    main()
