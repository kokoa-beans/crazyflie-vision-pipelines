"""Offline candidate comparison: saved original JPEGs and known synthetic corners."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import time

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from webcam_bench.core import Tracker, marker_image
from webcam_bench.corner_probe import ScaleAwareTracker
from webcam_bench.pose import PoseEstimator


def trackers():
    fixed=Tracker();fixed.parameters.cornerRefinementWinSize=2
    fixed.detector=(cv2.aruco.ArucoDetector(fixed.dictionary,fixed.parameters)
                    if hasattr(cv2.aruco,'ArucoDetector') else None)
    return {'legacy':Tracker(),'fixed2':fixed,'scale_aware':ScaleAwareTracker()}


def summary(rows):
    hits=[r for r in rows if r['detected']]
    def describe(key):
        a=[r[key] for r in hits if r.get(key) is not None]
        return {str(q):float(np.percentile(a,q)) for q in (0,50,95,100)} if a else None
    ranges=[r['range_m'] for r in hits if r.get('range_m') is not None]
    return dict(samples=len(rows),detections=len(hits),short_edge_px=describe('short_edge_px'),
                corner_rms_px=describe('corner_rms_px'),translation_error_m=describe('translation_error_m'),
                edge_ratio=describe('edge_ratio'),range_m=describe('range_m'),
                range_population_std_mm=float(np.std(ranges)*1000) if ranges else None,
                offline_processing_ms={str(q):float(np.percentile([r['offline_ms'] for r in rows],q)) for q in (50,95)},
                raw_pose_size_screen_passes=sum(r.get('short_edge_px',0)>=30 for r in hits))


def observe(tracker,image,estimator,truth=None,translation=None):
    start=time.perf_counter();seen=tracker.observe(image);pose=estimator.estimate(seen,(image.shape[1],image.shape[0]))
    result=dict(detected=seen['detected'],offline_ms=(time.perf_counter()-start)*1000,
                corners_px=seen['corners_px'],range_m=pose.get('range_m'),
                refinement=seen.get('corner_refinement'),warnings=pose.get('warnings'))
    if seen['detected']:
        corners=np.array(seen['corners_px']);edges=np.linalg.norm(corners-np.roll(corners,1,axis=0),axis=1)
        result.update(short_edge_px=float(min(edges)),edge_ratio=float(max(edges)/min(edges)))
        if truth is not None:
            result['corner_rms_px']=float(np.sqrt(np.mean(np.sum((corners-truth)**2,axis=1))))
        if translation is not None and pose.get('translation_m') is not None:
            result['translation_error_m']=float(np.linalg.norm(np.array(pose['translation_m'])-translation))
    return result


def synthetic(estimator,size,tilt,phase,quality,blur):
    # Project an actual square with a known pinhole camera; supersample rasterization.
    matrix=estimator.matrix; z=matrix[0,0]*.08/size
    translation=np.array([phase*z/matrix[0,0],phase*z/matrix[1,1],z])
    rotation=np.array([np.pi-.35 if tilt else np.pi,.1 if tilt else 0,.05 if tilt else 0])
    truth=cv2.projectPoints(estimator.objects,rotation,translation,matrix,np.zeros(5))[0].reshape(4,2)
    source=np.float32([[-.5,-.5],[599.5,-.5],[599.5,599.5],[-.5,599.5]])
    transform=cv2.getPerspectiveTransform(source,((truth+.5)*4-.5).astype(np.float32))
    high=cv2.warpPerspective(marker_image(1,600,0),transform,(320*4,240*4),flags=cv2.INTER_LINEAR,borderValue=255)
    image=cv2.resize(high,(320,240),interpolation=cv2.INTER_AREA)
    if blur:
        image=cv2.GaussianBlur(image,(3,3),.5)
    ok,payload=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,quality])
    assert ok
    return cv2.imdecode(payload,cv2.IMREAD_GRAYSCALE),truth,translation


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-prefix',type=Path,required=True)
    args=parser.parse_args();cv2.setNumThreads(1)
    out=Path(str(args.output_prefix)+'.json');plot=Path(str(args.output_prefix)+'.png')
    if out.exists() or plot.exists():
        raise SystemExit('Fresh output prefix required.')
    methods=trackers();calibration=ROOT/'data/iphone-calibration-fit-20261111-015359-refined/calibration.json'
    real_estimator=PoseEstimator(calibration,80,30,2)
    report=dict(scope='Offline synthetic and sparse saved-JPEG comparison; no live capture or aircraft connection.',
                candidate='ScaleAwareTracker v2; legacy live Tracker unchanged; half shortest 4x4+border cell search radius, floor and clamp 2..5. v1 was rejected after medium spread worsened; benchmark data are development/validation data, not an untouched held-out evaluation.',
                limits=['Synthetic rasterization is not a physical camera model validation.',
                        'Saved samples are sparse and cannot establish continuous rate, gaps, reacquisition or host latency.',
                        'Physical ranges remain unknown. No choice of corners is physically verified by low spread or reprojection error.',
                        'No screening relaxation, smoothing, prediction, calibration change or aircraft eligibility.'],
                source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in
                               [ROOT/'webcam_bench/core.py',ROOT/'webcam_bench/corner_probe.py',Path(__file__),calibration]},
                synthetic={},saved={},all_original_sample_hashes_verified=True)
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/'synthetic_calibration.json'
        path.write_text(json.dumps(dict(schema_version='camera-calibration.v1',usable_for_preview=True,
                    image_size=[320,240],camera_matrix=[[420,0,160],[0,420,120],[0,0,1]],
                    distortion_coefficients=[0]*5,camera_settings_label='SYNTHETIC ONLY')))
        estimator=PoseEstimator(path,80,30,2)
        rows={name:[] for name in methods}
        for size in (12,16,20,24,32,48,80,160):
            for tilt in (False,True):
                for phase in (0,.37):
                    for quality in (74,90):
                        for blur in (False,True):
                            image,truth,translation=synthetic(estimator,size,tilt,phase,quality,blur)
                            for name,tracker in methods.items():
                                result=observe(tracker,image,estimator,truth,translation)
                                result.update(size=size,tilt=tilt,phase=phase,quality=quality,blur=blur)
                                rows[name].append(result)
        for name,values in rows.items():
            report['synthetic'][name]=dict(overall=summary(values),
                by_nominal_size={str(s):summary([r for r in values if r['size']==s]) for s in (12,16,20,24,32,48,80,160)},rows=values)
        print('Synthetic comparison complete.',flush=True)
    sessions={label:ROOT/'data/iphone-distance-20261113-011746-088483'/label for label in ('close','medium','far')}
    sessions.update(motion_latest=ROOT/'data/iphone-pose-latest-20261113-004808',motion_old=ROOT/'data/iphone-pose-20261111-221049')
    for label,folder in sessions.items():
        frames=[json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
        rows={name:[] for name in methods}
        hashes={}
        for frame in frames:
            if not frame.get('saved_frame'):
                continue
            path=folder/frame['saved_frame'];payload=path.read_bytes();h=hashlib.sha256(payload).hexdigest()
            if h!=frame['jpeg_sha256']:
                raise ValueError('Original sample hash mismatch: '+str(path))
            hashes[str(path.relative_to(ROOT))]=h
            image=cv2.imdecode(np.frombuffer(payload,np.uint8),cv2.IMREAD_COLOR)
            if image is None or list(image.shape[1::-1])!=frame['source_dimensions']:
                raise ValueError('Original image dimensions differ from log')
            for name,tracker in methods.items():
                result=observe(tracker,image,real_estimator)
                result.update(sample=frame['saved_frame'],time_s=frame['stream_elapsed_s'])
                rows[name].append(result)
        report['saved'][label]=dict(source=str(folder.relative_to(ROOT)),hashes=hashes,
             methods={name:dict(full=summary(values),settled=summary([r for r in values if r['time_s']>=10]),rows=values) for name,values in rows.items()})
        print('Saved comparison complete:',label,flush=True)
    figure,axes=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
    for name in methods:
        sizes=[int(s) for s in report['synthetic'][name]['by_nominal_size']]
        metrics=report['synthetic'][name]['by_nominal_size']
        axes[0].plot(sizes,[metrics[str(s)]['corner_rms_px']['50'] for s in sizes],marker='o',label=name)
        axes[1].plot(sizes,[metrics[str(s)]['corner_rms_px']['95'] for s in sizes],marker='o',label=name)
    for ax,title in zip(axes,['Median corner error','95th percentile corner error']):
        ax.set_xscale('log',base=2);ax.set_xlabel('Synthetic nominal square side, pixels');ax.set_ylabel('Known-corner RMS error, pixels');ax.set_title(title);ax.grid(alpha=.2);ax.legend()
    figure.suptitle('Synthetic pinhole/raster/JPEG benchmark; physical accuracy remains unknown')
    figure.savefig(plot,dpi=140);plt.close(figure)
    out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('Saved:',out,plot,flush=True)


if __name__=='__main__':
    main()
