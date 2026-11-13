"""Offline review of a latest-receiver capture; never opens a camera or radio."""
import argparse
from collections import Counter
import hashlib
import io
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from webcam_bench.pose_quality import PoseQuality, rotation_distance_deg


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stats(values):
    a = np.asarray(values, dtype=float)
    return {str(p): float(np.percentile(a, p)) for p in (0, 50, 95, 99, 100)} if len(a) else None


def outages(rows, available):
    """First bad receipt to next good receipt; endpoints have sampling uncertainty."""
    result, start = [], None
    for i, row in enumerate(rows):
        if not available(row) and start is None:
            start = i
        if available(row) and start is not None:
            result.append(dict(start_s=rows[start]['stream_elapsed_s'],
                               recovered_s=row['stream_elapsed_s'],
                               observed_duration_s=row['stream_elapsed_s']-rows[start]['stream_elapsed_s'],
                               missing_processed_frames=i-start, censored=False))
            start = None
    if start is not None:
        result.append(dict(start_s=rows[start]['stream_elapsed_s'], recovered_s=None,
                           observed_duration_s=rows[-1]['stream_elapsed_s']-rows[start]['stream_elapsed_s'],
                           missing_processed_frames=len(rows)-start, censored=True))
    return sorted(result, key=lambda r: r['observed_duration_s'], reverse=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--output-prefix', type=Path, required=True)
    parser.add_argument('--baseline-review', type=Path)
    parser.add_argument('--operator-report', default='Operator motion/stationarity not specified to this review tool.')
    parser.add_argument('--stationary', action='store_true', help='operator confirms phone and marker fixed throughout')
    args = parser.parse_args()
    session, prefix = args.session, args.output_prefix
    paths = {k: Path(str(prefix)+suffix) for k, suffix in
             [('review', '_review.json'), ('plot', '_diagnostics.png'), ('contact', '_contact_sheet.jpg')]}
    if any(p.exists() for p in paths.values()):
        raise SystemExit('Use a fresh output prefix; existing reports are preserved.')
    summary = json.loads((session/'summary.json').read_text())
    rows = [json.loads(l) for l in (session/'frames.jsonl').read_text().splitlines()]
    if not rows:
        raise SystemExit('No processed rows to review.')
    refs = {}
    for quality in range(1, 101):
        b = io.BytesIO()
        Image.new('RGB', (8, 8)).save(b, format='JPEG', quality=quality)
        refs[quality] = Image.open(io.BytesIO(b.getvalue())).quantization
    samples, failures = [], []
    for row in rows:
        if not row['saved_frame']:
            continue
        p = session/row['saved_frame']
        with Image.open(p) as im:
            im.load()
            matches = [q for q, tables in refs.items() if tables == im.quantization]
            s = dict(path=str(p), time_s=row['stream_elapsed_s'], sha256=digest(p),
                     hash_matches_log=digest(p) == row['jpeg_sha256'], dimensions=list(im.size),
                     reference_JPEG_quality_matches=matches)
            samples.append(s)
            if not s['hash_matches_log'] or s['dimensions'] != row['source_dimensions']:
                failures.append(str(p))
    tracker = PoseQuality()
    replay_mismatches = [r['index'] for r in rows if tracker.update(
        r['pose'], r['host_payload_received_s'], r['host_residence_at_processing_end_ms']) != r['pose_quality']]
    position = lambda r: r['pose_quality']['position_eligible']
    orientation = lambda r: r['pose_quality']['orientation_eligible']
    detected = lambda r: r['marker']['detected']
    steps, selected_steps = [], []
    for a, b in zip(rows, rows[1:]):
        if a['pose'].get('translation_m') is not None and b['pose'].get('translation_m') is not None:
            steps.append(dict(time_s=b['stream_elapsed_s'],
                              xyz_step_m=float(np.linalg.norm(np.array(b['pose']['translation_m'])-a['pose']['translation_m'])),
                              raw_rotation_step_deg=rotation_distance_deg(a['pose']['rotation_vector_rad'], b['pose']['rotation_vector_rad'])))
        if orientation(a) and orientation(b):
            selected_steps.append(rotation_distance_deg(a['pose_quality']['orientation_candidate']['rotation_vector_rad'],
                                                        b['pose_quality']['orientation_candidate']['rotation_vector_rad']))
    intervals = []
    for start in range(0, int(rows[-1]['stream_elapsed_s'])+1, 5):
        group = [r for r in rows if start <= r['stream_elapsed_s'] < start+5]
        intervals.append(dict(start_s=start, end_s=min(start+5, rows[-1]['stream_elapsed_s']), frames=len(group),
                              detected=sum(detected(r) for r in group), position_eligible=sum(position(r) for r in group),
                              orientation_eligible=sum(orientation(r) for r in group),
                              detected_short_edge_px=stats([r['marker']['min_edge_px'] for r in group if detected(r)])))
    captures = [r['capture_index'] for r in rows]
    skipped_between = sum(b-a-1 for a, b in zip(captures, captures[1:]))
    accounting = dict(received=summary['capture_received_frames'], taken=summary['capture_taken_frames'],
                      superseded=summary['capture_superseded_frames'], pending=summary['capture_pending_frames'])
    baseline = json.loads(args.baseline_review.read_text()) if args.baseline_review else None
    comparison = None
    if baseline:
        comparison = dict(
            source=str(args.baseline_review), sha256=digest(args.baseline_review),
            baseline_receiver='old sequential', baseline_processed_fps=baseline['metadata']['processed_receive_fps'],
            current_processed_fps=summary['processed_fps'], current_capture_received_fps=summary['capture_received_fps'],
            baseline_detection_fraction=baseline['marker_detection_fraction'],
            current_detection_fraction=summary['marker_unique_detection_fraction'],
            baseline_saved_JPEG_quality_counts=baseline['metadata']['saved_sample_reference_JPEG_quality_counts'],
            current_saved_JPEG_quality_counts=dict(Counter(str(s['reference_JPEG_quality_matches'][0])
                if len(s['reference_JPEG_quality_matches'])==1 else 'unknown' for s in samples)),
            interpretation='Different motions, marker sizes, sessions and JPEG quality: not a controlled causal comparison. Processing FPS did not improve; continuous receipt is now measured independently. Baseline host queue/end residence were not measured.')
    report = dict(
        source_session=str(session), scope='Offline review of user-run hand-carried paper capture; no aircraft interface.',
        operator_report=args.operator_report, stationary_confirmed=args.stationary,
        stationary_jitter=None, stationary_jitter_reason=('Computed separately in the three-position comparison; this per-run tool reports steps only.' if args.stationary else 'No confirmed stationary interval supplied to this review; motion and estimation changes cannot be separated.'),
        provenance={str(p): digest(p) for p in [session/'summary.json', session/'frames.jsonl', session/'host_rejections.jsonl',
                    Path(__file__), *[Path('webcam_bench')/n for n in ['latest.py','usb.py','pose.py','pose_quality.py']]]},
        summary=summary, samples=samples, sample_verification_failures=failures, comparison=comparison,
        sample_quality_counts=dict(Counter(str(s['reference_JPEG_quality_matches']) for s in samples)),
        JPEG_quality_interpretation='Exact match to reference encoder quantization tables, not a phone UI readback or proof of native sensor resolution.',
        accounting=accounting, accounting_conserved=accounting['received']==sum(accounting[k] for k in ['taken','superseded','pending']),
        processed_rows_match_summary=len(rows)==summary['frames'], taken_equals_processed=accounting['taken']==len(rows),
        processed_indices_contiguous=[r['index'] for r in rows]==list(range(len(rows))),
        capture_indices_strictly_increasing=all(b>a for a,b in zip(captures,captures[1:])),
        capture_index_gaps=dict(skipped_between_processed=skipped_between, before_first=captures[0],
                                after_last=accounting['received']-1-captures[-1]),
        host_rejection_rows=len((session/'host_rejections.jsonl').read_text().splitlines()),
        quality_replay_mismatched_indices=replay_mismatches,
        position_status_counts=dict(Counter(r['pose_quality']['position_status'] for r in rows)),
        orientation_status_counts=dict(Counter(r['pose_quality']['orientation_status'] for r in rows)),
        quality_reasons=dict(Counter(reason for r in rows for reason in r['pose_quality']['reasons'])),
        raw_warning_counts=dict(Counter(reason for r in rows for reason in r['pose'].get('warnings', []))),
        marker_loss_intervals=outages(rows, detected), position_unavailable_intervals=outages(rows, position),
        orientation_unavailable_intervals=outages(rows, orientation),
        position_acquisitions=sum(position(r) and (i==0 or not position(rows[i-1])) for i,r in enumerate(rows)),
        interval_definition='First unavailable processed receipt to next available receipt; not exposure-time or exact physical cover duration.',
        detected_short_edge_px=stats([r['marker']['min_edge_px'] for r in rows if detected(r)]),
        host_queue_ms=stats([r['host_queue_age_ms'] for r in rows]),
        processing_end_host_residence_ms=stats([r['host_residence_at_processing_end_ms'] for r in rows]),
        raw_adjacent_translation_step_m=stats([s['xyz_step_m'] for s in steps]),
        raw_adjacent_rotation_step_deg=stats([s['raw_rotation_step_deg'] for s in steps]),
        selected_adjacent_rotation_step_deg=stats(selected_steps),
        largest_raw_steps=sorted(steps,key=lambda s:s['xyz_step_m'],reverse=True)[:10],
        step_interpretation='Mixes real movement/rotation and estimate changes; not position/orientation accuracy or stationary jitter.',
        intervals=intervals, metric_accuracy_validated=False, camera_end_to_end_latency_ms=None, flight_ready=False,
        artifacts={k:str(p) for k,p in paths.items()})
    t = [r['stream_elapsed_s'] for r in rows]
    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True, constrained_layout=True)
    axes[0].plot(t, [r['marker']['min_edge_px'] if detected(r) else np.nan for r in rows], label='Detected short edge')
    axes[0].axhline(30, color='red', ls='--', label='Position size screen')
    axes[0].set_ylabel('Marker pixels'); axes[0].legend()
    xyz = np.array([r['pose'].get('translation_m') or [np.nan]*3 for r in rows])
    for i, name in enumerate('XYZ'):
        axes[1].plot(t, xyz[:,i], label=name, alpha=.8)
    axes[1].set_ylabel('Raw camera metres'); axes[1].legend()
    for field,label in [('host_queue_age_ms','Host queue'),('host_residence_at_processing_end_ms','Host residence at processing end')]:
        axes[2].plot(t,[r[field] for r in rows],label=label)
    axes[2].axhline(200,color='red',ls='--'); axes[2].set_ylabel('Host ms'); axes[2].legend()
    axes[3].step(t,[int(position(r)) for r in rows],where='post',label='XYZ display eligible')
    axes[3].step(t,[int(orientation(r))*.8 for r in rows],where='post',label='Orientation display eligible',alpha=.8)
    axes[3].set_ylabel('Diagnostic eligibility'); axes[3].set_xlabel('Host receipt seconds from first processed JPEG'); axes[3].legend()
    fig.suptitle(session.name+(' | operator-confirmed stationary' if args.stationary else ' | stationary interval not specified'))
    for ax in axes:
        ax.grid(alpha=.2)
    fig.savefig(paths['plot'],dpi=130); plt.close(fig)
    # Sparse original images plus derived marker crops; originals remain untouched.
    chosen = np.unique(np.linspace(0,len(samples)-1,min(16,len(samples))).astype(int))
    sheet = Image.new('RGB',(1280, len(range(0,len(chosen),4))*310),'#202020')
    draw = ImageDraw.Draw(sheet)
    for i, n in enumerate(chosen):
        sample=samples[n]; row=next(r for r in rows if str(session/str(r['saved_frame']))==sample['path'])
        x,y=(i%4)*320,(i//4)*310
        with Image.open(sample['path']) as im:
            thumb=im.copy(); thumb.thumbnail((316,178)); sheet.paste(thumb,(x,y+22))
            if detected(row):
                corners=np.asarray(row['marker']['corners_px']); lo=corners.min(0)-15; hi=corners.max(0)+15
                crop=im.crop((int(max(0,lo[0])),int(max(0,lo[1])),int(min(im.width,hi[0])),int(min(im.height,hi[1]))))
                crop.thumbnail((150,100)); sheet.paste(crop,(x,y+202))
        draw.text((x+3,y+3),f"t={sample['time_s']:.1f}s Q={sample['reference_JPEG_quality_matches']}",fill='white')
        draw.text((x+154,y+214),f"XYZ: {position(row)}\nRot: {orientation(row)}",fill='white')
    sheet.save(paths['contact'],quality=90)
    paths['review'].write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:str(v) for k,v in paths.items()},indent=2))
    if failures or replay_mismatches or not report['accounting_conserved']:
        raise SystemExit('Review found verification failures; inspect JSON.')


if __name__ == '__main__':
    main()
