"""Render README figures solely from committed aggregate numerical evidence."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/'docs/evidence'
OUTPUT=ROOT/'docs/figures'
TEAL='#087f8c'
ORANGE='#d97706'
INK='#172b4d'


def load(name):
    return json.loads((DATA/name).read_text())


def save(fig,name):
    OUTPUT.mkdir(exist_ok=True)
    fig.savefig(OUTPUT/(name+'.png'),dpi=180,facecolor=fig.get_facecolor())
    fig.savefig(OUTPUT/(name+'.svg'),metadata={'Date':None},facecolor=fig.get_facecolor())
    plt.close(fig)


def style(ax):
    ax.spines[['top','right']].set_visible(False)
    ax.spines[['bottom','left']].set_color('#cbd5e1')
    ax.tick_params(colors=INK)
    ax.set_axisbelow(True)


def render_detector_replay(data):
    rows = data['rows']
    y = [3.5, 2.5, 1, 0]
    colors = [ORANGE if row['mode'] == 'Legacy' else TEAL for row in rows]
    fig, (timing, coverage) = plt.subplots(1, 2, figsize=(10.7, 4.6), sharey=True)
    fig.subplots_adjust(top=.73, bottom=.23, left=.25, right=.97, wspace=.27)
    fig.text(.045, .94, 'Fast ArUco detector replay', fontsize=18, weight='bold')
    fig.text(.045, .865, 'Same saved JPEGs in both modes  •  87 motion-sweep and 34 alignment frames')
    fig.text(.045, .065, 'Single-thread offline replay. The sweep images were used during tuning.\n'
             'Passing geometry checks measures frame availability. Physical position accuracy is unknown.', fontsize=10)

    median_ms = [row['median_decode_and_pose_ms'] for row in rows]
    timing.barh(y, median_ms, height=.58, color=colors)
    timing.set_yticks(y, [f"{row['dataset']} · {row['mode']}" for row in rows])
    timing.set(xlim=(0, 108), xlabel='Median decode + pose (ms)')
    timing.set_title('Processing time', loc='left', pad=10)
    for level, duration in zip(y, median_ms):
        timing.text(duration + 2, level, str(duration), va='center')

    rates = [100 * row['passed_position_geometry'] / row['frames'] for row in rows]
    coverage.barh(y, rates, height=.58, color=colors)
    coverage.set(xlim=(0, 108), xticks=[0, 25, 50, 75, 100], xlabel='Frames passing geometry (%)')
    coverage.set_title('Usable position geometry', loc='left', pad=10)
    for level, rate, row in zip(y, rates, rows):
        coverage.text(rate - 3, level, f"{row['passed_position_geometry']}/{row['frames']}",
                      ha='right', va='center', color='white', weight='bold')
    for ax in (timing, coverage):
        ax.grid(axis='x', alpha=.18)
        style(ax)
    save(fig, 'aruco_detector_replay')


def render_position_agreement(data):
    position = data['position_agreement']
    fig, panels = plt.subplots(1, 3, figsize=(10.7, 4.7))
    fig.subplots_adjust(top=.70, bottom=.26, left=.11, right=.97, wspace=.33)
    fig.text(.045, .94, 'ArUco camera and onboard position agreement', fontsize=18, weight='bold')
    fig.text(.045, .865, f"{data['recorded_local_date']}  •  Hand-carried, zero motor output  •  {position['paired_samples']} matched readings")
    fig.supxlabel('Camera position relative to START (cm)', y=.155, fontsize=11)
    fig.supylabel('Onboard position (cm)', x=.04, y=.48, fontsize=11)
    fig.text(.045, .047, f"Each dot shows two medians from {position['samples_per_bin']} pairs grouped by camera position.\n"
             'The dashed line marks equal readings. Axis limits vary by panel. Absolute position accuracy is unknown.', fontsize=10)

    for ax, (label, group) in zip(panels, position['axes'].items()):
        points = np.array([[row['camera_median_mm'], row['onboard_median_mm']] for row in group['bins']]) / 10
        low, high = points.min(), points.max()
        padding = .12 * (high - low)
        limits = (low - padding, high + padding)
        ax.plot(limits, limits, ls='--', lw=1.25, color='#64748b')
        ax.scatter(*points.T, color=TEAL, edgecolor='white', s=54, zorder=3)
        ax.set(xlim=limits, ylim=limits, aspect='equal')
        error = group['median_absolute_pair_difference_mm']
        ax.set_title(f'{label} axis\n{error:.1f} mm median absolute difference', fontsize=11, linespacing=1.45)
        ax.grid(alpha=.18)
        style(ax)
    save(fig, 'aruco_position_agreement')


def render_stop_checks(data):
    runs = data['stop_checks']['runs']
    levels = np.arange(len(runs))[::-1]
    fig, ax = plt.subplots(figsize=(10.7, 4.5))
    fig.subplots_adjust(top=.72, bottom=.26, left=.25, right=.97)
    fig.text(.045, .94, 'Time to observe zero motor output and supervisor lock', fontsize=17, weight='bold')
    fig.text(.045, .865, f"{data['recorded_local_date']}  •  One hand-held run per stop mode  •  Propellers attached")
    fig.text(.045, .064, 'Times use laptop observations and include telemetry sampling and return delay.\n'
             'The dashed orange segment shows the gap before the host requested a tracking-loss cutoff.', fontsize=10)
    ax.axvline(0, color='#94a3b8', linestyle=':', lw=1.2)
    for level, run in zip(levels, runs):
        elapsed = run['report_elapsed_ms']
        ax.hlines(level, 0, elapsed, color=TEAL, linewidth=3, alpha=.65)
        ax.scatter(0, level, s=52, color='white', edgecolor=TEAL, linewidth=1.7, zorder=3)
        ax.scatter(elapsed, level, s=54, color=TEAL, zorder=3)
        ax.text(elapsed + 27, level, f'{elapsed:,} ms', va='center', weight='bold')
        if 'last_usable_position_before_trigger_ms' in run:
            last_pose = -run['last_usable_position_before_trigger_ms']
            ax.hlines(level, last_pose, 0, color=ORANGE, linestyles='--', linewidth=1.7)
            ax.scatter(last_pose, level, s=41, color=ORANGE, zorder=3)
            ax.text(last_pose, level + .20, f'Last usable position\n{last_pose:,} ms', ha='left', va='bottom', fontsize=9)
    ax.set_yticks(levels, [f"{run['label']}\n{run['trigger']}" for run in runs])
    ax.set(xlim=(-590, 1280), ylim=(-.55, 2.55), xlabel='Time relative to each trigger (ms)')
    ax.tick_params(axis='y', length=0, pad=12)
    ax.grid(axis='x', alpha=.18)
    style(ax)
    save(fig, 'aruco_stop_checks')


def main():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.titlesize':13,
                         'axes.labelcolor':INK,'text.color':INK,'axes.titlecolor':INK,
                         'figure.facecolor':'#f8fafc','axes.facecolor':'#ffffff',
                         'svg.fonttype':'none','svg.hashsalt':'crazyflie-vision-evidence-v1'})
    data=load('aruco_distance.json');rows=data['trials'];x=np.arange(len(rows))
    fig,ax=plt.subplots(figsize=(9.6,5.4));fig.subplots_adjust(top=.77,bottom=.23,left=.09,right=.98)
    fig.text(.09,.93,'ArUco availability by fixed reference position',fontsize=18,weight='bold')
    fig.text(.09,.86,'Physical stationary captures • after the first 10 seconds • 2026-11-13',fontsize=11)
    for offset,key,label,color in [(-.18,'detected','Detected / raw XYZ',TEAL),(.18,'xyz_accepted','XYZ accepted',ORANGE)]:
        rates=[100*r[key]/r['frames'] for r in rows]
        ax.bar(x+offset,rates,width=.34,color=color,edgecolor='none',label=label)
        for i,(r,value) in enumerate(zip(rows,rates)):
            ax.text(i+offset,value+2.5,f"{r[key]}/{r['frames']}\n{value:.1f}%",ha='center',va='bottom',fontsize=10)
    ax.set_xticks(x,[r['label'].title() for r in rows]);ax.set_ylim(0,120)
    ax.set_yticks([0,25,50,75,100]);ax.set_ylabel('Settled processed frames (%)');ax.grid(axis='y',alpha=.18)
    ax.legend(loc='upper right',frameon=False);style(ax)
    fig.text(.09,.08,'Close/medium/far are consistent locations; their physical distances were not measured.\nAcceptance is diagnostic screening, not XYZ accuracy. Far had no detections.',fontsize=10)
    save(fig,'aruco_availability')

    data=load('corner_benchmark.json')
    fig,ax=plt.subplots(figsize=(9.6,5.4));fig.subplots_adjust(top=.77,bottom=.25,left=.10,right=.98)
    fig.text(.10,.93,'Small-marker corner refinement',fontsize=18,weight='bold')
    fig.text(.10,.86,'Synthetic known-corner benchmark • detected cases only • no physical accuracy claim',fontsize=10.5)
    for name,label,color,marker in [('legacy','Original detector',ORANGE,'o'),('scale_aware','Candidate v2',TEAL,'s')]:
        rows=data['methods'][name]
        ax.plot([r['nominal_edge_px'] for r in rows],[r['median_corner_rms_px'] for r in rows],color=color,marker=marker,lw=2,label=label)
    ax.set_xscale('log',base=2);ax.set_xticks([12,16,24,32,48,80,160],['12','16','24','32','48','80','160'])
    ax.set_xlabel('Nominal marker side (pixels)');ax.set_ylabel('Median corner RMS error (pixels)')
    ax.grid(alpha=.18);ax.legend(frameon=False);style(ax)
    fig.text(.10,.075,'128 cases per method; 119 detected per method. The candidate is worse at some intermediate sizes.\nDevelopment data were reused; this is not an untouched hold-out or a live tracking-rate test.',fontsize=10)
    save(fig,'corner_refinement')

    data=load('aideck_validation.json');live=data['live_camera_retry'];boots=data['fixed_input_cold_boots']
    fig,axes=plt.subplots(1,2,figsize=(11.6,5.6),gridspec_kw={'width_ratios':[1,1.55]})
    fig.subplots_adjust(top=.74,bottom=.27,wspace=.55,left=.08,right=.97)
    fig.text(.08,.94,'GAP8 measurements from physical diagnostics',fontsize=18,weight='bold')
    fig.text(.08,.87,'Recorded 2026-11-08 • numerical parity and timing • no physical flight',fontsize=11)
    ax=axes[0];values=[b['inference_ms'] for b in boots]
    ax.bar(np.arange(3),values,color=TEAL,edgecolor='none',width=.55)
    for i,(boot,value) in enumerate(zip(boots,values)):
        assert boot['input_and_tensor_exact']
        ax.text(i,value+22,f'{value:.1f}\nexact match',ha='center',fontsize=9)
    ax.set_xticks(np.arange(3),[f"Boot {b['boot']}" for b in boots]);ax.set_ylim(0,720)
    ax.set_ylabel('Instrumented inference (ms)');ax.set_title('Fixed-input cold boots',loc='left',pad=15)
    ax.grid(axis='y',alpha=.18);style(ax)
    ax=axes[1];keys=['mean_capture_ms','mean_preprocess_ms','mean_inference_ms','mean_result_interval_ms']
    names=['Capture','Preprocess','Inference','Host result interval'];values=[live[k] for k in keys]
    ax.barh(np.arange(4),values,color=[TEAL,TEAL,TEAL,ORANGE],edgecolor='none',height=.55)
    for i,value in enumerate(values):ax.text(value+16,i,f'{value:.1f}',va='center',fontsize=10)
    ax.set_yticks(np.arange(4),names);ax.invert_yaxis();ax.set_xlim(0,1450)
    ax.set_xlabel('Mean duration (ms)');ax.set_title(f"Camera retry: {live['frames']} frames · {live['effective_result_hz']:.2f} results/s",loc='left',pad=15)
    ax.grid(axis='x',alpha=.18);style(ax)
    fig.text(.08,.075,'Left: one staged inference per cold boot, with instrumented timing; not camera-loop FPS.\nRight: stage instrumentation and host cadence have different scopes; bars are not additive.\nThe camera logger recorded proposals only. Neither panel measures person-detection accuracy.',fontsize=10)
    save(fig,'aideck_measurements')
    data=load('medium_motion_20261116.json');rows=data['trials'];x=np.arange(len(rows))
    fig,ax=plt.subplots(figsize=(10,5.5));fig.subplots_adjust(top=.77,bottom=.25,left=.09,right=.98)
    fig.text(.09,.93,'Medium tracking: physical movement checks',fontsize=18,weight='bold')
    fig.text(.09,.86,'2026-11-16 local time • candidate v2 • full clips including startup',fontsize=11)
    for offset,key,color,name in [(-.18,'detected',TEAL,'Detected / raw XYZ'),(.18,'xyz_accepted',ORANGE,'XYZ accepted')]:
        values=[100*r[key]/r['frames'] for r in rows]
        ax.bar(x+offset,values,width=.34,color=color,label=name,edgecolor='none')
        for i,(r,value) in enumerate(zip(rows,values)):
            ax.text(i+offset,value+2.5,f"{r[key]}/{r['frames']}\n{value:.1f}%",ha='center',fontsize=9)
    ax.set_xticks(x,['Still','Movement','Tilt / rotation','Return still','Cover / recovery'])
    ax.set_ylabel('Processed frames (%)');ax.set_ylim(0,120);ax.set_yticks([0,25,50,75,100]);ax.legend(frameon=False)
    ax.grid(axis='y',alpha=.18);style(ax)
    fig.text(.09,.075,'Every raw XYZ estimate was rejected: detected markers were below the unchanged 30 px screen.\nCover/recovery includes an intentional ~7 s cover. Detection fractions are not metric accuracy.',fontsize=10)
    save(fig,'medium_motion_20261116')
    render_detector_replay(load('aruco_detector_replay.json'))
    aruco_bench = load('aruco_bench_20261204.json')
    render_position_agreement(aruco_bench)
    render_stop_checks(aruco_bench)
    print('Rendered 7 evidence figures as PNG and SVG.')


if __name__=='__main__':
    main()
