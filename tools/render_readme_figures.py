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
    print('Rendered 4 evidence figures as PNG and SVG.')


if __name__=='__main__':
    main()
