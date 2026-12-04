#!/usr/bin/env python3
"""Compare target, quintic planned and measured TCP speed by straight-line progress.
A verified measured time window is required; no automatic phase segmentation.
"""
import argparse
import csv
import math
from pathlib import Path


def load(p):
    with p.open(newline='') as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f'Empty data: {p}')
    return rows


def process_points(rows):
    points = [(float(r['path_fraction']), 1000*float(r['tcp_speed_m_s']))
              for r in rows if int(r['in_process']) == 1]
    if not points or not all(math.isfinite(x) and math.isfinite(y) for x,y in points):
        raise ValueError('Missing/nonfinite planned process samples')
    return points


def metadata(rows):
    r=rows[0]
    keys=['start_x_m','start_y_m','start_z_m','end_x_m','end_y_m','end_z_m',
          'process_start_fraction','process_end_fraction','target_m_s']
    vals=[float(r[k]) for k in keys]
    if not all(math.isfinite(v) for v in vals):raise ValueError('Invalid planned metadata')
    return vals


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--planned',type=Path,required=True)
    ap.add_argument('--totg',type=Path,help='Optional same-IK TOTG report')
    ap.add_argument('--measured',type=Path,required=True)
    ap.add_argument('--start',type=float,required=True);ap.add_argument('--end',type=float,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    if not (math.isfinite(a.start) and math.isfinite(a.end) and a.start<a.end):ap.error('Invalid measured time window')
    try:
        plan=load(a.planned); measured=load(a.measured)
        meta=metadata(plan);p0=meta[:3];p1=meta[3:6];lo,hi,target=meta[6:]
        delta=[y-x for x,y in zip(p0,p1)];norm2=sum(x*x for x in delta)
        if norm2<=0 or target<=0:raise ValueError('Invalid line or target')
        actual=[]
        for r in measured:
            t=float(r['time_s'])
            if not a.start<=t<=a.end:continue
            p=[float(r['tcp_'+k+'_m']) for k in 'xyz'];v=float(r['tcp_speed_m_s'])
            if not all(math.isfinite(x) for x in p+[v]):continue
            fraction=sum((x-y)*d for x,y,d in zip(p,p0,delta))/norm2
            dist=math.sqrt(sum((x-y-fraction*d)**2 for x,y,d in zip(p,p0,delta)))
            if lo-1e-9<=fraction<=hi+1e-9:
                if dist>0.005:raise ValueError('Measured process sample >5 mm from straight line; inspect phase/frame')
                actual.append((fraction,1000*v))
        if len(actual)<2:raise ValueError('No usable measured process data in selected window')
        progress=[p[0] for p in actual]
        if any(x-y>0.02 for x,y in zip(progress,progress[1:])) or progress[-1]<progress[0]:
            raise ValueError('Window appears to contain reverse/nonforward motion; select one traversal')
        from matplotlib import pyplot as plt
        plt.figure(figsize=(9,5))
        if a.totg:
            base=load(a.totg)
            if any(abs(x-y)>1e-8 for x,y in zip(meta,metadata(base))):raise ValueError('TOTG geometry/mask/target mismatch')
            x,y=zip(*process_points(base));plt.plot(x,y,label='TOTG (same IK baseline)',alpha=.8)
        x,y=zip(*process_points(plan));plt.plot(x,y,label='Selected planned speed')
        x,y=zip(*actual);plt.plot(x,y,label='Measured speed',alpha=.8)
        plt.axhline(1000*target,linestyle='--',label='Target')
        plt.xlabel('Normalized straight-line progress');plt.ylabel('TCP speed (mm/s)')
        plt.title('Verified processing window — speed by path progress')
        plt.grid(alpha=.25);plt.legend();plt.tight_layout()
        a.out.parent.mkdir(parents=True,exist_ok=True);plt.savefig(a.out,dpi=160);plt.close()
        print(f'Saved {a.out}; {len(actual)} measured process samples; coverage {min(progress):.4f}..{max(progress):.4f} (requested {lo}..{hi})')
        print('This is a spatial comparison, not a time-synchronized tracking error.')
    except (OSError,ValueError,KeyError) as e:ap.error(str(e))
if __name__=='__main__':main()
