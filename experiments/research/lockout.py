"""lockout.py <sequence>: baseline gate lockouts and tracked-point dropouts, starts 22, 31, 40 (definitions in RESEARCH_LOG.md, work package 4 B)"""
import sys, csv, os, subprocess, numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; sys.path.insert(0, W + '/research'); from loo_gate import read
s = sys.argv[1]
for k in (22, 31, 40):
    o = f'{W}/runs/lowblur/lock-{s}-{k}'; subprocess.run(['bash', W + '/research/lowblur_run.sh', 'v13', s, str(k), f'lock-{s}-{k}'], check=True)
    z = np.loadtxt(o + '.txt')[0, 0]; R = np.array([(u['t'] - z, q['chi2'] > q['th']) for u in read(o + '.gate') for q in u['tracks']]); os.remove(o + '.gate')
    t, n = np.unique([float(x['time']) - z for x in csv.DictReader(open(o + '/observations.csv'))], return_counts=True); d = t[(n < 15) & (t > 3)]
    A = np.arange(3, t[-1] - 2, .5); rej = np.array([R[(R[:, 0] >= a) & (R[:, 0] < a + 2), 1].mean() if ((R[:, 0] >= a) & (R[:, 0] < a + 2)).sum() >= 10 else np.nan for a in A]); lock = rej > .8
    pre = np.array([((d >= a - 5) & (d <= a + 2)).any() for a in A]); on = np.array([lock[i] and not lock[(A < A[i]) & (A >= A[i] - 5)].any() for i in range(len(A))])
    print(f'{s:15s} {k} windows {len(A):4d} rejected % median {100 * np.nanmedian(rej):3.0f} locked % {100 * lock.mean():3.0f} dropout frames {len(d):4d} windows after dropout % {100 * pre.mean():3.0f} | onsets {on.sum():2d} after dropout {(on & pre).sum():2d} at s', A[on], flush=True)
