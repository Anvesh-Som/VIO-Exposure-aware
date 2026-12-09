"""evaluate.py <run dir>: position RMSE (cm) per run file <build>-<mode>-<sequence>-<start>.txt, rigid alignment without scale.
Project metric, no clock correction.
All runs of one sequence are scored on the same timestamps per start frame."""
import glob, sys
import numpy as np
from collections import defaultdict
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
runs = defaultdict(dict)
for f in sorted(glob.glob(sys.argv[1] + '/*.txt')):
    p = f.split('/')[-1][:-4].split('-'); b, mode, seq, start = p[0], p[1], '-'.join(p[2:-1]), int(p[-1])
    runs[seq, start][b + '-' + mode] = np.loadtxt(f, ndmin=2)
def score(S, gt, t, off):
    Y = np.column_stack([np.interp(t + off, gt[:, 0], gt[:, j]) for j in (1, 2, 3)]); s = S[np.isin(S[:, 0], t)]; X = s[:, 5:8]
    U, _, Vt = np.linalg.svd((X - X.mean(0)).T @ (Y - Y.mean(0))); A = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    Z = (X - X.mean(0)) @ A + Y.mean(0); return 100 * np.sqrt(((Z - Y) ** 2).sum(1).mean())
out = defaultdict(list)
for (seq, start), d in runs.items():
    gt = np.loadtxt(f'{W}/data/converted/{seq}/groundtruth_imu.tum'); t = None
    for n, s in d.items():
        if len(s) < 50: print('NO TRAJECTORY', n, seq, start, len(s)); continue
        t = s[:, 0] if t is None else np.intersect1d(t, s[:, 0])
    t = t[(t > gt[0, 0] + .01) & (t < gt[-1, 0] - .01)]
    r = np.searchsorted(gt[:, 0], t); t = t[gt[r, 0] - gt[r - 1, 0] <= .05]   # skip ground truth gaps, as in the project metric
    for n, s in d.items():
        if len(s) >= 50: out[seq, n].append((start, len(t), score(s, gt, t, 0)))
for (seq, n), v in sorted(out.items()):
    v = np.array(sorted(v)); print(f'{seq:12s} {n:24s} starts {len(v)} poses {int(v[:,1].min())}-{int(v[:,1].max())} RMSE cm median {np.median(v[:,2]):6.3f} mean {v[:,2].mean():6.3f} sd {v[:,2].std():.3f} | each', v[:, 2].round(2), '| final td ms %.2f' % (1e3 * np.median([runs[seq, int(k)][n][-1, -1] for k in v[:, 0]])))
