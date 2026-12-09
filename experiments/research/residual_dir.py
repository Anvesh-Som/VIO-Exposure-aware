"""Backend residuals along / across the predicted streak (dev shake, baseline, start 22). Control direction: the same streak vectors shuffled between frames."""
import csv, numpy as np, cv2
from synth_blur import W, rot, rays, proj
o = list(csv.DictReader(open(f'{W}/runs/diag_mocap-shake/observations.csv'))); by = {}
for r in o: by.setdefault(r['time'], []).append(r)
D = {}
for t, rs in by.items():
    e = float(rs[0]['exposure_s']); a, b = rot(float(t), float(t) - e / 2), rot(float(t), float(t) + e / 2); ry = rays(np.array([[float(r['after_x']), float(r['after_y'])] for r in rs]))
    for r, v in zip(rs, proj(ry @ b.T) - proj(ry @ a.T)): D[t, r['feature_id']] = v
u = [r for r in csv.DictReader(open(f'{W}/runs/diag_mocap-shake/msckf_observations.csv')) if (r['time'], r['feature_id']) in D]
v = np.array([D[r['time'], r['feature_id']] for r in u]); e = np.array([[float(r['raw_residual_x']), float(r['raw_residual_y'])] for r in u]); g = np.array([r['track_gate_passed'] == '1' for r in u])
L = np.linalg.norm(v, axis=1); d = v / L[:, None]; n = np.column_stack([-d[:, 1], d[:, 0]]); p = d[np.random.RandomState(0).permutation(len(d))]
sd = lambda x: 1.48 * np.median(np.abs(x)); A = []
for lo, hi in ((0, 1), (1, 3), (3, 6), (6, 9), (9, 12), (12, 16), (16, 20), (20, 99)):
    m = (L >= lo) & (L < hi); al, ac = (e * d).sum(1)[m], (e * n).sum(1)[m]; A.append((np.median(L[m]), sd(al), sd(ac), m.sum()))
    print(f'L {lo:2d}-{hi:2d} n {m.sum():5d} gate {g[m].mean():.2f} | sd along {sd(al):.2f} across {sd(ac):.2f} shuffled {sd((e * p).sum(1)[m]):.2f} | gated along {sd(al[g[m]]):.2f} across {sd(ac[g[m]]):.2f} rms {np.sqrt((al[g[m]]**2).mean()):.2f}/{np.sqrt((ac[g[m]]**2).mean()):.2f}')
A = np.array(A)
for c, name in ((1, 'along'), (2, 'across')):
    b = np.linalg.lstsq(np.column_stack([np.ones(len(A)), A[:, 0] ** 2]) * np.sqrt(A[:, 3:4]), A[:, c] ** 2 * np.sqrt(A[:, 3]), rcond=None)[0]; print(name, 'sigma^2 = %.3f^2 + (%.4f L)^2' % tuple(np.sqrt(b)))
