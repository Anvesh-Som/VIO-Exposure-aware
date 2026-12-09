"""Position RMSE as in the project's compare.py: exact shared timestamps, separate rigid SE(3) alignment per run, no scale.
usage: eval_pair.py gt.tum runA runB [...]"""
import sys
import numpy as np
gt = np.loadtxt(sys.argv[1]); runs = sys.argv[2:]
S = [np.loadtxt(r + '/state.txt') for r in runs]
t = S[0][:, 0]
for s in S[1:]: t = np.intersect1d(t, s[:, 0])
t = t[(t >= gt[0, 0]) & (t <= gt[-1, 0])]
r = np.searchsorted(gt[:, 0], t).clip(1, len(gt) - 1)
t = t[gt[r, 0] - gt[r - 1, 0] <= .05]
Y = np.column_stack([np.interp(t, gt[:, 0], gt[:, j]) for j in (1, 2, 3)])
print(f'{len(t)} shared poses, {t[-1]-t[0]:.3f} s')
for name, s in zip(runs, S):
    X = s[np.isin(s[:, 0], t), 5:8]
    U, _, Vt = np.linalg.svd((X - X.mean(0)).T @ (Y - Y.mean(0)))
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    e = np.linalg.norm((X - X.mean(0)) @ R + Y.mean(0) - Y, axis=1)
    print(f'{name.split("/")[-1]:32s} rows {len(s):4d}  RMSE {100*np.sqrt((e**2).mean()):8.3f} cm  max {100*e.max():8.3f} cm  final {100*e[-1]:.3f} cm')
