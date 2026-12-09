"""work package 5: position RMSE cm (8 starts) on timestamps shared by the variants of one table row; mean, * = diverged starts (> 1 m), wins against the reference column"""
import csv, os, sys, warnings, numpy as np; warnings.filterwarnings('ignore')
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; S = '~4,0+0.6,0'; Q = ('3d-trans', '6dof', 'desk', 'desk2', 'shake'); I = '@imutumvi-'
f = lambda x: 'no init' if not np.isfinite(x) else f'{x:.3f}' if x < 2 else f'{x:.2f}' if x < 10 else f'{x:.0f}'
def score(s, files):
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); E = []; N = []
    for k in range(22, 44, 3):
        R = [np.loadtxt(f'{W}/runs/{v}-{k}.txt', ndmin=2) for v in files]; ok = [len(r) > 50 for r in R]; t = None
        for r, o in zip(R, ok):
            if o: t = r[:, 0] if t is None else np.intersect1d(t, r[:, 0])
        t = t[(t > g[0, 0] + .01) & (t < g[-1, 0] - .01)]; i = np.searchsorted(g[:, 0], t); t = t[g[i, 0] - g[i - 1, 0] <= .05]; y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); y -= y.mean(0); e = []
        for r, o in zip(R, ok):
            if not o: e.append(np.inf); continue
            x = r[np.isin(r[:, 0], t), 5:8]; x = x - x.mean(0); A, _, B = np.linalg.svd(x.T @ y); e.append(100 * np.sqrt(((x @ A @ np.diag([1, 1, np.linalg.det(A @ B)]) @ B - y) ** 2).sum(1).mean()))
        E.append(e); N.append(len(t))
    return np.array(E), min(N)
def table(title, cols, rows, ref):
    print(f'\n## {title}\n| sequence | ' + ' | '.join(cols) + ' | poses |\n' + '|---' * (len(cols) + 2) + '|')
    for s, name, files in rows:
        E, n = score(s, files); print(f'| {name} | ' + ' | '.join(f(np.median(E[:, j])) + '*' * int((E[:, j] > 100).sum()) + (f' {(E[:, j] < E[:, ref(j)]).sum()}/8' if ref(j) != j else '') for j in range(len(cols))) + f' | {n} |', flush=True)
if __name__ == '__main__':
    for nm, m in (('hard', ''), ('soft', S)):
        table(f'step 1, {nm} gate, median; wins against native', ['native', '10 ms', '20 ms', '30 ms', '40 ms'], [('mocap-' + s, s, [f'abc_q/v14-baseline{m}{I}mocap-{s}'] + [f'blur/v14-baseline{m}{I}{s}-b{e}' for e in (10, 20, 30, 40)]) for s in Q], lambda j: 0)
    for e in (10, 20, 30, 40):
        table(f'step 2, {e} ms, median; isotropic against hard, the others against soft', ['hard', 'isotropic', 'soft', 'gyro', 'cross', 'relink', 'refine'], [('mocap-' + s, s, [f'blur/v14-{m}{I}{s}-b{e}' for m in ('baseline', 'isotropic') + tuple(x + S for x in ('baseline', 'gyro', 'cross', 'relink', 'coord'))]) for s in Q], lambda j: 0 if j < 2 else 2)
    for l in ('dim', 'dark'):
        for nm, m in (('hard', ''), ('soft', S)):
            table(f'exposure control, {l}, {nm} gate, median; wins of the column against adaptive', ['5 ms', '10 ms', '20 ms', 'adaptive'], [('mocap-' + s, s, [f'blur/v14-baseline{m}{I}{s}-{l}{e}' for e in ('5', '10', '20', 'adaptive')]) for s in Q], lambda j: 3)
