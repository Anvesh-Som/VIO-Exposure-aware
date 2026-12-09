"""work package 4: position RMSE cm (as robust.py); mean (sd), starts better than the hard gate with the original IMU noise. Argument: vie or other"""
import sys, warnings, numpy as np; warnings.filterwarnings('ignore')
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; S = 'baseline~4,0+0.6,0'; Q = 'baseline~4,0,10+0.6,0'; DEV = ('mocap-6dof', 'mocap-shake', 'mocap-shake2', 'slide', 'bike-easy')
def files(s):
    if sys.argv[1] == 'other': return {'hard': 'other/v14-baseline', 'hard imu10': 'other/v14-baseline@imu10', 'soft': 'other/v14-' + S, 'soft q10': 'other/v14-' + Q}
    if sys.argv[1] == 'exposure': q = 'abc_q/v14-'; e = 'abc_e/v14-'; i = '@imutumvi'; return {'hard': q + 'baseline' + i, 'isotropic': e + 'isotropic' + i, 'full': e + 'full' + i, 'soft': q + S + i, 'soft + refine': e + S.replace('baseline', 'coord') + i, 'soft + exposure': e + 'baseline~4,0+0.6,0.065' + i}
    new = s in ('slide', 'bike-easy')
    return {'hard': 'valid/v13-baseline' if new else 'sigma/v5-baseline', 'hard imu10': 'abc_q/v14-baseline@imu10', 'hard tumvi': 'abc_q/v14-baseline@imutumvi', 'soft': ('valid/v13-' if new else 'robust/v12-') + S, 'soft q10': ('abc_c/v14-' if s in DEV else 'abc_q/v14-') + Q, 'soft tumvi': 'abc_q/v14-' + S + '@imutumvi'}
f = lambda x: 'no init' if not np.isfinite(x) else f'{x:.3f}' if x < 2 else f'{x:.2f}' if x < 10 else f'{x:.1f}' if x < 100 else f'{x:.0f}'
seqs = ('tumvi-slides1', 'tumvi-slides2', 'tumvi-room1', 'uzh-9', 'uzh-10') if sys.argv[1] == 'other' else ('mocap-1d-trans', 'mocap-3d-trans', 'mocap-6dof', 'mocap-desk', 'mocap-desk2', 'mocap-shake', 'mocap-shake2', 'running-easy', 'running-hard', 'skate-easy', 'skate-hard', 'slide', 'bike-easy')
V = list(files(seqs[0])); print('| sequence | ' + ' | '.join(V) + ' |'); print('|---' * (len(V) + 1) + '|')
for s in seqs:
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); E, N = [], []
    for k in range(22, 44, 3):
        R = [np.loadtxt(f'{W}/runs/{v}-{s}-{k}.txt', ndmin=2) for v in files(s).values()]; ok = [len(r) > 50 for r in R]; t = np.unique(np.concatenate([r[:, 0] for r, o in zip(R, ok) if o])) if any(ok) else np.array([])
        for r, o in zip(R, ok):
            if o: t = np.intersect1d(t, r[:, 0])
        t = t[(t > g[0, 0] + .01) & (t < g[-1, 0] - .01)]; i = np.searchsorted(g[:, 0], t); t = t[g[i, 0] - g[i - 1, 0] <= .05]; y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); y -= y.mean(0); e = []
        for r, o in zip(R, ok):
            if not o: e.append(np.inf); continue
            x = r[np.isin(r[:, 0], t), 5:8]; x = x - x.mean(0); A, _, B = np.linalg.svd(x.T @ y); e.append(100 * np.sqrt(((x @ A @ np.diag([1, 1, np.linalg.det(A @ B)]) @ B - y) ** 2).sum(1).mean()))
        E.append(e); N.append((len(t), [len(r) for r in R]))
    E = np.array(E); print(f'| {s} | ' + ' | '.join(f'{f(E[:, j].mean())} ({f(E[:, j].std())})' + (f' {(E[:, j] < E[:, 0]).sum()}/8' if j else '') + (f' s{(E[:, j] < E[:, V.index("soft")]).sum()}/8' if j > V.index('soft') else '') for j in range(len(V))) + ' |')
    print(f'<!-- {s} median', dict(zip(V, map(f, np.median(E, 0)))), 'max', dict(zip(V, map(f, E.max(0)))), 'scored poses', min(n[0] for n in N), 'shortest runs', np.min([n[1] for n in N], 0), '-->')
