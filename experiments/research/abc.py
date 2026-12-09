"""work package 4: same scoring as robust.py; argument a or c"""
import sys, warnings, numpy as np; warnings.filterwarnings('ignore')
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
V = {'a': {'mono': 'sigma/v5-baseline', 't .6': 'robust/v12-baseline~4,0+0.6,0', 't .6 + refine': 'abc_a/v13-coord~4,0+0.6,0', 't 1': 'robust/v12-baseline~4,0+1,0', 't 1 + full': 'abc_a/v13-full~4,0'},
     'c': {'mono': 'sigma/v5-baseline', 't .6': 'robust/v12-baseline~4,0+0.6,0', 'adaptive q': 'abc_c/v14-baseline~4,2,1+0.6,0', 'q 10': 'abc_c/v14-baseline~4,0,10+0.6,0', 'q 100': 'abc_c/v14-baseline~4,0,100+0.6,0'}}[sys.argv[1]]; U = dict(V)
f = lambda x: 'no init' if not np.isfinite(x) else f'{x:.3f}' if x < 2 else f'{x:.2f}' if x < 10 else f'{x:.1f}' if x < 100 else f'{x:.0f}'
print('| sequence | ' + ' | '.join(V) + ' |'); print('|---' * (len(V) + 1) + '|')
Q = ['mocap-1d-trans', 'mocap-3d-trans', 'mocap-6dof', 'mocap-desk', 'mocap-desk2', 'mocap-shake', 'mocap-shake2', 'running-easy', 'running-hard', 'skate-easy', 'skate-hard', 'slide', 'bike-easy'] if sys.argv[1] == 'a' or len(sys.argv) > 2 else ['mocap-6dof', 'mocap-shake', 'mocap-shake2', 'slide', 'bike-easy']
for s, end in [(q, 1e9) for q in Q]:
    V = {k: v.replace('sigma/v5', 'valid/v13').replace('robust/v12', 'valid/v13') for k, v in U.items() if k != 't 1'} if s in ('slide', 'bike-easy') else U
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); E, N = [], []
    for k in range(22, 44, 3):
        R = [np.loadtxt(f'{W}/runs/{v}-{s}-{k}.txt', ndmin=2) for v in V.values()]; t = R[0][:, 0]
        for r in R:
            if len(r) > 50: t = np.intersect1d(t, r[:, 0])   # runs that never initialised score inf
        n0 = len(R[0]); t = t[(t > g[0, 0] + .01) & (t < min(end, g[-1, 0] - .01))]; i = np.searchsorted(g[:, 0], t); t = t[g[i, 0] - g[i - 1, 0] <= .05]
        y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); y -= y.mean(0); e = []
        for r in R:
            if len(r) <= 50: e.append(np.inf); continue
            x = r[np.isin(r[:, 0], t), 5:8]; x = x - x.mean(0); A, _, B = np.linalg.svd(x.T @ y); e.append(100 * np.sqrt(((x @ A @ np.diag([1, 1, np.linalg.det(A @ B)]) @ B - y) ** 2).sum(1).mean()))
        E.append(e); N.append((len(t), min(len(r) for r in R) / n0))
    E = np.array(E); F = ~np.isfinite(E); name = s + (' t<21' if end < 99 else '')
    print(f'| {name} | ' + ' | '.join(f'{f(E[:, j].mean())} ({f(E[:, j].std())})' + (f' {(E[:, j] < E[:, 0]).sum()}/8' if j else '') + (f' s{(E[:, j] < E[:, 3 if list(V)[j] == "t 1 + full" and "t 1" in V else 1]).sum()}/8' if j > 1 else '') + (' | -' if sys.argv[1] == 'a' and 't 1' not in V and j == 2 else '') for j in range(len(V))) + ' |')
    print(f'<!-- {name} medians', dict(zip(V, [f(x) for x in np.median(E, 0)])), 'poses', min(N)[0], 'shortest run / mono', round(min(n[1] for n in N), 2), '-->')
