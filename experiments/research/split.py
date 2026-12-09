"""baseline / isotropic / gate only / weight only (and constants 2-5 on desk, shake): position RMSE cm over shared timestamps, 8 starts"""
import numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
V = {'baseline': 'sigma/v5-baseline', 'isotropic': 'sigma/v5-isotropic', 'gate': 'split/v7-isotropic^gate', 'weight': 'split/v7-isotropic^weight'}; C = {f'const{c}': (f'sigma/v5-baseline+{c},0' if c < 4 else f'split/v7-baseline+{c},0') for c in (2, 3, 4, 5)}
for s in ['mocap-1d-trans', 'mocap-3d-trans', 'mocap-6dof', 'mocap-desk', 'mocap-desk2', 'mocap-shake', 'mocap-shake2', 'running-easy', 'running-hard', 'skate-easy', 'skate-hard']:
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); U = {**V, **C} if s in ('mocap-desk', 'mocap-shake') else V; E = []
    for k in range(22, 44, 3):
        R = [np.loadtxt(f'{W}/runs/{v}-{s}-{k}.txt') for v in U.values()]; t = R[0][:, 0]
        for r in R: t = np.intersect1d(t, r[:, 0])
        t = t[(t > g[0, 0] + .01) & (t < g[-1, 0] - .01)]; i = np.searchsorted(g[:, 0], t); t = t[g[i, 0] - g[i - 1, 0] <= .05]
        y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); y -= y.mean(0); e = []
        for r in R:
            x = r[np.isin(r[:, 0], t), 5:8]; x = x - x.mean(0); A, _, B = np.linalg.svd(x.T @ y); e.append(100 * np.sqrt(((x @ A @ np.diag([1, 1, np.linalg.det(A @ B)]) @ B - y) ** 2).sum(1).mean()))
        E.append(e)
    E = np.array(E); print(f'{s:15s}', len(t), ' | '.join(f'{n} {E[:, j].mean():.3f} med {np.median(E[:, j]):.3f} sd {E[:, j].std():.3f} {(E[:, j] < E[:, 0]).sum()}/8' for j, n in enumerate(U)))
