"""work package 6: sensitivity to the IMU noise values (definitions in RESEARCH_LOG.md)"""
import numpy as np
from multiprocessing import Pool
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; Q = 'mocap-1d-trans mocap-3d-trans mocap-6dof mocap-desk mocap-desk2 mocap-shake mocap-shake2 running-easy running-hard skate-easy skate-hard slide bike-easy'.split()
G = [(w, b) for w in (1, 2, 4, 8) for b in (1, 20, 100)]; M = {'hard': 'baseline', 'isotropic': 'isotropic', 'full': 'full', 'soft': 'baseline~4,0+0.6,0', 'soft+refine': 'coord~4,0+0.6,0'}; N = list(M)
def job(a):
    s, k = a; g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); R = [np.loadtxt(f'{W}/runs/grid/v14-{m}@w{w}b{b}-{s}-{k}.txt', ndmin=2) for m in M.values() for w, b in G]; n = max(map(len, R)); t = None
    for r in R:
        if len(r) > n / 2: t = r[:, 0] if t is None else np.intersect1d(t, r[:, 0])
    t = t[(t > g[0, 0] + .01) & (t < g[-1, 0] - .01)]; i = np.searchsorted(g[:, 0], t); t = t[g[i, 0] - g[i - 1, 0] <= .05]; y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); y -= y.mean(0); e = []
    for r in R:
        if len(r) <= n / 2: e.append(1000.); continue
        x = r[np.isin(r[:, 0], t), 5:8]; x = x - x.mean(0); A, _, B = np.linalg.svd(x.T @ y); e.append(min(1000., 100 * np.sqrt(((x @ A @ np.diag([1, 1, np.linalg.det(A @ B)]) @ B - y) ** 2).sum(1).mean())))
    return e, len(t), sum(len(r) <= n / 2 for r in R)
with Pool(16) as p: O = p.map(job, [(s, k) for s in Q for k in (22, 28, 34, 40)])
E = np.array([o[0] for o in O]).reshape(13, 4, 5, 12); np.save(f'{W}/runs/grid.npy', E); print('fewest scored poses per sequence', dict(zip(Q, np.array([o[1] for o in O]).reshape(13, 4).min(1))), 'short runs', sum(o[2] for o in O))
L = np.log(E); score = np.exp(L.mean((0, 1))); wins = lambda a, b, i, j: int(((E[:, :, a, i] < E[:, :, b, j]).sum(1) >= 3).sum())
print('\n| white x, walk x | ' + ' | '.join(N) + ' | isotropic > hard | full > hard | soft > hard | refine > soft | runs at 10 m: ' + '/'.join(N) + ' |\n' + '|---' * 11 + '|')
for i, g in enumerate(G): print(f'| {g[0]}, {g[1]} | ' + ' | '.join(f'{x:.2f}' for x in score[:, i]) + ''.join(f' | {wins(a, b, i, i)}/13' for a, b in ((1, 0), (2, 0), (3, 0), (4, 3))) + ' | ' + '/'.join(str(int((E[:, :, a, i] >= 1000).sum())) for a in range(5)) + ' |')
print('\nsettings within 10 % of the best hard score:', [G[i] for i in range(12) if score[0, i] <= 1.1 * score[0].min()])
P = np.array([[np.delete(L, q, 0)[:, :, a].mean((0, 1)).argmin() for a in range(5)] for q in range(13)]); C = np.array([[L[q, :, a, P[q, a]] for a in range(5)] for q in range(13)])   # sequence, method, start
for a in range(5): print(f'{N[a]:12s} leave-one-sequence-out score {np.exp(C[:, a].mean()):.2f} chosen', {G[j]: int((P[:, a] == j).sum()) for j in set(P[:, a])})
for a, b in ((1, 0), (2, 0), (3, 0), (4, 3)): d = (C[:, a] - C[:, b]).mean(1); print(f'{N[a]} / {N[b]}: error ratio {np.exp(d.mean()):.3f}, better on {int(((C[:, a] < C[:, b]).sum(1) >= 3).sum())}/13; per sequence', *[f'{q.replace("mocap-", "")} {np.exp(x):.2f}' for q, x in zip(Q, d)])
