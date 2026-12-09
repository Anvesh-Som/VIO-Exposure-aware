"""Main table (mean, sd, paired wins against baseline over 8 starts) and figures/ratio_to_baseline.png. Each run is scored on the timestamps shared by all listed variants."""
import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
V = {'baseline': 'baseline', 'isotropic': 'isotropic', 'full': 'full', 'coord': 'coord', 'const2': 'baseline+2,0', 'const3': 'baseline+3,0', 'gyro10': 'gyro%10', 'slope.1': 'gyro+0.6,0.1%10', 'slope.3': 'gyro+0.6,0.3%10'}
SEQ = ['mocap-1d-trans', 'mocap-3d-trans', 'mocap-6dof', 'mocap-desk', 'mocap-desk2', 'mocap-shake', 'mocap-shake2', 'running-easy', 'running-hard', 'skate-easy', 'skate-hard']
def load(m, s, k):
    for d, b in (('coord', 'v6'), ('sigma', 'v5'), ('fresh', 'v5'), ('full_fresh', 'v5'), ('posthoc', 'v5'), ('final', 'v4')):
        try: S = np.loadtxt(f'{W}/runs/{d}/{b}-{m}-{s}-{k}.txt', ndmin=2)
        except OSError: continue
        if len(S) > 50: return S
T = {}
for s in SEQ:
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); E = []
    for k in range(22, 44, 3):
        R = [load(m, s, k) for m in V.values()]; t = R[0][:, 0]
        for r in R: t = np.intersect1d(t, r[:, 0])
        t = t[(t > g[0, 0] + .01) & (t < g[-1, 0] - .01)]; i = np.searchsorted(g[:, 0], t); t = t[g[i, 0] - g[i - 1, 0] <= .05]
        y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); y -= y.mean(0); e = []
        for r in R:
            x = r[np.isin(r[:, 0], t), 5:8]; x = x - x.mean(0); U, _, Vt = np.linalg.svd(x.T @ y); e.append(100 * np.sqrt(((x @ U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt - y) ** 2).sum(1).mean()))
        E.append(e)
    T[s] = np.array(E)
print('| sequence | ' + ' | '.join(V) + ' |'); print('|---' * (len(V) + 1) + '|')
f = lambda x: f'{x:.3f}' if x < 2 else f'{x:.2f}' if x < 10 else f'{x:.1f}' if x < 100 else f'{x:.0f}'
for s, E in T.items(): print(f'| {s} | ' + ' | '.join(f'{f(E[:, j].mean())} ({f(E[:, j].std())})' + (f' {(E[:, j] < E[:, 0]).sum()}/8' if j else '') for j in range(len(V))) + ' |')
print('shake2 medians', dict(zip(V, np.median(T['mocap-shake2'], 0).round(1))))
plt.rcParams.update({'font.size': 10, 'axes.edgecolor': '#c9c9c9', 'text.color': '#222222', 'axes.labelcolor': '#444444', 'xtick.color': '#444444', 'ytick.color': '#222222'})
fig, ax = plt.subplots(figsize=(8, 5.6)); n = len(SEQ)
for j, c, l, mk, dy in (('isotropic', '#257de0', 'exposure rule (isotropic)', 'o', -.2), ('const2', '#f47230', 'constant sigma 2 px', 's', 0), ('const3', '#00b894', 'constant sigma 3 px', '^', .2)):
    q = list(V).index(j); ax.plot([np.median(T[s][:, q]) / np.median(T[s][:, 0]) for s in SEQ], np.arange(n) + dy, mk, color=c, ms=8, mec='white', mew=1, label=l, ls='none')
ax.axvline(1, color='#777777', lw=1); ax.set_xscale('log'); ax.set_xticks([.2, .3, .5, .7, 1, 1.5, 2]); ax.set_xticklabels(['0.2', '0.3', '0.5', '0.7', '1', '1.5', '2']); ax.minorticks_off(); ax.set_xlim(.14, 2.2)
ax.set_yticks(range(n)); ax.set_yticklabels(SEQ); ax.invert_yaxis(); ax.grid(axis='x', color='#ececec'); ax.set_axisbelow(True); ax.tick_params(length=0)
for k in ('top', 'right', 'left'): ax.spines[k].set_visible(False)
ax.set_xlabel('median position RMSE relative to baseline (sigma 1 px), 8 starts, log scale; left of 1 is better')
ax.legend(loc='lower center', bbox_to_anchor=(.45, 1.0), ncol=3, frameon=False); fig.tight_layout(); fig.savefig(f'{W}/figures/ratio_to_baseline.png', dpi=160)
for s, E in T.items(): print(s, 'coord', E[:, list(V).index('coord')].round(2), 'median', np.median(E[:, list(V).index('coord')]).round(2), '| baseline', E[:, 0].round(2), 'median', np.median(E[:, 0]).round(2))
