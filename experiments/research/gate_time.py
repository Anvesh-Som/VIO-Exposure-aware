"""shake2: per 2 s: gate rejection for every start (baseline, g10, a10); start 22: fraction of rejected tracks rescued by the other tracks; tracked points per frame (min); share of low-streak tracks that fall in each window"""
import sys, csv, numpy as np
sys.path.insert(0, '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research'); from loo_gate import read, analyse, W
s = 'mocap-shake2'; E = np.arange(4, 24, 2); g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); gv = np.gradient(g[:, 1:4], g[:, 0], axis=0); sp = lambda t: np.interp(t, g[:, 0], np.linalg.norm(gv, axis=1))
print('window start s   ', E)
for c in ('base', 'g10', 'a10'):
    for k in range(22, 44, 3):
        U = read(f'{W}/runs/lowblur/{s}-{c}-{k}.gate'); R = np.array([(u['t'], q['chi2'] > q['th']) for u in U for q in u['tracks']]); S = np.loadtxt(f'{W}/runs/lowblur/{s}-{c}-{k}.txt'); ve = np.abs(np.linalg.norm(S[:, 8:11], axis=1) - sp(S[:, 0]))
        print(f'{c:5s}{k} rejected % ', *(f'{100 * R[(R[:, 0] >= a) & (R[:, 0] < a + 2), 1].mean():4.0f}' for a in E), ' | speed error cm/s', *(f'{100 * np.median(ve[(S[:, 0] >= a) & (S[:, 0] < a + 2)]):4.0f}' for a in E))
O = [(float(o['time']), int(o['feature_id']), float(o['blur_px'])) for o in csv.DictReader(open(f'{W}/runs/lowblur/{s}/observations.csv'))]; O = np.array(O); t, n = np.unique(O[:, 0], return_counts=True)
print('points/frame med  ', *(f'{np.median(n[(t >= a) & (t < a + 2)]):4.0f}' for a in E)); print('points/frame min  ', *(f'{n[(t >= a) & (t < a + 2)].min():4d}' for a in E)); print('streak px median  ', *(f'{np.median(O[(O[:, 0] >= a) & (O[:, 0] < a + 2), 2]):4.1f}' for a in E))
R = analyse(s, 100); rej = R[:, 3] > R[:, 4]; ok = R[:, 5] <= R[:, 4]; B = np.array([np.mean(O[(O[:, 1] == i) & (O[:, 0] <= T + 1e-6) & (O[:, 0] > T - .65), 2]) for T, i in R[:, :2]]); lo = B < 2
for nm, m in (('all', B < 99), ('streak<2', lo), ('streak 2-6', (B >= 2) & (B < 6))): print(f'{nm:10s} start 22: n/rejected/rescued', *(f'{w.sum()}/{(w & rej).sum()}/{(w & rej & ok).sum()}' for a in E for w in [m & (R[:, 0] >= a) & (R[:, 0] < a + 2)]))
