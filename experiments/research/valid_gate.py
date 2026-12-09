"""slide / bike-easy, start 22: gate rejection, tracked points per frame and estimated speed per 10 s (dump of baseline and soft gate)"""
import sys, csv, numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; sys.path.insert(0, W + '/research'); from loo_gate import read
for s in ('slide', 'bike-easy'):
    for c in ('base', 'soft'):
        o = f'{W}/runs/lowblur/{s}-{c}'; S = np.loadtxt(o + '.txt'); z = S[0, 0]; R = np.array([(u['t'] - z, q['chi2'] > q['th']) for u in read(o + '.gate') for q in u['tracks']]); t, n = np.unique([float(x['time']) - z for x in csv.DictReader(open(o + '/observations.csv'))], return_counts=True)
        E = np.arange(0, S[-1, 0] - z - 5, 10); w = lambda T, a: (T >= a) & (T < a + 10); print(s, c, '\n t          ', *(f'{a:5.0f}' for a in E))
        print(' tracks     ', *(f'{w(R[:, 0], a).sum():5d}' for a in E)); print(' rejected % ', *(f'{100 * R[w(R[:, 0], a), 1].mean():5.0f}' for a in E)); print(' points min ', *(f'{n[w(t, a)].min():5d}' for a in E)); print(' points med ', *(f'{np.median(n[w(t, a)]):5.0f}' for a in E))
