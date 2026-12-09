"""gate rejection by mean streak of the track, 8 starts: mean and sd over starts; 1 s after init to 22 s; argv: names without the start suffix"""
import sys, csv, numpy as np
sys.path.insert(0, '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research'); from loo_gate import read, W
for n in sys.argv[1:]:
    A = []
    for k in range(22, 44, 3):
        L = {}
        for o in csv.DictReader(open(f'{W}/runs/lowblur/{n}-{k}/observations.csv')): L.setdefault(int(o['feature_id']), []).append((float(o['time']), float(o['blur_px'])))
        U = read(f'{W}/runs/lowblur/{n}-{k}.gate'); t0 = U[0]['t'] + 1
        R = np.array([(np.mean([b for t, b in L.get(q['id'], [(u['t'], np.nan)]) if u['t'] - .65 < t <= u['t'] + 1e-6] or [np.nan]), q['chi2'] > q['th'], len(q['r'])) for u in U if t0 < u['t'] < 22 for q in u['tracks']])
        A.append([R[(R[:, 0] >= a) & (R[:, 0] < b), 1].mean() if ((R[:, 0] >= a) & (R[:, 0] < b)).sum() > 10 else np.nan for a, b in ((0, 2), (2, 6), (6, 13), (13, 99))] + [R[:, 1].mean(), R[R[:, 2] <= 3, 1].mean(), R[R[:, 2] > 9, 1].mean(), len(R)])
    A = np.array(A); print(f'{n:18s} rejected <2 2-6 6-13 >13 px | all | dof<=3 | dof>9 | tracks:', ' '.join(f'{m:.2f}({s:.2f})' if m < 1 else f'{m:.0f}' for m, s in zip(np.nanmean(A, 0), np.nanstd(A, 0))))
