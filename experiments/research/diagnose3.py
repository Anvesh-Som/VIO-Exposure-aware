"""shake2, start 22: per 2 s of sequence time: position error (aligned on the first 5 s), accel-bias norm, tracked observations, MSCKF tracks, gate pass rate, median streak"""
import csv, numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; g = np.loadtxt(f'{W}/data/converted/mocap-shake2/groundtruth_imu.tum')
for m in ('baseline', 'isotropic', 'gyro10', 'final'):
    S = np.loadtxt(f'{W}/runs/diag2_{m}.txt'); t = S[:, 0]; X = S[:, 5:8]; Y = np.column_stack([np.interp(t, g[:, 0], g[:, j]) for j in (1, 2, 3)]); a = t < t[0] + 5
    U, _, Vt = np.linalg.svd((X[a] - X[a].mean(0)).T @ (Y[a] - Y[a].mean(0))); A = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt; e = np.linalg.norm((X - X[a].mean(0)) @ A - Y + Y[a].mean(0), axis=1)
    o = np.array([(float(r['time']), float(r['blur_px'])) for r in csv.DictReader(open(f'{W}/runs/diag2_{m}/observations.csv'))]); u = {}
    for r in csv.DictReader(open(f'{W}/runs/diag2_{m}/msckf_observations.csv')): u[r['feature_id']] = (float(r['time']), int(r['track_gate_passed']))
    u = np.array(list(u.values())); print(m, '(t | err m | |ba| | obs/frame, min | tracks used | gate pass | streak px)')
    for b in np.arange(4, 28, 2):
        i, j, k = [(x >= b) & (x < b + 2) for x in (t, o[:, 0], u[:, 0])]
        if i.any() and k.any(): c = np.unique(o[j, 0], return_counts=True)[1]; print(f'  {b:2.0f} | {np.median(e[i]):8.2f} | {np.linalg.norm(S[i, 14:17], axis=1).max():5.2f} | {np.median(c):4.0f} {c.min():3d} | {k.sum():4d} | {u[k, 1].mean():.2f} | {np.median(o[j, 1]):.1f}')
