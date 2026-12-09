"""Why is isotropic worse on desk and shake? Existing runs, mean over 8 starts: RMSE (SE3, Sim3), estimated/true scale, SE3 RMSE when the first 2/5/10 s are cropped (re-aligned),
accel bias distance to its own final value after 0.2/1/2/5 s, RMS 1 s relative translation error (gravity-aligned start frame) in the first 5 s and afterwards."""
import sys, numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
def align(x, y):
    x, y = x - x.mean(0), y - y.mean(0); U, D, Vt = np.linalg.svd(x.T @ y); d = np.array([1, 1, np.linalg.det(U @ Vt)]); x = x @ U @ np.diag(d) @ Vt; k = (x * y).sum() / (x * x).sum()
    return 100 * np.sqrt(((x - y) ** 2).sum(1).mean()), 100 * np.sqrt(((k * x - y) ** 2).sum(1).mean()), 1 / k
for s in sys.argv[2:]:
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum')
    print(s, '| SE3 cm | Sim3 cm | scale mean, rms dev % | crop 2 / 5 / 10 s | ba dist .2 1 2 5 s | 1 s drift cm <5 s, later (length ratio est/true later)')
    for v in sys.argv[1].split():
        R = []
        for k in range(22, 44, 3):
            S = np.loadtxt(f'{W}/runs/{v}-{s}-{k}.txt'); S = S[(S[:, 0] > g[0, 0]) & (S[:, 0] < g[-1, 0])]; t = S[:, 0] - S[0, 0]; X = S[:, 5:8]
            Y = np.column_stack([np.interp(S[:, 0], g[:, 0], g[:, j]) for j in (1, 2, 3)]); r = list(align(X, Y)); r += [align(X[t > c], Y[t > c])[0] for c in (2, 5, 10)]
            b = S[:, 14:17]; b = np.linalg.norm(b - b[-20:].mean(0), axis=1); r += [b[np.searchsorted(t, c)] for c in (.2, 1, 2, 5)]
            n = 20; x, y = X[n:] - X[:-n], Y[n:] - Y[:-n]; e = np.linalg.norm(x, axis=1) - np.linalg.norm(y, axis=1); a = t[:-n] < 5
            r += [100 * np.sqrt((e[a] ** 2).mean()), 100 * np.sqrt((e[~a] ** 2).mean()), np.linalg.norm(x[~a], axis=1).sum() / np.linalg.norm(y[~a], axis=1).sum()]; R.append(r)
        R = np.array(R); m = R.mean(0); print(f'  {v.split("/")[1]:16s} {m[0]:6.2f} {m[1]:6.2f}  {m[2]:.4f} {100 * np.sqrt(((R[:, 2] - 1) ** 2).mean()):5.2f}% | {m[3]:.2f} {m[4]:.2f} {m[5]:.2f} | {m[6]:.3f} {m[7]:.3f} {m[8]:.3f} {m[9]:.3f} | {m[10]:.2f} {m[11]:.2f} ({m[12]:.4f})')
