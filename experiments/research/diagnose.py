"""1) error decomposition of dev baselines: SE3 vs Sim3 alignment, scale. 2) backend residuals against streak from the diagnostic CSVs (runs/diag_<seq>)."""
import numpy as np, glob
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for s in ('mocap-shake', 'mocap-6dof', 'mocap-desk'):
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); r = []
    for f in sorted(glob.glob(f'{W}/runs/front1/v2-baseline-{s}-*.txt')):
        S = np.loadtxt(f); S = S[(S[:, 0] > g[0, 0]) & (S[:, 0] < g[-1, 0])]; X = S[:, 5:8]; Y = np.column_stack([np.interp(S[:, 0], g[:, 0], g[:, j]) for j in (1, 2, 3)])
        x, y = X - X.mean(0), Y - Y.mean(0); U, D, Vt = np.linalg.svd(x.T @ y); d = np.array([1, 1, np.linalg.det(U @ Vt)]); A = U @ np.diag(d) @ Vt
        k = (D * d).sum() / (x ** 2).sum(); e = np.linalg.norm(x @ A - y, axis=1); q = np.array_split(e, 4)
        r.append([100 * np.sqrt((e ** 2).mean()), 100 * np.sqrt(((k * x @ A - y) ** 2).sum(1).mean()), 1 / k, np.sqrt((y ** 2).sum(1).mean())] + [100 * np.sqrt((a ** 2).mean()) for a in q])
    print(s, 'per start: RMSE SE3 cm | Sim3 cm | estimated/true scale | motion rms m | RMSE in time quarters cm'); print(np.round(r, 3))
