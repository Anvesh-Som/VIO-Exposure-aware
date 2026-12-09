"""Which mocap clock offset do VIO baseline trajectories prefer (position RMSE, and 50 ms relative rotation)? Compare with mocap_gyro.py."""
import numpy as np, json
from scipy.spatial.transform import Rotation as R, Slerp
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for s in ('mocap-shake', 'mocap-6dof', 'mocap-desk'):
    S = np.loadtxt(f'{W}/runs/noise_floor/base-baseline-{s}-0.txt'); g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum')
    S = S[(S[:, 0] > g[0, 0] + .05) & (S[:, 0] < g[-1, 0] - .05)]; t = S[:, 0]; X = S[:, 5:8]
    Q = R.from_quat(S[:, 1:5])            # JPL q_GtoI read as Hamilton = R_ItoG
    G = Slerp(g[:, 0], R.from_quat(g[:, 4:8])); off = np.arange(-.02, .0201, .001); p, r = [], []
    for o in off:
        Y = np.column_stack([np.interp(t + o, g[:, 0], g[:, j]) for j in (1, 2, 3)])
        U, _, Vt = np.linalg.svd((X - X.mean(0)).T @ (Y - Y.mean(0))); A = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
        p.append(100 * np.sqrt((((X - X.mean(0)) @ A + Y.mean(0) - Y) ** 2).sum(1).mean()))
        a = G(t + o); r.append(np.degrees(np.median(np.linalg.norm(((a[:-1].inv() * a[1:]).inv() * (Q[:-1].inv() * Q[1:])).as_rotvec(), axis=1))))
    print(s, 'position best %+.0f ms (%.3f cm, at 0: %.3f)' % (1e3 * off[np.argmin(p)], min(p), p[20]), '| rotation best %+.0f ms (%.3f deg, at 0: %.3f)' % (1e3 * off[np.argmin(r)], min(r), r[20]))
