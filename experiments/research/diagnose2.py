"""Dev only. a) least squares p_gt = s A p + t + R_gt(t) d + v_gt(t) tau: how much of the error is a constant lever arm d or clock offset tau? b) RMSE after alignment on short windows.
c) backend residuals (baseline, start 22) against predicted streak, along/across is unavailable in the CSV, so x/y robust sd and gate."""
import numpy as np, glob, csv
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R, Slerp
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
def align(x, y):
    U, _, Vt = np.linalg.svd((x - x.mean(0)).T @ (y - y.mean(0))); return U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
rms = lambda e: 100 * np.sqrt((e ** 2).sum(1).mean())
for s in ('mocap-shake', 'mocap-6dof', 'mocap-desk'):
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); sl = Slerp(g[:, 0], R.from_quat(g[:, 4:8]))
    for k in (22, 31, 43):
        S = np.loadtxt(f'{W}/runs/front1/v2-baseline-{s}-{k}.txt'); S = S[(S[:, 0] > g[0, 0] + .05) & (S[:, 0] < g[-1, 0] - .05)]; t, X = S[:, 0], S[:, 5:8]
        P = lambda o: np.column_stack([np.interp(t + o, g[:, 0], g[:, j]) for j in (1, 2, 3)])
        Y = P(0); V = (P(.01) - P(-.01)) / .02; G = sl(t).as_dcm(); A = align(X, Y); e = (X - X.mean(0)) @ A - (Y - Y.mean(0))
        Xa = (X - X.mean(0)) @ A
        def fit(cols):
            # linear: small rotation (cross), translation, plus optional columns
            n = len(t); B = [np.tile(np.eye(3), (n, 1)), np.stack([np.cross(Xa, np.eye(3)[i]) for i in range(3)], -1).reshape(-1, 3)] + cols
            B = np.concatenate(B, 1); c = np.linalg.lstsq(B, e.ravel(), rcond=None)[0]; return 100 * np.sqrt(((e.ravel() - B @ c) ** 2).sum() / n), c[6:]
        lev, d = fit([G.reshape(-1, 3)]); clk, tau = fit([V.reshape(-1, 1)]); both, _ = fit([G.reshape(-1, 3), V.reshape(-1, 1), Xa.reshape(-1, 1)])
        wn = [np.sqrt(np.mean([rms((X[i:i+n] - X[i:i+n].mean(0)) @ align(X[i:i+n], Y[i:i+n]) - (Y[i:i+n] - Y[i:i+n].mean(0))) ** 2 for i in range(0, len(t) - n, n // 2)])) for n in (20, 40, 100)]
        print(f'{s} start {k}: RMSE {rms(e):.3f} | +lever {lev:.3f} (d mm {np.round(1e3*d,1)}) | +clock {clk:.3f} ({1e3*tau[0]:.1f} ms) | +lever+clock+scale {both:.3f} | window 1/2/5 s {np.round(wn,3)} | speed rms {np.sqrt((V**2).sum(1).mean()):.2f} m/s')
    blur = {(r[0], r[2]): float(r[4]) for r in csv.reader(open(glob.glob(f'{W}/runs/diag_{s}/observations.csv')[0])) if r[0][0].isdigit()}
    U = [(blur.get((r[0], r[2]), -1), float(r[7]), float(r[8])) for r in csv.reader(open(glob.glob(f'{W}/runs/diag_{s}/msckf*.csv')[0])) if r[0][0].isdigit()]; U = np.array(U)
    print('  matched', (U[:, 0] >= 0).mean().round(3), ' '.join(f'L{lo}-{hi}: n {m.sum()} sd {1.48*np.median(np.abs(U[m,1:])):.2f} p90 {np.percentile(np.abs(U[m,1:]),90):.2f};' for lo, hi in ((0,1),(1,3),(3,6),(6,12),(12,20),(20,99)) for m in [(U[:, 0] >= lo) & (U[:, 0] < hi)] if m.sum() > 30))
