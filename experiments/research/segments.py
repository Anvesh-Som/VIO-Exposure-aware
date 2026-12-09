"""RMSE (cm) inside non-overlapping time segments, each SE3-aligned on its own, mean over 8 starts; argv: 'dir/build-mode ...' sequences. First variant is the reference."""
import sys, numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
def rmse(x, y):
    x, y = x - x.mean(0), y - y.mean(0); U, _, Vt = np.linalg.svd(x.T @ y); return 100 * np.sqrt(((x @ U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt - y) ** 2).sum(1).mean())
V = sys.argv[1].split()
for s in sys.argv[2:]:
    g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum'); Z = {v: [np.loadtxt(f'{W}/runs/{v}-{s}-{k}.txt') for k in range(22, 44, 3)] for v in V}
    a = max(z[0, 0] for q in Z.values() for z in q); b = min(g[-1, 0], min(z[-1, 0] for q in Z.values() for z in q)); print(s, f'{b - a:.1f} s')
    for T in (2, 5, 10):
        n = int((b - a) // T); R = {}
        for v in V:
            R[v] = np.array([[rmse(z[i, 5:8], np.column_stack([np.interp(z[i, 0], g[:, 0], g[:, j]) for j in (1, 2, 3)])) for c in range(n) for i in [(z[:, 0] >= a + c * T) & (z[:, 0] < a + (c + 1) * T)]] for z in Z[v]]).mean(0)
            print(f'  {T:2d} s {v.split("/")[1]:18s} mean {R[v].mean():.2f}  segments worse than reference {(R[v] > R[V[0]]).sum()}/{n}', R[v].round(2) if T > 2 else '')
