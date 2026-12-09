"""Filter-free: frame-to-frame rotation from the tracked points (epipolar, robust) against the integrated gyro. d = vision minus gyro (camera frame, rad). Which model explains d?"""
import sys, csv, numpy as np, cv2
from scipy.optimize import least_squares
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
K = np.array([[748.2795492349136, 0, 490.64767834480904], [0, 748.3063076523761, 506.27250845753406], [0, 0, 1]]); D = np.array([0.019121168898463155, -0.005217096042982034, 0.018410447034539666, -0.010799031642166947])
Ric = np.array([[6.295795024646722e-06, -0.9999863544197882, -0.00522407260522784], [-0.9999632670292358, 3.848081385060542e-05, -0.008571062445491858], [0.008571146514937223, 0.005223934671173862, -0.9999496217079993]])
for s in sys.argv[1:]:
    I = np.loadtxt(f'{W}/data/raw/{s}/imu_data.txt')[:, :7]; I[:, 0] *= 1e-6; w = lambda t: Ric.T @ np.array([np.interp(t, I[:, 0], I[:, j]) for j in (1, 2, 3)]); F = {}
    for o in csv.DictReader(open(f'{W}/runs/lowblur/{s}/observations.csv')): F.setdefault(float(o['time']), {})[int(o['feature_id'])] = (float(o['before_x']), float(o['before_y']), float(o['exposure_s']), float(o['blur_px']))
    T = sorted(F); R = []
    for a, b in zip(T[:-1], T[1:]):
        c = sorted(F[a].keys() & F[b].keys())
        if b > 22 or b - a > .06 or len(c) < 25: continue
        ray = lambda t: np.c_[cv2.fisheye.undistortPoints(np.array([F[t][i][:2] for i in c]).reshape(-1, 1, 2), K, D).reshape(-1, 2), np.ones(len(c))]
        x, y = ray(a), ray(b); G = np.eye(3); n = 20; h = (b - a) / n
        for i in range(n): G = cv2.Rodrigues(-w(a + (i + .5) * h) * h)[0] @ G
        def f(p):
            q = cv2.Rodrigues(p[:3])[0] @ G; t = np.array([np.sin(p[3]) * np.cos(p[4]), np.sin(p[3]) * np.sin(p[4]), np.cos(p[3])]); E = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]]) @ q; l, m = x @ E.T, y @ E
            return 748 * (y * l).sum(1) / np.sqrt(l[:, 0] ** 2 + l[:, 1] ** 2 + m[:, 0] ** 2 + m[:, 1] ** 2)
        z = min((least_squares(f, [0, 0, 0, u, v], loss='cauchy', f_scale=.5, max_nfev=40) for u, v in ((1.5, 0), (1.5, 1.6), (.3, 0), (1.5, .8), (1.5, 2.4))), key=lambda z: z.cost)
        C = np.linalg.pinv(z.jac.T @ z.jac)[:3, :3] * np.median(np.abs(z.fun)) ** 2 * 2.2; e0, e1 = F[a][c[0]][2], F[b][c[0]][2]; w0, w1 = w(a), w(b)
        th = -cv2.Rodrigues(G)[0][:, 0]; R.append((b, np.median([F[b][i][3] for i in c]), len(c), np.median(np.abs(z.fun))) + tuple(-z.x[:3]) + tuple(np.sqrt(np.diag(C))) + tuple(th) + tuple(w1 - w0) + tuple(e1 * w1 - e0 * w0) + (b - a,))
    R = np.array(R); d, sd, th, dw, ew, dt = R[:, 4:7], R[:, 7:10], R[:, 10:13], R[:, 13:16], R[:, 16:19], R[:, 19]; N = len(R); Z = lambda q: np.median(np.abs(q - np.median(q, 0)), 0) * 1.48 * 1e3
    print(f'{s}: {N} steps, epipolar residual median {np.median(R[:, 3]):.2f} px; vision-gyro rotation mrad robust sd {Z(d).round(2)}, vision formal sd {np.median(sd, 0).round(2) if 0 else (1e3 * np.median(sd, 0)).round(2)}, gyro noise model {1e3 * 8.45e-5 * np.sqrt(.05):.3f}')
    B = np.kron(dt[:, None], np.eye(3)); M = np.hstack([np.kron(th[:, [j]], np.eye(3)) for j in range(3)]); m1, m2 = dw.reshape(-1, 1), ew.reshape(-1, 1); Y = d.reshape(-1); V = np.maximum(sd.reshape(-1), 1e-4); blk = np.repeat((R[:, 0] // 2).astype(int) % 5, 3)
    def fit(X, i):
        v = 1 / V[i]
        for _ in range(20): p = np.linalg.lstsq(X[i] * v[:, None], Y[i] * v, rcond=None)[0]; e = np.abs(Y[i] - X[i] @ p) / V[i]; v = 1 / V[i] / np.sqrt(1 + (e / 2) ** 2)
        return p
    for nm, X in (('bias only', B), ('+time offset', np.hstack([B, m1])), ('+exposure x offset', np.hstack([B, m2])), ('+scale/misalignment', np.hstack([B, M])), ('+all', np.hstack([B, M, m1, m2]))):
        q = np.zeros(len(Y))
        for k in range(5): q[blk == k] = Y[blk == k] - X[blk == k] @ fit(X, blk != k)
        p = fit(X, np.ones(len(Y), bool)); ex = {'+time offset': f'dt {1e3 * p[-1]:.3f} ms', '+exposure x offset': f'fraction {p[-1]:.3f}', '+all': f'dt {1e3 * p[-2]:.3f} ms fraction {p[-1]:.3f}', '+scale/misalignment': 'M % ' + str((100 * p[3:12].reshape(3, 3).T).round(2).tolist()) if len(p) > 11 else ''}.get(nm, '')
        print(f'  {nm:20s} held-out residual mrad {1.48e3 * np.median(np.abs(q)):.3f}  |q/sd| median {np.median(np.abs(q) / V) * 1.48:.2f}  {ex}')
