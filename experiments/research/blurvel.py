"""Falsifying test: does cross-blur consistency between adjacent frames carry the camera velocity? Definitions in RESEARCH_LOG.md (work package 3, candidate a)"""
import sys, csv, numpy as np, cv2
from multiprocessing import Pool
sys.path.insert(0, '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research'); from loo_gate import read, W
from full_streak_geo import RGI, Ric, pic, K, D
cv2.setNumThreads(1); s = sys.argv[1]; n = f'{s}-stereocheck-22'
I = np.loadtxt(f'{W}/data/raw/{s}/imu_data.txt')[:, :7]; I[:, 0] *= 1e-6; st, ex = [np.loadtxt(f'{W}/data/raw/{s}/left_images/image_{k}_left.txt') * 1e-6 for k in ('timestamps', 'exposures')]; S = np.loadtxt(f'{W}/runs/lowblur/{n}.txt'); g = np.loadtxt(f'{W}/data/converted/{s}/groundtruth_imu.tum')
P = {}
for u in read(f'{W}/runs/lowblur/{n}.gate'):
    for q in u['tracks']:
        if q['chi2'] <= q['th']: P.setdefault(q['id'], []).append((u['t'], q['p']))
F = {}
for o in csv.DictReader(open(f'{W}/runs/lowblur/{n}/observations.csv')):
    if o['camera'] == '0' and int(o['feature_id']) in P: F.setdefault(int(np.abs(st - float(o['time'])).argmin()), {})[int(o['feature_id'])] = np.array([float(o['before_x']), float(o['before_y'])])
proj = lambda X: cv2.fisheye.distortPoints((X[:, :2] / X[:, 2:]).copy().reshape(-1, 1, 2), K, D).reshape(-1, 2)
ray = lambda p: np.c_[cv2.fisheye.undistortPoints(np.float64(p).copy().reshape(-1, 1, 2), K, D).reshape(-1, 2), np.ones(len(p))]
def state(k):
    i = np.abs(S[:, 0] - st[k]).argmin()
    if abs(S[i, 0] - st[k]) > .002: return None
    G = RGI(S[i, 1:5]); w = np.array([np.interp(st[k] + d, I[:, 0], I[:, j]) for d in np.linspace(-.5, .5, 9) * ex[k] for j in (1, 2, 3)]).reshape(-1, 3).mean(0) - S[i, 11:14]
    return dict(Rcg=Ric.T @ G, c=S[i, 5:8] + G.T @ pic, w=Ric.T @ w, lever=G.T @ np.cross(w, pic), v=S[i, 8:11], e=ex[k], k=k, G=G)
def kern(d):
    h = int(np.ceil(np.abs(d).max() / 2)) + 1; q = (np.arange(64) + .5) / 64 - .5; x = h + q[:, None] * d; i = x.astype(int); f = x - i; Z = np.zeros((2 * h + 1, 2 * h + 1), np.float32)
    for u, v, c in ((0, 0, (1 - f[:, 0]) * (1 - f[:, 1])), (1, 0, f[:, 0] * (1 - f[:, 1])), (0, 1, (1 - f[:, 0]) * f[:, 1]), (1, 1, f[:, 0] * f[:, 1])): np.add.at(Z, (i[:, 1] + v, i[:, 0] + u), c / 64)
    return Z
def streak(q, X, vG, rs=1.):
    """pixel streak of camera point X when the IMU moves with world velocity vG"""
    d = -(rs * np.cross(q['w'], X) + q['Rcg'] @ (vG + rs * q['lever'])) * q['e'] / 2; return np.diff(proj(np.array([X - d, X + d])), axis=0)[0]
def pair(a):
    b = a + 1; qa, qb = state(a), state(b)
    if qa is None or qb is None or st[b] > 21: return None
    A, B = [cv2.imread(f'{W}/data/raw/{s}/left_images/{k:05d}.jpg', 0).astype(np.float32) for k in (a, b)]; T = []; dd = np.mgrid[-30:31, -30:31][::-1].reshape(2, -1).T.astype(np.float64)
    for i in F[a].keys() & F[b].keys():
        X3 = min(P[i], key=lambda z: abs(z[0] - st[b]))[1]; Xa, Xb = [q['Rcg'] @ (X3 - q['c']) for q in (qa, qb)]; pa, pb = F[a][i], F[b][i]
        if Xa[2] < .3 or Xb[2] < .3 or min(pa.min(), pb.min()) < 50 or max(pa.max(), pb.max()) > 973 or np.abs(proj(Xa[None])[0] - pa).max() > 4 or np.abs(proj(Xb[None])[0] - pb).max() > 4: continue
        c = ray(np.array([pb, pb + [4, 0], pb + [0, 4]])) * Xb[2]; y = proj((c @ qb['Rcg'] + qb['c'] - qa['c']) @ qa['Rcg'].T); M = np.c_[y[1] - y[0], y[2] - y[0]] / 4; m = (pa + dd @ M.T).astype(np.float32).reshape(61, 61, 2)
        PA = cv2.remap(A, m, None, cv2.INTER_LINEAR); PB = cv2.getRectSubPix(B, (61, 61), tuple(map(float, pb)))
        if PA.max() > 250 or PB.max() > 250 or PB[15:46, 15:46].std() < 6: continue
        T.append((PA, PB, Xa, Xb, np.linalg.inv(M)))
    if len(T) < 10: return None
    han = np.outer(np.hanning(61), np.hanning(61)); fr = np.fft.fftfreq(64); fx, fy = np.meshgrid(fr, fr); keep = (np.hypot(fx, fy) < .25) & (np.hypot(fx, fy) > .02) & ((fy > 0) | ((fy == 0) & (fx > 0))); fx, fy = fx[keep], fy[keep]
    FT = lambda q: np.fft.fft2((q - (q * han).sum() / han.sum()) * han, (64, 64))[keep]; T = [(FT(PA), FT(PB), Xa, Xb, Mi) for PA, PB, Xa, Xb, Mi in T]
    def res(d, rs=1., sg=1.):
        """unbiased towards more blur: A K_b - B K_a in the Fourier domain, divided by its noise level sqrt(K_a^2 + K_b^2) (total least squares over the unknown sharp image); gain and shift projected out"""
        R = []
        for FA, FB, Xa, Xb, Mi in T:
            sb, sa = streak(qb, Xb, sg * qb['v'] + d, rs), Mi @ streak(qa, Xa, sg * qa['v'] + d, rs); Ka, Kb = np.sinc(fx * sa[0] + fy * sa[1]), np.sinc(fx * sb[0] + fy * sb[1]); den = np.sqrt(Ka ** 2 + Kb ** 2 + .01); x, y = FA * Kb / den, FB * Ka / den
            ri = lambda q: np.r_[q.real, q.imag]; Q = np.linalg.qr(np.c_[ri(y), ri(1j * fx * y), ri(1j * fy * y)])[0]; z = ri(x) / np.linalg.norm(FB) * 31; R.append((z - Q @ (Q.T @ z), Q))
        return R
    cost = lambda R: np.array([(r @ r) / 961 for r, _ in R]); true = cost(res(np.zeros(3))); w = 1 / (np.median(true) + true); C = lambda R: float((w * cost(R)).sum())
    out = [C(res(np.zeros(3))), C(res(np.zeros(3), sg=0.)), C(res(np.zeros(3), sg=-1.)), C(res(np.zeros(3), rs=.7)), C(res(np.zeros(3), rs=1.3))]
    d = -qb['v'].copy()   # start from zero velocity in frame b; IMU-consistent change between the frames is kept
    for _ in range(8):
        R0 = res(d); J = [res(d + h) for h in np.eye(3) * .05]; H, y = np.eye(3) * 1e-6, np.zeros(3)
        for p, (r, _) in enumerate(R0): j = np.array([(J[k][p][0] - r) / .05 for k in range(3)]).T; ww = w[p] / (1 + (r @ r / 961) / (4 * np.median(true))); H += ww * j.T @ j; y -= ww * j.T @ r
        dx = np.linalg.solve(H + .02 * np.trace(H) / 3 * np.eye(3), y); dx *= min(1, .4 / np.linalg.norm(dx)); d += dx
        if np.linalg.norm(dx) < .005: break
    t = st[b]; j = slice(*np.searchsorted(g[:, 0], [t - .021, t + .021])); gt = np.polyfit(g[j, 0] - t, g[j, 1:4], 2)[1] if j.stop - j.start >= 5 else np.full(3, np.nan); q = g[np.abs(g[:, 0] - t).argmin(), 4:8]; x, yy, z, ww = q; Rg = np.array([[1 - 2 * (yy * yy + z * z), 2 * (x * yy - z * ww), 2 * (x * z + yy * ww)], [2 * (x * yy + z * ww), 1 - 2 * (x * x + z * z), 2 * (yy * z - x * ww)], [2 * (x * z - yy * ww), 2 * (yy * z + x * ww), 1 - 2 * (x * x + yy * yy)]])
    sk = np.median([np.linalg.norm(streak(qb, Xb, qb['v'])) for _, _, _, Xb, _ in T]); tr = np.median([np.linalg.norm(streak(qb, Xb, qb['v'], 0.)) for _, _, _, Xb, _ in T]); dl = np.median([np.linalg.norm(streak(qb, Xb, qb['v']) - Mi @ streak(qa, Xa, qa['v'])) for _, _, Xa, Xb, Mi in T])
    ev, U = np.linalg.eigh(H); best = U[:, 2]; G = qb['G']
    rt = np.median([np.linalg.norm(streak(qb, Xb, qb['v'])) - np.linalg.norm(streak(qb, Xb, 0 * qb['v'])) + np.linalg.norm(streak(qa, Xa, qa['v'])) - np.linalg.norm(streak(qa, Xa, 0 * qa['v'])) for _, _, Xa, Xb, _ in T])
    return out + [len(T), sk, tr, dl, t] + list(G @ (qb['v'] + d)) + list(Rg.T @ gt) + list(G @ qb['v']) + [best @ (qb['v'] + d), best @ qb['v'], rt]
if __name__ == '__main__':
    with Pool(24) as p: R = [r for r in p.map(pair, [a for a in sorted(F) if a + 1 in F], chunksize=2) if r]
    R = np.array(R); np.save(f'{W}/runs/lowblur/blurvel_{s}.npy', R); c, L, tr, dl = R[:, :5], R[:, 6], R[:, 7], R[:, 8]; e, g_, f = R[:, 10:13], R[:, 13:16], R[:, 16:19]
    for nm, m in (('all', L > 0), ('streak >= 3', L >= 3), ('translation >= 1.5 px', tr >= 1.5), ('streak >= 3, velocity LENGTHENS it', (L >= 3) & (R[:, 21] > .5)), ('streak >= 3, velocity SHORTENS it', (L >= 3) & (R[:, 21] < -.5)), ('streak >= 3, a/b streaks differ >= 3', (L >= 3) & (dl >= 3))):
        if m.sum() < 10: continue
        ok = m & np.isfinite(g_).all(1); E = lambda a, b: 100 * np.median(np.linalg.norm(a[ok] - b[ok], axis=1)); print(f'{s} {nm}: {m.sum()} pairs, patches {np.median(R[m, 5]):.0f}, streak {np.median(L[m]):.1f}, translation part {np.median(tr[m]):.1f} px | true v beats 0: {np.mean(c[m, 0] < c[m, 1]):.2f}, beats -v: {np.mean(c[m, 0] < c[m, 2]):.2f} | rotation x1 beats x.7: {np.mean(c[m, 0] < c[m, 3]):.2f}, x1.3: {np.mean(c[m, 0] < c[m, 4]):.2f} | median |v - mocap| cm/s: blur {E(e, g_):.0f}, stereo filter {E(f, g_):.0f}, zero {E(0 * e, g_):.0f} | best direction: blur vs filter corr {np.corrcoef(R[m, 19], R[m, 20])[0, 1]:.2f}, median error {100 * np.median(np.abs(R[m, 19] - R[m, 20])):.0f}')
