"""Leave-one-out gate test on a gate dump (OV_GATE_DUMP). For each track: re-estimate the clone poses from the other tracks of the same update with prior K*P (robust weights), then repeat the chi2 test.
Control 'pose-shaped': same residual length, drawn from H chol(P) noise (a track error that happens to look like a pose error). Control 'random': same residual length, random direction (how often would a track-specific error of that size pass?). argv: runs/lowblur/<name>:<sequence> ..."""
import sys, csv, numpy as np
from scipy.stats import chi2 as X2
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; rng = np.random.default_rng(0)
def read(f):
    d = np.fromfile(f); i = 0; U = []
    def take(n):
        nonlocal i; i += n; return d[i - n:i]
    while i < len(d):
        k = take(1)[0]
        if k == -3: U[-1]["tracks"][-1]["p"] = take(4)[1:]
        elif k == -1:
            t, n = take(2); c = take(9 * int(n)).reshape(-1, 9); N = int(take(1)[0]); U.append(dict(t=t, clones=c, P=take(N * N).reshape(N, N), tracks=[]))
        else:
            f_, r, c, x, th = take(5); r, c = int(r), int(c); ids = take(c).astype(int); H = take(r * c).reshape(c, r).T; U[-1]['tracks'].append(dict(id=int(f_), chi2=x, th=th, ids=ids, H=H, r=take(r).copy()))
    return U
def test(H, r, P): return r @ np.linalg.solve(H @ P @ H.T + np.eye(len(r)), r)
def robust(P, H, r):
    """posterior mean, covariance from a list of tracks; weight per track = min(1, 2 dof / residual^2), 8 iterations"""
    L = np.linalg.cholesky(P + 1e-14 * np.eye(len(P))); G = [h @ L for h in H]; GG = np.array([g.T @ g for g in G]); gr = np.array([g.T @ q for g, q in zip(G, r)]); w = np.ones(len(H))
    for _ in range(8):
        A = np.eye(len(P)) + np.tensordot(w, GG, 1); y = np.linalg.solve(A, w @ gr); w = np.array([min(1, 2 * len(q) / max(1e-9, ((q - g @ y) ** 2).sum())) for g, q in zip(G, r)])
    return L @ y, L @ np.linalg.inv(A) @ L.T
def analyse(name, K):
    U = read(f'{W}/runs/lowblur/{name}.gate'); t0 = U[0]['t'] + 1; R = []
    for u in U:
        if not (t0 < u['t'] < 22) or len(u['tracks']) < 8: continue   # at least 7 other tracks
        ix = np.concatenate([np.arange(6) + int(c) for c in u['clones'][:, 1]]); pos = {j: k for k, j in enumerate(ix)}; P = u['P'][np.ix_(ix, ix)]; H = []
        for q in u['tracks']: h = np.zeros((len(q['r']), len(ix))); h[:, [pos[j] for j in q['ids']]] = q['H']; H.append(h)
        r = [q['r'] for q in u['tracks']]; LP = np.linalg.cholesky(P + 1e-14 * np.eye(len(P)))
        for k, q in enumerate(u['tracks']):
            o = [j for j in range(len(H)) if j != k]; x, C = robust(K * P, [H[j] for j in o], [r[j] for j in o]); n = len(r[k]); z = rng.normal(size=n); z *= np.linalg.norm(r[k]) / np.linalg.norm(z); y = H[k] @ (LP @ rng.normal(size=len(P))); y *= np.linalg.norm(r[k]) / np.linalg.norm(y)
            R.append((u['t'], q['id'], n, q['chi2'], q['th'], test(H[k], r[k] - H[k] @ x, C), test(H[k], z - H[k] @ x, C), r[k] @ r[k], test(H[k], r[k], P), test(H[k], y - H[k] @ x, C)))
    return np.array(R)
if __name__ == '__main__':
    for a in sys.argv[1:]:
        name, s = a.split(':'); L = {}
        for o in csv.DictReader(open(f'{W}/runs/lowblur/{name}/observations.csv')): L.setdefault(int(o['feature_id']), []).append((float(o['time']), float(o['blur_px'])))
        for K in (100, 1e4):
            R = analyse(name, K); B = np.array([np.mean([b for t, b in L.get(int(i), [(0, np.nan)]) if t <= T + 1e-6 and t > T - .65]) for T, i in R[:, :2]]); rej = R[:, 3] > R[:, 4]
            print(f'{name} prior x{K:g}: {len(R)} tracks, chi2 reproduced to {np.abs(R[:, 8] - R[:, 3]).max():.1e}; streak bin | n | rejected | of the rejected: pass after others fix the pose, random control | accepted: still pass | all: pass | fails even with R only')
            for lo, hi in ((0, 2), (2, 6), (6, 13), (13, 99), (0, 99)):
                m = (B >= lo) & (B < hi); j = m & rej; ok = R[:, 5] <= R[:, 4]
                if m.sum() > 20: print(f'  {lo:2d}-{hi:2d} | {m.sum():4d} | {rej[m].mean():.2f} | {ok[j].mean():.2f}, {(R[j, 6] <= R[j, 4]).mean():.2f}, pose-shaped {(R[j, 9] <= R[j, 4]).mean():.2f} | {ok[m & ~rej].mean():.2f} | {ok[m].mean():.2f} | median |r|^2/dof rejected {np.median(R[j, 7] / R[j, 2]):.1f} after {np.median(R[j, 5] / R[j, 2]):.1f}')
