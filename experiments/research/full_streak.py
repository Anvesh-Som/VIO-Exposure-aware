"""stereocheck baseline runs, start 22: streak from rotation only against rotation + translation (stereo-triangulated depth of accepted and rejected tracks, filter velocity). Which predicts backend residuals and gate rejection better?
Streak vector = motion of the projected point during the exposure (camera moving with v_C, rotating with w)."""
import sys, csv, numpy as np
sys.path.insert(0, '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research'); from loo_gate import read, W
Ric = np.array([[6.295795024646722e-06, -0.9999863544197882, -0.00522407260522784], [-0.9999632670292358, 3.848081385060542e-05, -0.008571062445491858], [0.008571146514937223, 0.005223934671173862, -0.9999496217079993]]); pic = np.array([0.009108656374744875, 0.05348659539336455, -0.022135445875025417])
def RGI(q): x, y, z, w = q; s = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]]); v = q[:3]; return (2 * w * w - 1) * np.eye(3) - 2 * w * s + 2 * np.outer(v, v)   # JPL q_GtoI
rank = lambda a: np.argsort(np.argsort(a)).astype(float); rho = lambda a, b: np.corrcoef(rank(a), rank(b))[0, 1]
def part(a, b, c): A = np.c_[np.ones(len(a)), rank(c)]; z = lambda q: rank(q) - A @ np.linalg.lstsq(A, rank(q), rcond=None)[0]; return np.corrcoef(z(a), z(b))[0, 1]
for s in sys.argv[1:]:
    n = f'{s}-stereocheck-22'; I = np.loadtxt(f'{W}/data/raw/{s}/imu_data.txt')[:, :7]; I[:, 0] *= 1e-6; S = np.loadtxt(f'{W}/runs/lowblur/{n}.txt'); U = read(f'{W}/runs/lowblur/{n}.gate'); t0 = U[0]['t'] + 1
    O = {(round(float(o['time']), 4), int(o['feature_id'])): (float(o['blur_px']), float(o['exposure_s'])) for o in csv.DictReader(open(f'{W}/runs/lowblur/{n}/observations.csv')) if o['camera'] == '0'}
    P, pair = {(q['id'], round(q['chi2'], 6)): q['p'] for u in U for q in u['tracks']}, {}; rows = list(csv.DictReader(open(f'{W}/runs/lowblur/{n}/msckf_observations.csv')))
    for r in rows: pair.setdefault((r['feature_id'], r['track_chi2']), set()).add(r['camera'])
    R = []
    for r in rows:
        t = float(r['time']); k = (int(r['feature_id']), round(float(r['track_chi2']), 6)); o = O.get((round(t, 4), k[0]))
        if r['camera'] != '0' or not t0 < t < 21 or o is None or k not in P or len(pair[r['feature_id'], r['track_chi2']]) < 2: continue   # tracks seen by both cameras only
        i = np.abs(S[:, 0] - t).argmin()
        if abs(S[i, 0] - t) > .002: continue
        G = RGI(S[i, 1:5]); w = np.array([np.interp(t, I[:, 0], I[:, j]) for j in (1, 2, 3)]) - S[i, 11:14]; X = Ric.T @ (G @ (P[k] - S[i, 5:8]) - pic); vI = G @ S[i, 8:11] + np.cross(w, pic); wC, vC = Ric.T @ w, Ric.T @ vI
        if X[2] < .2: continue
        pr = lambda d: 748 * np.array([d[0] - X[0] / X[2] * d[2], d[1] - X[1] / X[2] * d[2]]) / X[2] * o[1]; rot, tr = pr(-np.cross(wC, X)), pr(-vC)
        R.append((o[0], np.linalg.norm(rot), np.linalg.norm(tr), np.linalg.norm(rot + tr), np.hypot(float(r['raw_residual_x']), float(r['raw_residual_y'])), int(r['track_gate_passed']) == 0, X[2], hash((r['feature_id'], r['track_chi2']))))
    R = np.array(R); L, rot, tr, full, e, rej = R[:, :6].T; a = rej == 0; print(f'{s}: {len(R)} observations; depth m median {np.median(R[:, 6]):.2f}; check: tracker streak vs rotation part, median ratio {np.median(rot / np.maximum(L, 1e-6)):.2f}')
    print(f'  streak px median rotation {np.median(rot):.2f}, translation {np.median(tr):.2f}, full {np.median(full):.2f}; |full - rotation| median {np.median(np.abs(full - rot)):.2f}, p90 {np.percentile(np.abs(full - rot), 90):.2f}')
    T = np.array([R[g][:, [1, 2, 3, 5]].mean(0) for _, g in ((h, R[:, 7] == h) for h in np.unique(R[:, 7]))]); rng = np.random.default_rng(0); B = np.array([rho(T[i, 2], T[i, 3]) - rho(T[i, 0], T[i, 3]) for i in (rng.integers(0, len(T), len(T)) for _ in range(300))])
    h = R[:, 7]; u, inv = np.unique(h[a], return_inverse=True); ix = [np.where(inv == q)[0] for q in range(len(u))]; la, fa, ea = rot[a], full[a], e[a]; D = []
    for _ in range(200): i = np.concatenate([ix[q] for q in rng.integers(0, len(u), len(u))]); D.append(rho(fa[i], ea[i]) - rho(la[i], ea[i]))
    print(f'  residual size (accepted) rank correlation: rotation {rho(rot[a], e[a]):.3f}, full {rho(full[a], e[a]):.3f}, difference 95% [{np.percentile(D, 2.5):+.3f}, {np.percentile(D, 97.5):+.3f}]; translation part given rotation {part(tr[a], e[a], rot[a]):+.3f}')
    print(f'  gate rejection ({len(T)} tracks, {T[:, 3].mean():.2f} rejected) rank correlation: rotation {rho(T[:, 0], T[:, 3]):.3f}, full {rho(T[:, 2], T[:, 3]):.3f}, difference 95% [{np.percentile(B, 2.5):+.3f}, {np.percentile(B, 97.5):+.3f}]')
