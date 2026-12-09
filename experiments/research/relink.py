"""Offline re-link measurement on recorded baseline tracks; definitions in RESEARCH_LOG.md, section A"""
import sys, csv, numpy as np, cv2
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; rng = np.random.default_rng(0); cv2.setNumThreads(1)
K = np.array([[748.2795492349136, 0, 490.64767834480904], [0, 748.3063076523761, 506.27250845753406], [0, 0, 1]]); D = np.array([0.019121168898463155, -0.005217096042982034, 0.018410447034539666, -0.010799031642166947])
Ric = np.array([[6.295795024646722e-06, -0.9999863544197882, -0.00522407260522784], [-0.9999632670292358, 3.848081385060542e-05, -0.008571062445491858], [0.008571146514937223, 0.005223934671173862, -0.9999496217079993]])
s = sys.argv[1]; I = np.loadtxt(f'{W}/data/raw/{s}/imu_data.txt')[:, :7]; I[:, 0] *= 1e-6; st = np.loadtxt(f'{W}/data/raw/{s}/left_images/image_timestamps_left.txt') * 1e-6; ex = np.loadtxt(f'{W}/data/raw/{s}/left_images/image_exposures_left.txt') * 1e-6
def rot(a, b):
    G = np.eye(3); n = max(2, int(abs(b - a) / .0025)); h = (b - a) / n
    for i in range(n): G = cv2.Rodrigues(-(Ric.T @ np.array([np.interp(a + (i + .5) * h, I[:, 0], I[:, j]) for j in (1, 2, 3)])) * h)[0] @ G
    return G
und = lambda p: cv2.fisheye.undistortPoints(np.float64(p).reshape(-1, 1, 2), K, D).reshape(-1, 2)
def warp(p, G): r = np.c_[und(p), np.ones(len(p))] @ G.T; return cv2.fisheye.distortPoints((r[:, :2] / r[:, 2:]).reshape(-1, 1, 2), K, D).reshape(-1, 2)
img = {}
def im(k):
    if k not in img: img[k] = cv2.imread(f'{W}/data/raw/{s}/left_images/{k:05d}.jpg', 0)
    return img[k]
PR = {}
def kernel(k, p):
    if k not in PR: PR[k] = [rot(st[k], st[k] + ex[k] * q / 8) for q in range(-4, 5)]
    d = np.array([warp(p[None], G)[0] for G in PR[k]]) - p; h = int(np.ceil(np.abs(d).max())) + 1; q = (np.arange(200) + .5) * 8 / 200; i = q.astype(int); d = d[i] + (q - i)[:, None] * (d[i + 1] - d[i]); Z = np.zeros((2 * h + 1, 2 * h + 1), np.float32); x = h - d; i = x.astype(int); f = x - i
    for u, v, c in ((0, 0, (1 - f[:, 0]) * (1 - f[:, 1])), (1, 0, f[:, 0] * (1 - f[:, 1])), (0, 1, (1 - f[:, 0]) * f[:, 1]), (1, 1, f[:, 0] * f[:, 1])): np.add.at(Z, (i[:, 1] + v, i[:, 0] + u), c / 200)
    return Z
TC = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, .01)
def link(k0, p0, k1, g):
    """position in image k1 or None"""
    if (g < 30).any() or (g > 993).any(): return None
    h = 60; c0, c1 = np.round(p0), np.round(g); A = cv2.getRectSubPix(im(k0), (121, 121), tuple(map(float, c0))); B = cv2.getRectSubPix(im(k1), (121, 121), tuple(map(float, c1))); A, B = cv2.filter2D(A, -1, kernel(k1, g)), cv2.filter2D(B, -1, kernel(k0, p0))
    a = np.float32(p0 - c0 + h).reshape(1, 1, 2); b, ok, _ = cv2.calcOpticalFlowPyrLK(A, B, a, np.float32(g - c1 + h).reshape(1, 1, 2).copy(), winSize=(15, 15), maxLevel=3, criteria=TC, flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    if not ok[0, 0] or np.linalg.norm(b[0, 0] - h + c1 - g) > 20: return None
    r, ok, _ = cv2.calcOpticalFlowPyrLK(B, A, b, (b - np.float32(g - c1 + h) + a).copy(), winSize=(15, 15), maxLevel=3, criteria=TC, flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    if not ok[0, 0] or np.linalg.norm(r - a) > 1: return None
    u, v = [cv2.getRectSubPix(x.astype(np.float32), (21, 21), tuple(map(float, q[0, 0]))).ravel() for x, q in ((A, a), (B, b))]; u, v = u - u.mean(), v - v.mean()
    return b[0, 0] - h + c1 if u @ v > .8 * np.sqrt((u @ u) * (v @ v)) + 1e-9 else None
F = {}
for o in csv.DictReader(open(f'{W}/runs/lowblur/{s}/observations.csv')):
    if float(o['time']) < 22: F.setdefault(int(np.abs(st - float(o['time'])).argmin()), {})[int(o['feature_id'])] = np.array([float(o['before_x']), float(o['before_y'])])
def geometry(a, b):
    """offset field and epipolar distance function from points present in frames a and b"""
    c = sorted(F[a].keys() & F.get(b, {}).keys())
    if len(c) < 5: return None, None
    G = rot(st[a], st[b]); P, Q = np.array([F[a][i] for i in c]), np.array([F[b][i] for i in c]); w = warp(P, G); E = None
    if len(c) >= 15:
        E, m = cv2.findEssentialMat(und(P), und(Q), np.eye(3), cv2.RANSAC, .999, .7 / 748); E = None if E is None or E.shape != (3, 3) else E
    def dist(p, q):
        x, y = np.r_[und(p)[0], 1], np.r_[und(q)[0], 1]; l, m = E @ x, E.T @ y; return 748 * abs(y @ l) / np.sqrt(l[0] ** 2 + l[1] ** 2 + m[0] ** 2 + m[1] ** 2)
    return (w, Q - w), (dist if E is not None else None)
def predict(p, G, o):
    g = warp(p[None], G)[0]
    return g if o is None else g + np.median(o[1][np.argsort(((o[0] - g) ** 2).sum(1))[:8]], 0)
C = {}; pyr = {}
N = dict(lost=0, inside=0); L1, L2, DE, KN, dl, few = [], [], [0, 0], [], [], [0, 0]; ks = sorted(F)
for a in ks:
    if a + 1 not in F: continue
    b = a + 1; G = rot(st[a], st[b]); o, dist = geometry(a, b); o2, dist2 = geometry(a, a + 2) if a + 2 in F else (None, None)
    # why lost: 'spacing' = removed by OpenVINS because an earlier point sits in the same 15 px cell or too close to the border; otherwise plain KLT again (start at the old pixel, 5 levels)
    cell, crowd = set(), set()
    for i, p in F[a].items():
        c = (int(p[0] / 15), int(p[1] / 15))
        if c in cell: crowd.add(i)
        cell.add(c)
    gone = [i for i in F[a] if i not in F[b]]; kl = {}
    if gone:
        P0 = np.float32([F[a][i] for i in gone]).reshape(-1, 1, 2); P1, ok, _ = cv2.calcOpticalFlowPyrLK(im(a), im(b), P0, P0.copy(), winSize=(15, 15), maxLevel=5, criteria=TC, flags=cv2.OPTFLOW_USE_INITIAL_FLOW); kl = {i: P1[j, 0] if ok[j, 0] else None for j, i in enumerate(gone)}
    for i, p in F[a].items():
        if i in F[b]:
            if rng.random() < .15 and o is not None:   # known point: leave it out of its own prediction
                j = np.abs(o[0] + o[1] - F[b][i]).sum(1) > 1e-6; q = link(a, p, b, predict(p, G, (o[0][j], o[1][j]))); KN.append(np.nan if q is None else np.linalg.norm(q - F[b][i]))
            continue
        N['lost'] += 1; g = predict(p, G, o)
        if not np.isfinite(g).all() or (g < 30).any() or (g > 993).any(): continue
        N['inside'] += 1; q = link(a, p, b, g); few[0] += o is None; few[1] += o is None and q is not None
        z = kl[i]; y = 'spacing' if i in crowd else 'KLT failed' if z is None else 'no geometry' if dist is None else 'epipolar outlier' if dist(p, z) > 2 else 'KLT fine'; y = C.setdefault(y, []); y.append(np.nan if q is None else dist(p, q) if dist else -1)
        if q is not None: L1.append(dist(p, q) if dist else np.nan)
        elif a + 2 in F:
            g2 = predict(p, rot(st[a], st[a + 2]), o2); q = link(a, p, a + 2, g2) if np.isfinite(g2).all() else None
            if q is not None: L2.append(dist2(p, q) if dist2 else np.nan)
        t = rng.uniform(0, 6.28); z = g + rng.uniform(45, 65) * np.array([np.cos(t), np.sin(t)])
        if (z > 30).all() and (z < 993).all(): DE[0] += 1; DE[1] += link(a, p, b, z) is not None
    img.pop(a - 1, None)
L1, L2, KN = map(np.array, (L1, L2, KN)); f = lambda x: f'{len(x)} ({100 * len(x) / N["inside"]:.0f}% of inside); epipolar checked {np.isfinite(x).sum()}: <1 px {np.nanmean(x[np.isfinite(x)] < 1):.2f}, <2 px {np.nanmean(x[np.isfinite(x)] < 2):.2f}, >5 px {np.nanmean(x[np.isfinite(x)] > 5):.2f}'
print(f'{s}: lost {N["lost"]}, predicted inside {N["inside"]} (without neighbours {few[0]}, linked {few[1]})\n  linked in the same frame {f(L1)}\n  linked one frame later {f(L2)}\n  decoys accepted {DE[1]}/{DE[0]} = {DE[1] / DE[0]:.3f}\n  known points: linked {np.isfinite(KN).mean():.2f} of {len(KN)}, distance to KLT median {np.nanmedian(KN):.2f} px, >2 px {np.mean(KN[np.isfinite(KN)] > 2):.3f}')

for k, v in sorted(C.items()): v = np.array(v); l = np.isfinite(v); print(f'  lost because: {k:17s} {len(v):5d} ({len(v) / N["inside"]:.2f}) linked same frame {l.mean():.2f}, of these epipolar <1 px {np.mean(np.abs(v[l]) < 1) if l.any() else 0:.2f}, linked and <1 px {np.sum(np.abs(v[l]) < 1)}')
