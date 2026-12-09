"""Feature accuracy with known truth. Sharp real frames (mocap-6dof) are moved and exposed with the real gyro signal and real exposure
times of consecutive mocap-shake frames. A global image shift N(0, 5 px) in frame B stands for translation that the gyro does not predict.
Methods: klt (start at old pixel, as OpenVINS), gyro (start at gyro prediction), cross (gyro start, A*kB against B*kA)."""
import sys
import cv2, yaml
import numpy as np
from multiprocessing import Pool
cv2.setNumThreads(1)
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
cam = yaml.safe_load(open(f'{W}/data/converted/mocap-shake/config/kalibr_imucam_chain.yaml').read().split('---\n')[1])['cam0']
fx, fy, cx, cy = cam['intrinsics']; K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]); D = np.array(cam['distortion_coeffs'])
R_CI = np.array(cam['T_imu_cam'])[:3, :3].T
imu = np.loadtxt(f'{W}/data/raw/mocap-shake/imu_data.txt'); ti = imu[:, 0] / 1e6; w_c = imu[:, 1:4] @ R_CI.T
t_img = np.loadtxt(f'{W}/data/raw/mocap-shake/left_images/image_timestamps_left.txt') / 1e6
expo = np.loadtxt(f'{W}/data/raw/mocap-shake/left_images/image_exposures_left.txt') / 1e6

def rot(t0, t1):
    """R mapping camera-frame rays at t0 to camera-frame rays at t1 (t1 may be before t0)"""
    n = max(2, int(abs(t1 - t0) / .0005) + 1); g = np.linspace(t0, t1, n); R = np.eye(3)
    for a, b in zip(g[:-1], g[1:]):
        w = np.array([np.interp(.5 * (a + b), ti, w_c[:, j]) for j in range(3)])
        R = cv2.Rodrigues(-w * (b - a))[0] @ R
    return R
def rays(p): return np.column_stack([cv2.fisheye.undistortPoints(p.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2), np.ones(len(p))])
def proj(r): return cv2.fisheye.distortPoints((r[:, :2] / r[:, 2:]).reshape(-1, 1, 2), K, D).reshape(-1, 2)

U, V = np.meshgrid(np.arange(1024.), np.arange(1024.)); GRID = rays(np.column_stack([U.ravel(), V.ravel()]))
def expose(S, Rs, shift):
    """mean over the exposure of S seen through camera rotations Rs (S rays -> camera rays)"""
    acc = np.zeros((1024, 1024), np.float32)
    for R in Rs:
        m = proj(GRID @ R).astype(np.float32).reshape(1024, 1024, 2)         # rows: R^T r
        if shift is not None: m = cv2.warpAffine(m, np.float32([[1, 0, shift[0]], [0, 1, shift[1]]]), (1024, 1024), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        acc += cv2.remap(S, m[..., 0], m[..., 1], cv2.INTER_CUBIC, borderMode=cv2.BORDER_REFLECT)
    return acc / len(Rs)
def kernel(path):
    """convolution kernel of a displacement path, flipped because filter2D correlates"""
    h = int(np.ceil(np.abs(path).max())) + 1; k = np.zeros((2 * h + 1, 2 * h + 1), np.float32)
    g = np.linspace(0, len(path) - 1, 200); q = h - np.column_stack([np.interp(g, range(len(path)), path[:, j]) for j in (0, 1)])
    i = np.floor(q).astype(int); f = q - i
    for dx in (0, 1):
        for dy in (0, 1): np.add.at(k, (i[:, 1] + dy, i[:, 0] + dx), np.abs(1 - dx - f[:, 0]) * np.abs(1 - dy - f[:, 1]))
    return k / k.sum()

LK = dict(winSize=(15, 15), criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 30, .01), flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
def job(a):
    src, i, seed = a; rng = np.random.RandomState(seed)
    S = cv2.imread(f'{W}/data/raw/mocap-6dof/left_images/{src:05d}.jpg', 0).astype(np.float32)
    t0, t1, e0, e1 = t_img[i], t_img[i + 1], expo[i], expo[i + 1]
    R01 = rot(t0, t1); shift = rng.randn(2) * 5
    def path(t, e): return [rot(t, t + e * s) for s in np.linspace(-.5, .5, 33)]
    PA, PB = path(t0, e0), path(t1, e1)
    noisy = lambda I: np.clip(np.rint(I + rng.randn(1024, 1024) * 2), 0, 255).astype(np.uint8)
    A = noisy(expose(S, PA, None)); B = noisy(expose(S, [P @ R01 for P in PB], shift))
    kp = cv2.FastFeatureDetector_create(20).detect(A); kp.sort(key=lambda k: -k.response)
    p0 = []
    for k in kp:
        if all(abs(k.pt[0] - q[0]) > 15 or abs(k.pt[1] - q[1]) > 15 for q in p0): p0.append(k.pt)
        if len(p0) == 200: break
    if len(p0) < 20: return np.zeros((0, 13))
    p0 = cv2.cornerSubPix(A, np.float32(p0).reshape(-1, 1, 2), (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 20, .001)).reshape(-1, 2)
    r0 = rays(p0); pred = proj(r0 @ R01.T); true = pred + shift
    ok = ((true > 60) & (true < 963) & (p0 > 60) & (p0 < 963) & (pred > 60) & (pred < 963)).all(1); p0, r0, pred, true = p0[ok], r0[ok], pred[ok], true[ok]
    if not len(p0): return np.zeros((0, 13))
    dA = np.stack([proj(r0 @ P.T) for P in PA], 1); dA -= dA[:, 16:17]
    r1 = rays(pred); dB = np.stack([proj(r1 @ P.T) for P in PB], 1); dB -= dB[:, 16:17]
    res = []
    for start in (p0, pred):
        q, s, _ = cv2.calcOpticalFlowPyrLK(A, B, p0.astype(np.float32), start.astype(np.float32).copy(), maxLevel=5, **LK)
        res.append((q - true, s.ravel()))
    e, s = np.zeros_like(true), np.zeros(len(true))
    for j in range(len(p0)):
        ca, cb = np.rint(p0[j]).astype(int), np.rint(pred[j]).astype(int); h = 60
        a = cv2.filter2D(A[ca[1]-h:ca[1]+h+1, ca[0]-h:ca[0]+h+1], cv2.CV_32F, kernel(dB[j])); b = cv2.filter2D(B[cb[1]-h:cb[1]+h+1, cb[0]-h:cb[0]+h+1], cv2.CV_32F, kernel(dA[j]))
        q, st, _ = cv2.calcOpticalFlowPyrLK(np.rint(a).astype(np.uint8), np.rint(b).astype(np.uint8), np.float32([[p0[j] - ca + h]]), np.float32([[pred[j] - cb + h]]), maxLevel=3, **LK)
        e[j] = q.ravel() - h + cb - true[j]; s[j] = st[0, 0]
    res.append((e, s))
    LA, LB = np.linalg.norm(dA[:, -1] - dA[:, 0], axis=1), np.linalg.norm(dB[:, -1] - dB[:, 0], axis=1)
    d = dB[:, -1] - dB[:, 0]; d /= np.linalg.norm(d, axis=1)[:, None] + 1e-9; n = np.column_stack([-d[:, 1], d[:, 0]])
    cols = [np.full(len(p0), i), LA, LB, np.linalg.norm(pred - p0, axis=1)]
    for e, s in res: cols += [(e * d).sum(1), (e * n).sum(1), s]
    return np.column_stack(cols)

if __name__ == '__main__':
    g6 = np.loadtxt(f'{W}/data/raw/mocap-6dof/imu_data.txt'); t6 = np.loadtxt(f'{W}/data/raw/mocap-6dof/left_images/image_timestamps_left.txt'); e6 = np.loadtxt(f'{W}/data/raw/mocap-6dof/left_images/image_exposures_left.txt') / 1e6
    L6 = np.interp(t6, g6[:, 0], np.linalg.norm(g6[:, 1:4], axis=1)) * e6 * 748
    sharp = [k for k in range(40, len(t6)) if L6[k] < .25]
    pairs = list(range(30, len(t_img) - 2, 4)); print(len(sharp), 'sharp sources,', len(pairs), 'shake frame pairs')
    with Pool(int(sys.argv[1])) as p: X = np.concatenate(p.map(job, [(sharp[(7 * j) % len(sharp)], i, j) for j, i in enumerate(pairs)], chunksize=1))
    np.save(f'{W}/research/synth_blur.npy', X)
    L = np.maximum(X[:, 1], X[:, 2])
    print('streak bin = max of the two frames; ok = LK status and error < 3 px; sd = 1.48 MAD of ok, px, along/across streak of B')
    for lo, hi in ((0, 1), (1, 3), (3, 6), (6, 12), (12, 20), (20, 99)):
        m = (L >= lo) & (L < hi); r = f'L {lo:2d}-{hi:2d} n={m.sum():5d} flow {np.median(X[m, 3]):5.0f} px'
        for name, c in (('klt', 4), ('gyro', 7), ('cross', 10)):
            ok = m & (X[:, c + 2] > 0) & (np.hypot(X[:, c], X[:, c + 1]) < 3)
            r += f' | {name} ok {100 * ok.sum() / m.sum():5.1f}% sd {1.48 * np.median(np.abs(X[ok, c])):.3f}/{1.48 * np.median(np.abs(X[ok, c + 1])):.3f}'
        print(r)
