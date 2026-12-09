"""left/right matches of the same feature at the same time against the released stereo calibration: signed vertical (perpendicular to epipolar line) error px, by image region; per streak bin"""
import sys, csv, json, numpy as np, yaml, cv2
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for n in sys.argv[1:]:
    s = n.split('-stereo')[0]; c = yaml.safe_load(open(f'{W}/configs/stereo/{s}/config/kalibr_imucam_chain.yaml').read().split('---')[1]); T = [np.array(c[k]['T_imu_cam']) for k in ('cam0', 'cam1')]; X = np.linalg.inv(T[1]) @ T[0]; t, R = X[:3, 3], X[:3, :3]; E = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]]) @ R
    def und(p, k): i = c[k]['intrinsics']; return np.c_[cv2.fisheye.undistortPoints(np.float64(p).copy(order="C").reshape(-1, 1, 2), np.array([[i[0], 0, i[2]], [0, i[1], i[3]], [0, 0, 1]]), np.array(c[k]['distortion_coeffs'])).reshape(-1, 2), np.ones(len(p))]
    F = [{}, {}]
    for o in csv.DictReader(open(f'{W}/runs/lowblur/{n}/observations.csv')): F[int(o['camera'])][o['time'], o['feature_id']] = (float(o['before_x']), float(o['before_y']), float(o['blur_px']))
    k = sorted(F[0].keys() & F[1].keys()); L, Q = np.array([F[0][i] for i in k]), np.array([F[1][i] for i in k]); age = {}; A = np.array([age.setdefault(i[1], []).append(1) or len(age[i[1]]) for i in sorted(k, key=lambda i: float(i[0]))]); B = {i: a for i, a in zip(sorted(k, key=lambda i: float(i[0])), A)}; A = np.array([B[i] for i in k])
    x, y = und(L[:, :2], 'cam0'), und(Q[:, :2], 'cam1'); l, m = x @ E.T, y @ E; e = 745 * (y * l).sum(1) / np.linalg.norm(l[:, :2], axis=1)
    print(f'{n}: baseline m {np.linalg.norm(t):.3f}, pairs {len(k)}, epipolar error px median {np.median(e):+.2f}, robust sd {1.48 * np.median(np.abs(e - np.median(e))):.2f}, |e|>2: {np.mean(np.abs(e) > 2):.3f}'); print('  by pair age (frames) 1,2-3,4-9,10+: median |e|', [np.median(np.abs(e[(A >= a) & (A < b)])).round(2) for a, b in ((1, 2), (2, 4), (4, 10), (10, 999)) if ((A >= a) & (A < b)).any()], ' share>2', [np.mean(np.abs(e[(A >= a) & (A < b)]) > 2).round(2) for a, b in ((1, 2), (2, 4), (4, 10), (10, 999)) if ((A >= a) & (A < b)).any()])
    print('  signed median by left image 3x3 cell', [[float(np.median(e[g]).round(2)) if g.sum() > 20 else None for i in range(3) for g in [(L[:, 0] // 342 == i) & (L[:, 1] // 342 == j)]] for j in range(3)])
