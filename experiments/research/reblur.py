"""reblur.py <sequence> <new name> <exposure ms | adaptive> <electrons at gray 255 for 20 ms, 0 = no noise>: re-expose real frames with the real gyro (rotation only); the native exposure is the lower limit"""
import sys, os, zlib, cv2, yaml, numpy as np
from multiprocessing import Pool
cv2.setNumThreads(1); W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; s, name, mode, full = sys.argv[1:]; full = float(full)
cam = yaml.safe_load(open(f'{W}/data/converted/{s}/config/kalibr_imucam_chain.yaml').read().split('---\n')[1])['cam0']
fx, fy, cx, cy = cam['intrinsics']; K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]); D = np.array(cam['distortion_coeffs']); R_CI = np.array(cam['T_imu_cam'])[:3, :3].T
src, dst = f'{W}/data/raw/{s}', f'{W}/data/raw/{name}'; imu = np.loadtxt(src + '/imu_data.txt'); ti = imu[:, 0] / 1e6; w_c = imu[:, 1:4] @ R_CI.T; rate = np.linalg.norm(w_c, axis=1)
T = np.loadtxt(src + '/left_images/image_timestamps_left.txt') / 1e6; native = np.loadtxt(src + '/left_images/image_exposures_left.txt') / 1e6
want = np.array([np.clip(6 / 748 / np.interp(np.linspace(t - .02, t - .01, 5), ti, rate).mean(), .002, .02) for t in T]) if mode == 'adaptive' else np.full(len(T), float(mode) / 1e3)
E = np.where(np.arange(len(T)) < 22, native, np.maximum(want, native))   # the runs start at image 22
G = np.arange(0, 1025 + 16, 16.); U, V = np.meshgrid(G, G); RAYS = cv2.fisheye.undistortPoints(np.column_stack([U.ravel(), V.ravel()]).reshape(-1, 1, 2), K, D).reshape(-1, 2); RAYS = np.column_stack([RAYS, np.ones(len(RAYS))])
X, Y = np.meshgrid(np.arange(1024, dtype=np.float32) / 16, np.arange(1024, dtype=np.float32) / 16)
def rots(t, e, n):
    """camera rays at t -> rays at t + tau, tau on n points over the exposure"""
    g = np.linspace(-e / 2, e / 2, n); o = []
    for tau in g:
        m = max(1, int(abs(tau) / .001) + 1); R = np.eye(3); h = tau / m
        for k in range(m): R = cv2.Rodrigues(-np.array([np.interp(t + (k + .5) * h, ti, w_c[:, j]) for j in range(3)]) * h)[0] @ R
        o.append(R)
    return o
def job(i):
    I = cv2.imread(f'{src}/left_images/{i:05d}.jpg', 0); e = E[i]
    if i >= 22 and e > native[i]:
        n = int(min(200, max(9, 1.5 * 748 * e * rate[(ti > T[i] - .02) & (ti < T[i] + .02)].max()))); acc = np.zeros(I.shape, np.float32); S = I.astype(np.float32)
        for R in rots(T[i], e, n):
            r = RAYS @ R; m = cv2.fisheye.distortPoints((r[:, :2] / r[:, 2:]).reshape(-1, 1, 2), K, D).reshape(len(G), len(G), 2).astype(np.float32); m = cv2.remap(m, X, Y, cv2.INTER_LINEAR)   # rows: R^T r
            acc += cv2.remap(S, m[..., 0], m[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        I = acc / n
    if full and i >= 22:
        q = full * e / .02 / 255; rng = np.random.RandomState(zlib.crc32(f'{s}{i}'.encode())); I = (rng.poisson(np.maximum(I, 0) * q) + 5 * rng.randn(*I.shape)) / q
    cv2.imwrite(f'{dst}/left_images/{i:05d}.jpg', np.clip(np.rint(I), 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 95])
os.makedirs(dst + '/left_images'); os.symlink(src + '/imu_data.txt', dst + '/imu_data.txt'); os.symlink(src + '/left_images/image_timestamps_left.txt', dst + '/left_images/image_timestamps_left.txt'); np.savetxt(dst + '/left_images/image_exposures_left.txt', E * 1e6)
os.symlink(f'{W}/data/converted/{s}', f'{W}/data/converted/{name}'); os.symlink(f'{W}/configs/imutumvi/{s}', f'{W}/configs/imutumvi/{name}')
with Pool(int(os.environ['SLURM_CPUS_PER_TASK'])) as p: p.map(job, range(len(T)), chunksize=4)
L = 748 * E * np.interp(T, ti, rate); print(name, 'exposure ms median', round(np.median(E[22:]) * 1e3, 2), 'streak px median / p90', round(np.median(L[22:]), 1), round(np.percentile(L[22:], 90), 1), flush=True)
