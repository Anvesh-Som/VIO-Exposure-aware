"""when do the validation runs leave the track? time from first pose, speed, clones' feature counts, accel bias; image and IMU timing"""
import numpy as np, re, glob
for s in ('bike-easy', 'slide'):
    ts = np.loadtxt(glob.glob(f'data/raw/{s}/left_images/image_timestamps_left.txt')[0])[:, ] if glob.glob(f'data/raw/{s}/left_images/image_timestamps_left.txt') else None
    u = np.loadtxt(f'data/raw/{s}/imu_data.txt'); d = np.diff(u[:, 0]) * 1e-6; a = np.linalg.norm(u[:, 4:7], axis=1); w = np.linalg.norm(u[:, 1:4], axis=1)
    if ts is not None: h = np.diff(ts) * 1e-6; print(s, 'image dt s min/med/max', h.min(), np.median(h), h.max())
    print(s, 'imu dt s min/med/max', d.min(), np.median(d), d.max(), 'first cols', u[0], 'acc max', a.max(), 'gyro max', w.max())
    for v in ('baseline', 'baseline~4,0+0.6,0'):
        r = np.loadtxt(f'runs/valid/v13-{v}-{s}-22.txt'); t = r[:, 0] - r[0, 0]; V = np.linalg.norm(r[:, 8:11], axis=1)
        print(s, v); print(' t    ', *[f'{x:6.0f}' for x in np.arange(0, t[-1], 10)]); i = np.searchsorted(t, np.arange(0, t[-1], 10))
        print(' |v|  ', *[f'{x:6.1f}' for x in V[i]]); print(' |ba| ', *[f'{x:6.2f}' for x in np.linalg.norm(r[i, 14:17], axis=1)]); print(' |bg| ', *[f'{x:6.3f}' for x in np.linalg.norm(r[i, 11:14], axis=1)])
