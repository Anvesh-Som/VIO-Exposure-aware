"""other_data.py <name> <extracted dir> <openvins config dir>: TUM-VI (EuRoC export) or UZH-FPV -> the layout of run_offline_msckf and the evaluation scripts; 1 ms placeholder exposure"""
import sys, os, glob, shutil, numpy as np
name, x, cfg = sys.argv[1:]; W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; raw, con = f'{W}/data/raw/{name}', f'{W}/data/converted/{name}'
os.makedirs(raw + '/left_images'); os.makedirs(con + '/config')
if name.startswith('tumvi'):
    m = glob.glob(x + '/*/mav0')[0]; rows = [l.strip().split(',') for l in open(m + '/cam0/data.csv') if l[0] != '#']; T = np.array([int(r[0]) for r in rows]); F = [f'{m}/cam0/data/{r[1]}' for r in rows]
    imu = np.loadtxt(m + '/imu0/data.csv', delimiter=','); gt = np.loadtxt(m + '/mocap0/data.csv', delimiter=','); t0 = T[0] - 10**9
    rel = lambda f: np.array([int(l.split(',')[0]) for l in open(f) if l[0] != '#']) - t0
    ti, tg = rel(m + '/imu0/data.csv'), rel(m + '/mocap0/data.csv'); T = T - t0; P, q = gt[:, 1:4], gt[:, [5, 6, 7, 4]]
else:
    d = os.path.dirname(glob.glob(x + '/**/left_images.txt', recursive=True)[0]); rows = [l.split() for l in open(d + '/left_images.txt') if l[0] != '#']; F = [f'{d}/{r[2]}' for r in rows]
    ns = lambda s: int(s.split('.')[0]) * 10**9 + int((s.split('.')[1] + '0' * 9)[:9])
    T = np.array([ns(r[1]) for r in rows]); t0 = T[0] - 10**9; T = T - t0; ri = [l.split() for l in open(d + '/imu.txt') if l[0] != '#']; rg = [l.split() for l in open(d + '/groundtruth.txt') if l[0] != '#']; print(open(d + '/groundtruth.txt').readline(), rg[0])
    k = len(rg[0]) - 8; ti = np.array([ns(r[1]) for r in ri]) - t0; imu = np.array(ri, float)[:, 1:]; tg = np.array([ns(r[k]) if 'e' not in r[k] else round(float(r[k]) * 1e9) for r in rg]) - t0; G = np.array(rg, float)[:, k + 1:]; P, q = G[:, :3], G[:, 3:]
for i, f in enumerate(F): os.symlink(f, f'{raw}/left_images/{i:05d}.jpg')   # cv::imread goes by content
np.savetxt(raw + '/left_images/image_timestamps_left.txt', T / 1e3, '%.3f'); np.savetxt(raw + '/left_images/image_exposures_left.txt', np.full(len(T), 1000.), '%.3f')
np.savetxt(raw + '/imu_data.txt', np.column_stack([ti / 1e3, imu[:, 1:7]]), ['%.3f'] + ['%.9f'] * 6); np.savetxt(con + '/groundtruth_imu.tum', np.column_stack([tg / 1e9, P, q]), '%.9f')
for f in ('kalibr_imu_chain.yaml', 'kalibr_imucam_chain.yaml'): shutil.copy(f'{cfg}/{f}', con + '/config/')
c = open(f'{W}/data/converted/slide/config/estimator_config.yaml').read().replace('/converted/slide/', f'/converted/{name}/')
if name.startswith('tumvi'): shutil.copy(cfg + '/mask_tumvi0.png', con + '/config/'); c = c.replace('use_mask: false', 'use_mask: true\nmask0: "mask_tumvi0.png"')
open(con + '/config/estimator_config.yaml', 'w').write(c)
print(name, 'images', len(T), 'median dt', np.median(np.diff(T)) / 1e9, 'imu hz', 1e9 / np.median(np.diff(ti)), 'imu range s', ti[0] / 1e9, ti[-1] / 1e9, 'gt rows', len(P), 'range', tg[0] / 1e9, tg[-1] / 1e9, 'gt gaps > 1 s', (np.diff(tg) > 1e9).sum())
