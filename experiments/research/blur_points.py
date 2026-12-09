"""tracked points per frame and track length against blur, hard gate, start 22"""
import csv, os, subprocess, numpy as np
from multiprocessing import Pool
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
def job(a):
    s, n = a; o = f'{W}/runs/blur_points/{n}'; os.makedirs(o, exist_ok=True)
    subprocess.run([f'{W}/build/v14/run_offline_msckf', f'{W}/configs/imutumvi/{n}', f'{W}/data/raw/{n}', o + '.txt', '22'], env={**os.environ, 'OV_EXPOSURE_DEBUG_DIR': o, 'OV_EXPOSURE_DEBUG_EVERY': '100000', 'OV_EXPOSURE_CONTROL': 'baseline'}, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    r = [(float(x['time']), x['feature_id']) for x in csv.DictReader(open(o + '/observations.csv'))]; _, c = np.unique([x[0] for x in r], return_counts=True); _, l = np.unique([x[1] for x in r], return_counts=True)
    return f'{n:15s} points per frame median {np.median(c):4.0f} p10 {np.percentile(c, 10):4.0f} min {c.min():4d} | frames with < 15 points {(c < 15).sum():3d} of {len(c)} | track length mean {l.mean():5.1f}'
with Pool(8) as p: print('\n'.join(p.map(job, [(s, n) for s in ('3d-trans', '6dof', 'desk', 'desk2', 'shake') for n in ['mocap-' + s] + [f'{s}-b{e}' for e in (10, 20, 30, 40)]])))
