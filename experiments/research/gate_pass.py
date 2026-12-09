"""gate pass rate (nominal .95) and mean track length of rejected / accepted MSCKF tracks, baseline diagnostics at start 22"""
import csv, numpy as np
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for d in ('diag_mocap-6dof', 'diag_mocap-desk', 'diag_mocap-shake', 'diag2_baseline', 'diag2_isotropic'):
    u = {}
    for r in csv.DictReader(open(f'{W}/runs/{d}/msckf_observations.csv')): u.setdefault(r['feature_id'], []).append(int(r['track_gate_passed']))
    p = np.array([v[0] for v in u.values()]); n = np.array([len(v) for v in u.values()]); print(d, 'tracks', len(p), 'pass', p.mean().round(3), 'length rejected/accepted', n[p == 0].mean().round(1), n[p == 1].mean().round(1))
