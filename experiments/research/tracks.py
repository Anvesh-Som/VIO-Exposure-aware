"""per run (gate dump + observation CSV), 1 s after init to 21 s: observations per frame and camera, frames with < 15 left points, median/mean track length (frames), MSCKF tracks per update, gate rejection, share of points also seen right"""
import sys, csv, numpy as np
sys.path.insert(0, '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research'); from loo_gate import read, W
for n in sys.argv[1:]:
    U = read(f'{W}/runs/lowblur/{n}.gate'); t0 = U[0]['t'] + 1; O = np.array([(float(o['time']), int(o['camera']), int(o['feature_id'])) for o in csv.DictReader(open(f'{W}/runs/lowblur/{n}/observations.csv'))]); O = O[(O[:, 0] > t0) & (O[:, 0] < 21)]
    st = np.loadtxt(f'{W}/runs/lowblur/{n}.txt')[:, 0]; F = int(((st > t0) & (st < 21)).sum()); L = O[O[:, 1] == 0]; c = np.zeros(F); q = np.unique(L[:, 0], return_counts=True)[1]; c[:len(q)] = q; R = O[O[:, 1] == 1]; l = np.unique(L[:, 2], return_counts=True)[1]; K = [(q['chi2'] > q['th'], len(q['r'])) for u in U if t0 < u['t'] < 21 for q in u['tracks']]; K = np.array(K)
    both = len(set(map(tuple, L[:, [0, 2]])) & set(map(tuple, R[:, [0, 2]]))) / len(L)
    print(f'{n:26s} frames {F} left pts/frame median {np.median(c):.0f}, frames <15: {(c < 15).sum()} | right pts/frame {len(R) / F:.0f}, left points also right {both:.2f} | track length median {np.median(l):.0f} mean {l.mean():.2f} | tracks/update {len(K) / F:.1f} rejected {K[:, 0].mean():.3f} accepted rows/update {K[K[:, 0] == 0, 1].sum() / F:.0f}')
