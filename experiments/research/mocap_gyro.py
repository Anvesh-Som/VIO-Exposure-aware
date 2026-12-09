"""Does mocap orientation agree with the gyro, at which time offset, and with how much noise? (dev sequences only)
Relative rotation over one 50 ms interval: mocap (marker->IMU calibrated) against integrated gyro."""
import json, sys
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'
for s, c in (('mocap-shake', 'B'), ('mocap-6dof', 'B'), ('mocap-desk', 'A')):
    imu = np.loadtxt(f'{W}/data/raw/{s}/imu_data.txt'); gt = np.loadtxt(f'{W}/data/raw/{s}/mocap_data.txt')
    ti, tg = imu[:, 0] / 1e6, gt[:, 0] / 1e6
    m = json.load(open(f'{W}/repo/project_tools/tumvie_galactic/calibration/mocap-imu-calibration{c}.json'))['value0']['T_imu_marker']
    Rim = R.from_quat([m[k] for k in ('qx', 'qy', 'qz', 'qw')])
    G = Slerp(tg, R.from_quat(gt[:, 4:8]) * Rim.inv())                       # R_world_imu
    # cumulative gyro rotation, trapezoid
    def integrate(bias):
        w = imu[:, 1:4] - bias; q = [np.eye(3)]
        d = R.from_rotvec(.5 * (w[1:] + w[:-1]) * np.diff(ti)[:, None]).as_dcm()
        for x in d: q.append(q[-1] @ x)
        return Slerp(ti, R.from_dcm(np.array(q)))
    t = np.arange(max(ti[0], tg[0]) + .2, min(ti[-1], tg[-1]) - .3, .05)
    bias = np.zeros(3)
    for _ in range(3):
        I = integrate(bias)
        best = min(np.arange(-.02, .0201, .0005), key=lambda o: np.median(np.linalg.norm(((G(t + o).inv() * G(t + o + .05)).inv() * (I(t).inv() * I(t + .05))).as_rotvec(), axis=1)))
        e = ((G(t + best).inv() * G(t + best + .05)).inv() * (I(t).inv() * I(t + .05))).as_rotvec()
        bias += np.median(e, 0) / .05
    n = np.degrees(np.linalg.norm(e, axis=1))
    print(f'{s}: t_mocap = t_imu {best*1e3:+.1f} ms, gyro bias {bias.round(4)}, 50 ms rotation disagreement deg p50/90/99 {np.percentile(n,[50,90,99]).round(3)} = px {(np.radians(np.percentile(n,[50,90,99]))*748).round(2)}')
