"""configs/stereo/<seq>/config: the mono config plus cam1 and use_stereo / max_cameras 2; nothing else changes"""
import sys, json, os, shutil, re
W = '/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208'; sys.path.insert(0, f'{W}/repo/project_tools/tumvie_galactic'); sys.dont_write_bytecode = True; from convert_tumvie import pose_matrix
for s in sorted(os.listdir(f'{W}/data/raw')):
    d = f'{W}/configs/stereo/{s}/config'; shutil.copytree(f'{W}/data/converted/{s}/config', d); v = json.load(open(f'{W}/repo/project_tools/tumvie_galactic/calibration/camera-calibration{json.load(open(f"{W}/data/converted/{s}/conversion.json"))["calibration_set"]}.json'))['value0']; c = v['intrinsics'][1]['intrinsics']
    open(f'{d}/kalibr_imucam_chain.yaml', 'a').write(f'''cam1:
  T_imu_cam: {pose_matrix(v["T_imu_cam"][1]).tolist()}
  cam_overlaps: []
  camera_model: pinhole
  distortion_model: equidistant
  intrinsics: {[c[k] for k in ("fx", "fy", "cx", "cy")]}
  distortion_coeffs: {[c[k] for k in ("k1", "k2", "k3", "k4")]}
  resolution: [1024, 1024]
  rostopic: /cam1/image_raw
  timeshift_cam_imu: 0.0
''')
    f = f'{d}/estimator_config.yaml'; t = open(f).read(); t = re.sub('use_stereo: .*', 'use_stereo: true', re.sub('max_cameras: .*', 'max_cameras: 2', t)); open(f, 'w').write(t)
