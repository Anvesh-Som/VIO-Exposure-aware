# Exposure-aware OpenVINS

Training-free exposure-aware monocular VIO on [OpenVINS](https://github.com/rpng/open_vins) (MSCKF), evaluated on [TUM-VIE](https://cvg.cit.tum.de/data/datasets/visual-inertial-event-dataset).
Gyro + exposure time predict each feature's smear `L`; the observation noise `σ² = σ0² + (aL)²` and Student-t track weights replace the chi² gate.

```
ov_core/src/track/      ExposurePatch.*  smear prediction, reference-patch renderer + fitter
                        TrackKLT.cpp     tracking modes (baseline, isotropic, full, cross, relink, ...)
ov_msckf/src/update/    UpdaterMSCKF.cpp per-observation noise, soft track weights (OV_BLAME)
ov_msckf/src/           run_offline_msckf.cpp  offline runner, no ROS
project_tools/          TUM-VIE converter, run_offline.sh, patches
experiments/            scripts, configs, logs, slides  (see experiments/README.md)
docs/PROJECT_GUIDE.md   ROS 2 / Docker run guide
```

## Run
```bash
cmake -S ov_msckf -B build -DENABLE_ROS=OFF -DCMAKE_BUILD_TYPE=Release && cmake --build build --target run_offline_msckf -j8
# ours
OV_BLAME=4,0 OV_EXPOSURE_NOISE=0.6,0.065 OV_EXPOSURE_CONTROL=baseline \
  build/run_offline_msckf <config dir> <raw sequence dir> state.txt <first image>
# baseline: same command without OV_BLAME / OV_EXPOSURE_NOISE
```

| variable | meaning |
|---|---|
| `OV_EXPOSURE_CONTROL` | tracking mode: `baseline` `isotropic` `full` `gyro` `cross` `relink` `coord` `hses` |
| `OV_EXPOSURE_NOISE=σ0,a` | `σ² = σ0² + (aL)²` per observation |
| `OV_BLAME=ν,0` | Student-t track weights (ν = 4), no chi² gate |

Results and conclusions: `experiments/REPORT.md`. Built on OpenVINS (GPLv3), see `LICENSE`.
