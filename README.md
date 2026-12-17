# Exposure-Aware Visual-Inertial Odometry

Gyroscope-guided image formation and feature refinement for monocular [OpenVINS](https://github.com/rpng/open_vins).

**Anvesh Som, Junhui Lin, and Tanushree Banerjee** · CMSC848B: Computational Imaging · University of Maryland

## Approach

A camera integrates light while its shutter is open. This project uses measured exposure durations and buffered gyroscope data to predict rotational blur and improve the visual measurements supplied to an MSCKF estimator.

The patch-fitting implementation:

1. Tracks features with ordinary KLT and predicts rotational smear using calibrated camera projection, exposure time, and bias-corrected gyro measurements.
2. Stores a recent low-blur reference patch when sufficient texture is available.
3. Warps that reference at seven modeled times during exposure and averages its sampled intensities. These are seven exposure samples, not seven IMU readings.
4. Fits the predicted appearance to the current image, accounting for brightness gain and offset, to refine the feature coordinate.
5. Attaches a pixel measurement covariance and whitens the observation equations before MSCKF feature elimination.

When a reference or valid fit is unavailable, the tracker retains the KLT coordinate and applies the mode's observation-noise rule. The image model covers rotational blur; the VIO estimator still uses both accelerometer and gyro measurements to estimate translation and rotation.

### Branch scope and modes

`main` contains the reference-patch prototype. The later soft-weighting and combined exposure-noise experiments are on [`research/exposure-v2`](https://github.com/Anvesh-Som/VIO-Exposure-aware/tree/research/exposure-v2), as discussed in the final project report. They are not merged into this branch.

`OV_EXPOSURE_CONTROL` selects one of the implemented tracker modes:

| Mode | Feature coordinates | Observation covariance |
| --- | --- | --- |
| `full` (default) | KLT followed by reference-based fitting where available | Local fitted covariance on acceptance; blur-dependent fallback otherwise |
| `baseline` | KLT | Configured fixed noise |
| `isotropic` | KLT | Blur-dependent scalar noise |

For predicted smear `L >= 0.75 px`, the fallback is `R = clip(L² / 4, 4, 25) I` in pixels squared. Below that threshold, the configured noise is used. Accepted fitted eigenvalues are floored at `1 px²`. A lower local fitting cost measures agreement with the rendered image model; trajectory accuracy is evaluated separately.

## Build

The project was run with **ROS 2 Galactic inside Docker**, C++14, OpenCV, Eigen, Boost, and Ceres. Conversion requires Galactic's system Python with NumPy, OpenCV, PyYAML, and `rosbag2_py`. See [README_OPENVINS.md](README_OPENVINS.md) for upstream dependency and build instructions.

The examples assume this container layout:

```text
/ws/src/open_vins/       this repository
/ws/install/            colcon installation
/datasets/              extracted sequences and converted inputs
```

For a fresh workspace, clone into `/ws/src/open_vins`. For an existing checkout, build it directly:

```bash
source /opt/ros/galactic/setup.bash
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

## Convert a TUM-VIE sequence

Download a recording from the [official TUM-VIE dataset](https://cvg.cit.tum.de/data/datasets/visual-inertial-event-dataset). The converter uses the left conventional camera and calibrated IMU. The right camera and event streams are unused.

For `mocap-shake`, the input directory should contain `left_images/00000.jpg ...`, `left_images/image_timestamps_left.txt`, `left_images/image_exposures_left.txt`, `imu_data.txt`, and optional `mocap_data.txt`.

Run with an output directory that does not already exist:

```bash
source /opt/ros/galactic/setup.bash

/usr/bin/python3 /ws/src/open_vins/project_tools/tumvie_galactic/convert_tumvie.py \
  --input /datasets/mocap-shake-vi_gt_data \
  --sequence mocap-shake \
  --output /datasets/mocapshake_openvins

/usr/bin/python3 /ws/src/open_vins/project_tools/tumvie_galactic/verify_conversion.py \
  /datasets/mocapshake_openvins
```

The output contains a native ROS 2 bag, an exact timestamp-to-exposure CSV, estimator/calibration YAML, and IMU-frame ground truth when motion capture is supplied. For mocap-6dof, use its input directory, `--sequence mocap-6dof`, and a fresh output such as `/datasets/mocap6dof_openvins`.

The sequence name selects calibration A or B. Full-resolution images and the released calibrated IMU file are required. The converter validates increasing timestamps and IMU coverage of each exposure. Generated paths are absolute, so convert at the intended container location.

### Initialization for a newly converted moving sequence

The template retains upstream initialization defaults. The following sets the dynamic-initialization configuration used with the original moving-sequence prototype. It edits the generated estimator configuration while preserving its calibration files.

```bash
/usr/bin/python3 - <<'PY'
from pathlib import Path
import sys
import yaml

sys.path.insert(0, '/ws/src/open_vins/project_tools/tumvie_galactic')
from convert_tumvie import write_yaml

path = Path('/datasets/mocapshake_openvins/config/estimator_config.yaml')
settings = yaml.safe_load(path.read_text().split('\n', 1)[1])
settings.update(
    init_window_time=2.0,
    init_imu_thresh=0.0,
    init_dyn_use=True,
    init_dyn_mle_max_time=1.0,
)
write_yaml(path, settings)
PY
```

For a previously configured dataset, retain its settings. The converter already sets monocular KLT, disables SLAM landmarks and online camera calibration, and retains full image resolution.

## Run patch fitting

Use two terminals in the same container and ROS domain.

**Terminal 1: estimator**

```bash
source /opt/ros/galactic/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=42
export OV_EXPOSURE_CONTROL=full
unset OV_EXPOSURE_DEBUG_DIR OV_EXPOSURE_DEBUG_EVERY OV_EXPOSURE_DEBUG_MAX

bash /ws/src/open_vins/project_tools/tumvie_galactic/run_openvins.sh \
  /datasets/mocapshake_openvins
```

**Terminal 2: playback**, after the estimator has created its subscribers:

```bash
source /opt/ros/galactic/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=42

ros2 bag play /datasets/mocapshake_openvins/bag --rate 1.0
```

After playback finishes, let queued images complete, then stop the estimator with Ctrl+C. It writes the following files in the converted dataset directory:

| File | Contents |
| --- | --- |
| `state_exposure.txt` | Estimated full IMU state, including position and orientation |
| `state_std_exposure.txt` | Saved state uncertainty |
| `timing_exposure.csv` | Processing timing output |

Repeating the run overwrites those files. Copy the state output elsewhere before another trial. Slower playback changes delivery speed without changing exposure durations or recorded sensor timestamps.

For optional RViz visualization, use fixed frame `global` and add `/pathimu`, `/trackhist`, and `/cam0/image_raw`. The container must already have GUI access configured.

## Evaluate position RMSE

The standalone evaluator reads the saved OpenVINS full-state output and compares IMU positions with `groundtruth_imu.tum`. It uses rigid SE(3) alignment with no scale adjustment and does not require diagnostic recordings.

```bash
/usr/bin/python3 /ws/src/open_vins/project_tools/evaluate_trajectory.py \
  --estimate /datasets/mocapshake_openvins/state_exposure.txt \
  --groundtruth /datasets/mocapshake_openvins/groundtruth_imu.tum
```

JSON output includes position RMSE in meters and centimeters, maximum error, final aligned error, and the number of compared poses. Interpolation across ground-truth gaps longer than `0.05 s` is excluded; exact measured timestamps remain usable. Scores describe the intervals with ground truth. Method comparisons require matched inputs, settings, startup conditions, and evaluated timestamps.

In the initial historical prototype pairs, position RMSE changed from `4.990` to `4.698 mm` on mocap-6dof and from `5.140` to `4.735 cm` on mocap-shake. These single pairs motivated the broader study; they do not establish a repeatable patch-fitting advantage. The later multi-sequence and soft-weighting results belong to the research branch linked above.

## Files added or changed from OpenVINS

The upstream base is [`69488123ed9362dd44b6f28e7f4680abbff1442b`](https://github.com/rpng/open_vins/commit/69488123ed9362dd44b6f28e7f4680abbff1442b). This inventory covers all retained project additions and modifications relative to that base.

### Tracking and measurement handling

| File | Purpose |
| --- | --- |
| `ov_core/cmake/ROS1.cmake` | Compiles the exposure patch fitter into the core library for ROS 1 and standalone builds. |
| `ov_core/cmake/ROS2.cmake` | Compiles the exposure patch fitter into the ROS 2 core library. |
| `ov_core/src/feat/Feature.cpp` | Keeps covariance entries aligned when feature observations are removed. |
| `ov_core/src/feat/Feature.h` | Stores pixel covariance alongside feature observations. |
| `ov_core/src/feat/FeatureDatabase.cpp` | Inserts and merges observation covariance with feature data. |
| `ov_core/src/feat/FeatureDatabase.h` | Declares covariance-aware database updates. |
| `ov_core/src/test_exposure_patch.cpp` | Synthetic rotation-blur smoke test with a known midpoint coordinate. |
| `ov_core/src/track/ExposureControl.h` | Selects full, baseline, or isotropic mode and computes fallback noise. |
| `ov_core/src/track/ExposureDebug.h` | Internal optional observation hooks referenced by the tracker and updater; inactive in the normal run command. |
| `ov_core/src/track/ExposurePatch.cpp` | Gyro integration, ray warping, seven-view rendering, brightness fitting, coordinate optimization, and covariance. |
| `ov_core/src/track/ExposurePatch.h` | Reference-patch data and exposure-fitting interface. |
| `ov_core/src/track/TrackKLT.cpp` | Connects KLT tracks to reference management, fitting, and measurement covariance. |
| `ov_core/src/track/TrackKLT.h` | Per-camera reference and previous-image storage. |
| `ov_core/src/utils/ExposureCsv.h` | Validates and loads exact nanosecond-keyed exposure metadata. |
| `ov_core/src/utils/sensor_data.h` | Carries exposure time, buffered IMU samples, bias, and camera/IMU context. |

### Estimator integration

| File | Purpose |
| --- | --- |
| `ov_init/src/init/InertialInitializer.cpp` | Allows the configured moving-sequence setup to bypass static initialization. |
| `ov_init/src/static/StaticInitializer.cpp` | Uses the image-aligned IMU interval despite queued newer measurements. |
| `ov_init/src/static/StaticInitializer.h` | Adds the camera-window endpoint to the initializer interface. |
| `ov_msckf/launch/subscribe.launch.py` | Declares and forwards serial-processing configuration. |
| `ov_msckf/src/ros/ROS2Visualizer.cpp` | Associates exposure metadata, buffers IMU, and processes camera frames with exposure coverage. |
| `ov_msckf/src/ros/ROS2Visualizer.h` | Exposure lookup, IMU buffer, and serialized camera-queue declarations. |
| `ov_msckf/src/run_subscribe_msckf.cpp` | Exposes the serial-processing option used by the launcher. |
| `ov_msckf/src/update/UpdaterMSCKF.cpp` | Whitens each measurement before feature nullspace projection and the EKF update. |

### Dataset tools and evaluation

| File | Purpose |
| --- | --- |
| `project_tools/evaluate_trajectory.py` | Evaluates saved full-state trajectories using position RMSE after rigid alignment. |
| `project_tools/tests/test_evaluate_trajectory.py` | Tests fixed-scale alignment, reflections, state columns, and ground-truth gaps. |
| `project_tools/tumvie_galactic/LICENSE_OPENVINS` | Retains the bundled tools' license text. |
| `project_tools/tumvie_galactic/README.md` | Dataset conversion, calibration notes, and tool tests. |
| `project_tools/tumvie_galactic/calibration/camera-calibrationA.json` | Released camera/IMU calibration set A. |
| `project_tools/tumvie_galactic/calibration/camera-calibrationB.json` | Released camera/IMU calibration set B. |
| `project_tools/tumvie_galactic/calibration/mocap-imu-calibrationA.json` | Released marker-to-IMU calibration set A. |
| `project_tools/tumvie_galactic/calibration/mocap-imu-calibrationB.json` | Released marker-to-IMU calibration set B. |
| `project_tools/tumvie_galactic/convert_tumvie.py` | Creates the bag, exposure CSV, calibration configuration, and optional IMU-frame ground truth. |
| `project_tools/tumvie_galactic/estimator_template.yaml` | Upstream estimator defaults before dataset-specific overrides. |
| `project_tools/tumvie_galactic/run_openvins.sh` | Launches the estimator with converted inputs and saved state outputs. |
| `project_tools/tumvie_galactic/tests/integration_without_ros.py` | Optional conversion adapter using an independent Galactic serializer. |
| `project_tools/tumvie_galactic/tests/test_converter.py` | Checks timestamp precision, image order, YAML compatibility, and transform handling. |
| `project_tools/tumvie_galactic/tests/test_exposure_csv.cpp` | Tests exact timestamp-to-exposure lookup. |
| `project_tools/tumvie_galactic/verify_conversion.py` | Checks generated bag messages and timestamp/exposure associations. |

### Repository documentation

| File | Purpose |
| --- | --- |
| `.gitignore` | Excludes local environments, build products, recordings, and estimator outputs. |
| `README.md` | Project overview, reproduction commands, evaluation, and changed-file inventory. |
| `README_OPENVINS.md` | Original upstream ReadMe.md, retained with its attribution and general build guide. |


The remaining packages, dataset examples, documentation, and build files are inherited from OpenVINS. Historical installers, duplicate patches, and teammate handoff/status documents are removed from the current branch contents; the commits remain in Git history.

## Tests

```bash
python3 /ws/src/open_vins/project_tools/tumvie_galactic/tests/test_converter.py
python3 -m unittest discover \
  -s /ws/src/open_vins/project_tools/tests -p 'test_*.py'
```

Converter tests require NumPy, OpenCV, and PyYAML; evaluator tests require NumPy. C++ synthetic fitting and exposure-CSV tests are retained alongside the implementation.

## References and license

- [OpenVINS](https://github.com/rpng/open_vins): Geneva et al., ICRA 2020.
- [MSCKF](https://www-users.cse.umn.edu/~stergios/papers/ICRA07-MSCKF.pdf): Mourikis and Roumeliotis, ICRA 2007.
- [TUM-VIE](https://cvg.cit.tum.de/data/datasets/visual-inertial-event-dataset): Klenk et al., IROS 2021.
- [IMU-guided feature deblurring](https://arxiv.org/abs/1805.08542): Mustaniemi et al., ICPR 2018.
- [MBA-VO](https://arxiv.org/abs/2103.13684): Liu et al., ICCV 2021.
- [Inertial-guided correspondence uncertainty](https://arxiv.org/abs/2311.03722): Yoon et al., 2023.

This project extends OpenVINS and retains its [GNU GPL v3 license](LICENSE) and upstream attribution.
