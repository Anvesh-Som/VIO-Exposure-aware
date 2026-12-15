# Exposure-aware OpenVINS: project structure and run guide

Status: 6 December 2026. Environment: ROS 2 Galactic inside the existing `openvins:galactic` Docker container. This guide documents the code and experiments already implemented. The proposed coordinate-only mode is **not implemented yet**.

## 1. What exists now

| Run | Coordinates | Measurement covariance | Exposure CSV |
| --- | --- | --- | --- |
| Original launcher with `--baseline` | Ordinary KLT | Configured baseline | Omitted |
| Original launcher without flag, default `full` mode | KLT, then reference-based refinement where possible | Fitted/floored covariance on success; scalar fallback for predicted blur | Loaded |
| New control runner, `baseline` | Ordinary KLT; no reference fitting | Configured baseline | Loaded |
| New control runner, `isotropic` | Ordinary KLT; no reference fitting | Existing scalar blur rule | Loaded |

The new baseline and isotropic controls use the same exposure-aware readiness condition. The old `--baseline` is therefore not interchangeable with the new baseline for the scalar ablation. Neither baseline has yet been established to match an independently run, unmodified OpenVINS checkout.

The current scalar rule, with streak length `L` in pixels, is:

```text
L < 0.75: configured baseline R
L >= 0.75: R = min(25, max(4, 0.25 * L * L)) * I  [pixel²]
```

The tested baseline has `sigma_px=1`, hence `R=I`. Zero covariance stored in the feature database is a sentinel for configured baseline noise, not zero measurement uncertainty.

## 2. Host versus container paths

| Ubuntu host | Inside Docker | Purpose |
| --- | --- | --- |
| `~/ros2_galactic_ov_ws` | `/ws` | Source, tools and build outputs |
| `~/datasets` | `/datasets` | Raw sequences, bags and results |
| `~/Downloads` | Not mounted automatically | Downloaded ZIPs and reports |

To put a downloaded tool folder in the workspace, extract it on Ubuntu into `~/ros2_galactic_ov_ws/`. For example, the resulting host folder `~/ros2_galactic_ov_ws/ExposureVIO_Isotropic_Control` appears inside Docker as `/ws/ExposureVIO_Isotropic_Control`. Do not extract the ZIP into a second identically named nested folder.

Open the existing container from Ubuntu:

```bash
~/ros2_galactic_ov_ws/bin/ros2_galactic_ov
```

Run that command in each additional host terminal to obtain another shell in the same running container. The launcher already provides host networking, X11, shared memory, the workspace and dataset mounts, `ROS_DOMAIN_ID=42`, and Fast DDS.

In **every Docker terminal** used for the estimator, playback or RViz:

```bash
source /opt/ros/galactic/setup.bash
source /ws/install/setup.bash
```

Keep the same ROS domain and RMW implementation across terminals. Run the converter using Galactic's system Python, not a Conda environment.

## 3. Workspace structure

Paths below describe the existing setup. They are not all included with this report.

| Path inside Docker | Responsibility |
| --- | --- |
| `/ws/src/open_vins/ov_core/src/track/TrackKLT.cpp` | Ordinary tracking, reference management, exposure refinement and control selection |
| `/ws/src/open_vins/ov_core/src/track/ExposurePatch.h` and `.cpp` | Gyro integration, streak prediction, reference patch model, fitting and covariance |
| `/ws/src/open_vins/ov_core/src/track/ExposureDebug.h` | Optional runtime diagnostic recording |
| `/ws/src/open_vins/ov_core/src/track/ExposureControl.h` | `full`, `baseline` and `isotropic` mode selection |
| `/ws/src/open_vins/ov_core/src/feat/Feature.h` and `FeatureDatabase.*` | Per-observation coordinates and covariance storage |
| `/ws/src/open_vins/ov_core/src/utils/sensor_data.h` | Camera/IMU measurement structures and exposure context |
| `/ws/src/open_vins/ov_core/src/utils/ExposureCsv.h` | Exact timestamp-to-exposure lookup and validation |
| `/ws/src/open_vins/ov_msckf/src/update/UpdaterMSCKF.cpp` | Covariance whitening before feature nullspace projection, then gating and EKF update |
| `/ws/src/open_vins/ov_msckf/src/ros/ROS2Visualizer.*` | Subscribers, buffering, exposure lookup, serial processing and visualization |
| `/ws/src/open_vins/ov_init/src/init/InertialInitializer.cpp` | Static/dynamic initialization selection |
| `/ws/src/open_vins/ov_init/src/static/StaticInitializer.*` | Static window timing correction made during debugging |
| `/ws/tumvie_galactic/convert_tumvie.py` | Released TUM-VIE files to native Galactic bag, exposure CSV, calibration and GT |
| `/ws/tumvie_galactic/verify_conversion.py` | Native message and timestamp verification |
| `/ws/tumvie_galactic/run_openvins.sh` | Original baseline/full launch helper |
| `/ws/tumvie_galactic/calibration/` | Original calibration A/B JSON files |
| `/ws/tumvie_galactic/estimator_template.yaml` | Converter template; older defaults require the current settings below |
| `/ws/ExposureVIO_Diagnostics/` | Hash-checked installer, `record.sh`, `render.py`, patch and tests |
| `/ws/ExposureVIO_Isotropic_Control/` | Hash-checked installer, `run.sh`, `compare.py`, patch and tests |
| `/ws/openvins_tumvie_galactic.rviz` | Previously supplied RViz configuration, if placed at this location |
| `/ws/build`, `/ws/install`, `/ws/log` | Colcon build products |

Upstream source was pinned to `69488123ed9362dd44b6f28e7f4680abbff1442b`. Current source additionally includes the exposure prototype, input update, initialization timing fix, speed fix, diagnostics and isotropic control. Do not replace the working tree with a fresh upstream checkout or reinstall an older complete patch over it.

## 4. Dataset structure

For a new sequence, `--input` is the **parent of `left_images/`**, not the image directory itself. `--sequence` is the dataset's semantic sequence name used to select calibration, not a requirement on the physical folder name.

Expected raw files:

```text
/datasets/mocap-shake-vi_gt_data/left_images/00000.jpg ...
/datasets/mocap-shake-vi_gt_data/left_images/image_timestamps_left.txt
/datasets/mocap-shake-vi_gt_data/left_images/image_exposures_left.txt
/datasets/mocap-shake-vi_gt_data/imu_data.txt
/datasets/mocap-shake-vi_gt_data/mocap_data.txt
```

Right conventional images and event streams are unused. Both `mocap-6dof` and `mocap-shake` select calibration B in this converter. The generated monocular calibration uses the left conventional camera, not the left event camera.

The converter creates:

| Output | Contents |
| --- | --- |
| `bag/metadata.yaml` and SQLite DB file(s) | `/cam0/image_raw` (`sensor_msgs/msg/Image`) and `/imu0` (`sensor_msgs/msg/Imu`) |
| `exposure.csv` | Header `timestamp_ns,exposure_ns`; exact image-header timestamp and measured duration |
| `config/estimator_config.yaml` | Estimator, initialization and tracking options |
| `config/kalibr_imucam_chain.yaml` | Left camera intrinsics, distortion, extrinsics and image topic |
| `config/kalibr_imu_chain.yaml` | IMU noise, residual intrinsics and IMU topic |
| `groundtruth_imu.tum` | Offline GT in TUM timestamp/position/quaternion order |
| `conversion.json` | Source assumptions, calibration selection, counts and completion status |

CSV is metadata, not another sensor player. The bag publishes image and IMU topics. OpenVINS loads the CSV once and looks up each incoming image timestamp. GT is used for offline evaluation, not fed to the estimator.

## 5. Convert and verify a new sequence

Skip conversion for an existing verified output. The converter refuses to overwrite a directory. Replace the raw input path below with the actual mounted extraction path.

```bash
/usr/bin/python3 /ws/tumvie_galactic/convert_tumvie.py \
  --input /datasets/mocap-shake-vi_gt_data \
  --sequence mocap-shake \
  --output /datasets/mocapshake_openvins

ros2 bag info /datasets/mocapshake_openvins/bag
/usr/bin/python3 /ws/tumvie_galactic/verify_conversion.py \
  /datasets/mocapshake_openvins
```

For 6DoF, use input `/datasets/mocap-6dof-vi_gt_data`, sequence `mocap-6dof`, and output `/datasets/mocap6dof_openvins`.

The converter preserves released calibrated IMU data and synchronized timestamps; do not apply the calibration biases or an extra clock correction a second time. It uses original 1024×1024 images and nanosecond precision. Bag image timestamps and CSV keys must agree exactly. Moving a converted directory can break absolute paths in its generated YAML; regenerate at the intended container location.

### Current configuration for a newly converted sequence

The retained converter template predates the final dynamic-initialization settings. Inspect a new output before running it. Existing successful datasets already have their tuned configuration and should not be reset.

Required settings for the present experiments:

```yaml
use_stereo: false
max_cameras: 1
use_klt: true
num_pts: 200
downsample_cameras: false
histogram_method: NONE
max_slam: 0
max_clones: 11
init_window_time: 2.0
init_imu_thresh: 0.0
init_dyn_use: true
init_dyn_mle_max_iter: 50
init_dyn_mle_max_time: 1.0
init_dyn_mle_max_threads: 6
track_frequency: 1000.0
up_msckf_sigma_px: 1
up_msckf_chi2_multipler: 1
try_zupt: false
```

Camera/IMU calibration estimation flags stay false in the tested configuration. Preserve the generated sequence-specific calibration and file paths. `track_frequency: 1000.0` avoids imposing a lower tracking frequency on this 20 Hz image stream; it does not create 1000 Hz images.

## 6. Build the current code

After an intentional source change, in Docker:

```bash
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

An `image_transport.h` deprecation message with a successful build summary is a warning. A failed package or compiler error needs fixing. Source the rebuilt workspace again in terminals that were already open.

The diagnostic and isotropic installers have already been used for the experiments in the report. If reproducing the documented installation on a matching earlier tree, install diagnostics before isotropic control, with a check first:

```bash
python3 /ws/ExposureVIO_Diagnostics/install.py /ws/src/open_vins --check-only
python3 /ws/ExposureVIO_Diagnostics/install.py /ws/src/open_vins
python3 /ws/ExposureVIO_Isotropic_Control/install.py /ws/src/open_vins --check-only
python3 /ws/ExposureVIO_Isotropic_Control/install.py /ws/src/open_vins
```

These are exact-source patches. If a hash check refuses, retain the current tree and inspect the listed files. Do not force it. The older standalone initialization and speed patches are historical fixes, not commands to reapply over an already patched tree.

## 7. Original full-prototype run

Terminal 1, after sourcing:

```bash
unset OV_EXPOSURE_CONTROL
unset OV_EXPOSURE_DEBUG_DIR OV_EXPOSURE_DEBUG_EVERY OV_EXPOSURE_DEBUG_MAX
bash /ws/tumvie_galactic/run_openvins.sh \
  /datasets/mocapshake_openvins \
  2>&1 | tee /datasets/mocapshake_openvins/full_review.log
```

Wait for camera/IMU subscriptions and the spinning message. Terminal 2:

```bash
ros2 bag play /datasets/mocapshake_openvins/bag --rate 1.0
```

Let playback finish, allow the estimator to drain queued work, then Ctrl+C the estimator. Inspect the last state timestamps and log for completion. Repeat runs from a new estimator process and replay from the beginning.

Original baseline, terminal 1:

```bash
bash /ws/tumvie_galactic/run_openvins.sh \
  /datasets/mocapshake_openvins --baseline \
  2>&1 | tee /datasets/mocapshake_openvins/baseline_review.log
```

This launcher writes `state_exposure.txt` or `state_baseline.txt`, `state_std_*.txt`, and `timing_*.csv` directly in the converted dataset. Repeating a mode replaces those state/timing files. Preserve them in a separate run directory before another trial. A different `tee` log name alone does not preserve the state outputs.

## 8. Current baseline versus isotropic control

Use the dedicated runner for **both sides**. Choose a fresh directory on every execution. No rebuild is needed just to switch these modes.

Terminal 1, baseline:

```bash
bash /ws/ExposureVIO_Isotropic_Control/run.sh \
  /datasets/mocapshake_openvins baseline \
  /datasets/mocapshake_controls/baseline_slow_3
```

Terminal 2:

```bash
ros2 bag play /datasets/mocapshake_openvins/bag --rate 0.2
```

After playback and queue drain, Ctrl+C terminal 1. Restart terminal 1 for isotropic:

```bash
bash /ws/ExposureVIO_Isotropic_Control/run.sh \
  /datasets/mocapshake_openvins isotropic \
  /datasets/mocapshake_controls/isotropic_slow_2
```

Replay the **same** bag at `--rate 0.2` from the beginning in terminal 2. The runner prints a hard-coded suggestion to use `1.0`; the actual rate is determined solely by your `ros2 bag play` command. The slow commands here reproduce the later experiment protocol. They are reference commands, not a recommendation to repeat the completed ablation again.

Expected banners:

```text
[EXPOSURE CONTROL] mode=baseline; patch fitting=disabled
[EXPOSURE CONTROL] mode=isotropic; patch fitting=disabled
```

Each fresh run directory contains:

| File | Meaning |
| --- | --- |
| `state.txt` | OpenVINS full state, not TUM pose format |
| `state_std.txt` | Saved uncertainty output; not per-feature measurement covariance |
| `timing.csv` | Estimator timing record |
| `run.log` | Captured estimator output and control counters |
| `config_snapshot/` | All three input configuration files |
| `exposure.csv` | Exact metadata used for this run |
| `sequence_path.txt` | Converted dataset selected |
| `control_mode.txt` | Expected mode |

Record playback rate separately, for example in a `playback_rate.txt` alongside the results; the current runner and comparison script do not verify it. Do not leave a second estimator or player running. Keep RViz workload consistent between accuracy trials.

Compare:

```bash
python3 /ws/ExposureVIO_Isotropic_Control/compare.py \
  /datasets/mocapshake_controls/baseline_slow_3 \
  /datasets/mocapshake_controls/isotropic_slow_2 \
  /datasets/mocapshake_openvins/groundtruth_imu.tum \
  | tee /datasets/mocapshake_controls/comparison_slow_2.json
```

The script checks matching input files, correct modes, no patch fits, and actual isotropic weighting. It compares exact shared saved timestamps, rejects GT interpolation gaps above 50 ms, and separately fits a rigid SE(3) alignment per run with no scale correction. It reports whole-interval position errors and processing summaries. It does not currently generate the report's orientation, cropped-segment or relative-error plots.

Initialization warnings must be retained. Similar printed values do not establish identical full states or covariances. Missing pose timestamps warrant inspection even if all saved values are finite.

## 9. Record and view exposure diagnostics

Use a fresh directory. Terminal 1:

```bash
unset OV_EXPOSURE_CONTROL
bash /ws/ExposureVIO_Diagnostics/record.sh \
  /datasets/mocapshake_openvins /datasets/mocapshake_debug_2
```

Terminal 2:

```bash
ros2 bag play /datasets/mocapshake_openvins/bag --rate 0.2
```

Stop the estimator after playback and drain. Then in Docker:

```bash
python3 /ws/ExposureVIO_Diagnostics/render.py \
  /datasets/mocapshake_debug_2
```

On Ubuntu, outside Docker:

```bash
xdg-open ~/datasets/mocapshake_debug_2/viewer/index.html
```

Diagnostic files:

| Path | Meaning |
| --- | --- |
| `observations.csv` | Every surviving tracker observation and its branch/result |
| `msckf_observations.csv` | Observations reaching logged whitening and whole-track gating |
| Sampled YAML records | Actual reference/model/observation arrays and covariance matrices |
| `viewer/*.png` | Rendered patch, streak, residual and covariance panels |
| `viewer/index.html` | Local gallery |
| `viewer/summary.json` | Aggregate counts and distributions |
| `diagnostic.log`, `state_exposure.txt`, `timing.csv` | This diagnostic execution's outputs |

Snapshot defaults: first observation in each status category every tenth processed image, at most 100 snapshots. CSV recording is broader than snapshot sampling. For a denser short recording, prefix `record.sh` with `OV_EXPOSURE_DEBUG_EVERY=1 OV_EXPOSURE_DEBUG_MAX=100`.

These are measurement covariances `R`, not a before/after pose covariance `P`. Ellipse radii are two standard deviations, not 95% joint confidence regions. A lower image-fitting residual does not prove a more correct correspondence. A missing backend record is not proof that an observation failed the chi-square gate.

Diagnostic recording performs extra model evaluations and file writes. Do not use its processing times as benchmark throughput. Normal control runs disable it.

## 10. RViz visualization

The host launcher already shares X11 with Docker. In a third sourced Docker terminal, with the previously supplied config at `/ws/openvins_tumvie_galactic.rviz`:

```bash
rviz2 -d /ws/openvins_tumvie_galactic.rviz
```

Use fixed frame `global`:

| Display | Topic or frame |
| --- | --- |
| Estimated path | `/pathimu` |
| Pose / odometry | `/poseimu`, `/odomimu` |
| Sparse MSCKF points | `/points_msckf` |
| Left camera image | `/cam0/image_raw` |
| Tracked-feature image | `/trackhist` |
| IMU / camera axes | TF frames `imu`, `cam0` |

For manual image displays, choose Best Effort reliability when required to match the image publisher; inspect with `ros2 topic info /cam0/image_raw --verbose`. If the saved RViz file is absent, create these displays manually. The estimated path is in the estimator's world frame; loading offline GT coordinates without alignment is not a valid visual comparison.

The source grayscale stream is 20 Hz at normal playback. At `--rate 0.2`, only about four distinct images arrive per wall-clock second, so choppy images are expected even if propagated odometry appears smooth. Additional GUI load can also reduce display smoothness. Neither visual smoothness nor a plausible path proves metric accuracy.

## 11. Interpret the logs

- Initialization can initially report insufficient tracks or unsuccessful attempts while accumulating data. A later success followed by clone accumulation and MSCKF updates indicates startup completed. Persistent failure through the entire bag is different.
- Static initialization assumes a suitable stationary interval. The current moving-sequence experiments disable that branch using `init_imu_thresh: 0.0` and enable dynamic initialization. No fake stationary IMU samples were added.
- `dist` is accumulated estimated travel, not position error or endpoint displacement.
- `0 feats` is the number used by that MSCKF update, not necessarily zero tracked features. Consecutive zero updates need inspection, but a single one is not a failure certificate.
- `x ms behind` is an IMU-to-camera sensor-timestamp separation in this wrapper, not measured wall-clock latency or a clock calibration error. The exposure-aware queue intentionally waits for exposure-end IMU coverage.
- `--rate 1.0` means acquisition speed. `0.2` slows delivery without changing image timestamps, exposure durations or the modeled physical motion. The algorithm does not require knowledge of a predetermined playback speed.
- No logged processing time above 50 ms does not prove complete DDS delivery. Some experiments still had approximately 100 ms saved-pose gaps.
- `[CONTROL FRAME] weighted` counts tracker observations across frames, not unique landmarks or accepted MSCKF measurements. A successful fit can have zero correction.

## 12. State format and evidence to retain

The leading columns of `state.txt` are:

```text
0: timestamp
1:5: OpenVINS quaternion components
5:8: IMU position
8:11: velocity
11:14: gyro bias
14:17: accelerometer bias
remaining: calibration and other saved state information
```

`groundtruth_imu.tum` instead begins with timestamp, position (three values), Hamilton quaternion (four values). Do not pass a 64-column OpenVINS state directly to a TUM-format tool. Orientation conversion must respect OpenVINS's JPL/G-to-I convention; position-only SE(3) alignment avoids that conversion.

For future comparisons retain both complete run directories, comparison JSON, playback rate, source revision/diff, and the exact GT file. Do not compare only endpoint displacement or select the best-looking repeat. If reporting a later-segment score, state whether the alignment is retained from the whole run or fitted again after cropping.

## 13. Current research decision

The present scalar confidence rule has no demonstrated repeatable accuracy benefit on mocap-shake. The latest slow test reproduced a large early filtering transient. No further identical isotropic reruns are needed just to restate that observation.

The proposed next isolated experiment is reference-based **coordinate refinement with baseline covariance everywhere**, enabled only after baseline initialization. That mode and its runner are not included in the current code. Do not try `coordinates` as an environment value; the existing mode parser accepts only `full`, `baseline`, and `isotropic`.

## 14. References

- Project base: https://github.com/rpng/open_vins
- OpenVINS documentation: https://docs.openvins.com/
- TUM-VIE official dataset: https://cvg.cit.tum.de/data/datasets/visual-inertial-event-dataset
- Dataset paper: https://arxiv.org/abs/2108.07329

This README accompanies the work compilation report. It describes the retained project tools and current configuration, not a new source-code release or a measured guarantee of real-time accuracy.

## 15. Deterministic offline runner (no ROS playback)

Inside the container, one command builds (first time only, into `build_offline` next to the repository) and runs:

```bash
project_tools/run_offline.sh <converted dir> <raw dir> isotropic state.txt 22
```

- `<raw dir>` contains `left_images/`, `imu_data.txt`; `<converted dir>` is the converter output (`--prepare-only` is enough). The last argument is the first image index; indices up to about 20 fall into the alternating-exposure start-up.
- Repeated runs are bit-identical. Exposure processing starts after the first filter update, so all modes share the same initial state (`OV_EXPOSURE_FROM_START=1` activates it from the first image, as the ROS path does).
- `OV_EXPOSURE_SPLIT=gate` (or `weight`): use the per-observation R only in the chi2 gate (or only in the update).
- Extra modes: `gyro` (KLT starts at the gyro-predicted pixel), `cross` (`gyro` + blur-to-blur matching), `gyroiso` (`gyro` + the scalar R rule), `coord` (reference-patch refinement of `full`, configured R everywhere).
- `OV_EXPOSURE_NOISE="s0,a"` sets R = (s0² + (a·streak)²) I for baseline, gyro and cross; `OV_FAST_ACTIVE=10` sets the FAST threshold after initialization. Both are experimental: small-sigma settings diverged on mocap-shake2.
- Compare modes over several first-image indices. One pair of runs is not evidence: on mocap-shake the baseline alone varies between 3.2 and 4.9 cm.
- `OV_BLAME=4,0 OV_EXPOSURE_NOISE=0.6,0` with mode `baseline`: soft gate. Tracks get Student-t weights (nu = 4) instead of the hard chi2 gate. Lowest-risk setting so far in mono, but the covariance becomes more overconfident. Keep the second number 0; 1 is unstable.
- `relink` (search again for lost points) and `hses` / `hsesiso` (port of the HS-ES-VINS front end) are negative or mixed results, kept for reference.
- Stereo: a config with two cameras and `right_images/` in the raw directory; modes `baseline` and `isotropic` only. `OV_STEREO_CHECK=1` adds a left-right epipolar check.
