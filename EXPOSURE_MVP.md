# Exposure-aware monocular OpenVINS MVP (ROS 2 Galactic)

This branch implements the rotation-only version of our strong exposure VIO model:
gyro-integrated image formation, patch fitting for the exposure-midpoint feature,
and an observation-specific 2 x 2 pixel covariance inside the MSCKF update.
There are no new estimator state variables. All behavior is opt-in: without
`exposure_csv`, ordinary OpenVINS tracking and default isotropic noise apply.

## Input contract

Create a two-column UTF-8 CSV **from measured camera metadata**:

```csv
timestamp_ns,exposure_ns
1403638123456789012,5800000
1403638123506789012,6400000
```

The first column must equal the `sensor_msgs/Image.header.stamp` in integer
nanoseconds after ROS 2 conversion. The second is the actual integration time,
not the camera frame period. No attempt is made to infer exposure from brightness.
Check the metadata source and the converted timestamps before running the bag.
With the TUM-VIE input update, an image absent from a supplied CSV stops the run.
Invalid, duplicate, empty, or greater-than-one-second durations stop startup with an error.
For baseline tracking, omit exposure_csv entirely. See the TUM-VIE converter bundle
README for the Galactic setup, serial processing launcher, and native bag conversion.
If the dataset has no measured exposure durations, this branch cannot validate
the exposure-aware model on that sequence.

## Build and launch

Use an Ubuntu 20.04 / ROS 2 Galactic environment with OpenVINS dependencies.
The repository includes `Dockerfile_ros2_20_04`. In a ROS 2 workspace, put this
checkout under `src/open_vins`, then:

```bash
source /opt/ros/galactic/setup.bash
colcon build --symlink-install --packages-up-to ov_msckf
source install/setup.bash
ros2 launch ov_msckf subscribe.launch.py config:=tum_vi use_stereo:=false max_cameras:=1 \
  rviz_enable:=false exposure_csv:=/absolute/path/to/exposure.csv
ros2 bag play /absolute/path/to/tumvi_ros2_bag
```

Copy `config/tum_vi/estimator_config.yaml` and its companion calibration and
mask files if you need different settings. Use `config_path:=/absolute/path/to/estimator_config.yaml`
to select that copy. In it, set `max_slam: 0` to evaluate only the MSCKF path,
and leave `downsample_cameras: false` (the patch code and supplied intrinsics
must agree on pixel scale). The calibration and image topics must match the bag.
Run the same bag first with `exposure_csv:=""` to establish a baseline.

## Implemented behavior

1. The ROS 2 subscriber buffers one second of IMU messages and waits through
   the end of an image's exposure before passing it to the estimator. It retains
   the image's original midpoint timestamp for propagation and MSCKF cloning.
2. KLT provides a coarse location. When the IMU predicts less than 0.75 px of
   rotation blur, the tracker may cache a raw 41 x 41 sharp patch. For a later
   blurred frame, it warps the reference with seven within-exposure rotations
   using the calibrated OpenVINS camera projection (including distortion).
3. An 11 x 11 image region is matched against this integrated prediction. A
   gain and offset handle local brightness changes. The fitted pixel coordinate
   and anisotropic inverse-curvature covariance are stored with the observation.
   Poor fits or references older than 0.35 s retain KLT with inflated isotropic
   noise when the predicted blur is large. Missing IMU coverage uses normal KLT.
4. Before each MSCKF feature's landmark null-space projection, its raw pixel
   residual, feature Jacobian, and state Jacobian are all whitened with that
   observation's 2 x 2 covariance. Standard measurements use the configured
   `up_msckf_sigma_px` value. Gating, measurement compression, and EKF update
   then operate with identity noise.

This is a **research MVP**, not a calibrated VIO performance result. The code
assumes global shutter, a predominantly static scene, and rotation-dominated
motion over the exposure. KLT and its RANSAC still run before patch refinement,
so severely blurred features lost by KLT cannot yet be recovered. The patch
curvature gets a conservative 1 px variance floor; its coverage needs to be
calibrated with synthetic known-midpoint trials before interpreting the filter's
reported uncertainty. No dataset or camera exposure metadata is bundled.

Useful baselines: stock OpenVINS; exposure patch coordinates with a fixed
isotropic covariance; and full patch + anisotropic covariance. Evaluate midpoint
feature error and covariance coverage on controlled renderings, then track survival,
MSCKF acceptance, runtime, and aligned trajectory error on real sequences.

The standalone synthetic smoke test builds without ROS:

```bash
g++ -std=c++17 -O2 -Iov_core/src -I/usr/include/eigen3 \
  ov_core/src/test_exposure_patch.cpp ov_core/src/track/ExposurePatch.cpp \
  $(pkg-config --cflags --libs opencv4) -o /tmp/exposure_patch_smoke
/tmp/exposure_patch_smoke
```
