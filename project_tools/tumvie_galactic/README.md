# TUM-VIE -> ROS 2 Galactic -> exposure-aware OpenVINS

Use the **left conventional grayscale camera and calibrated IMU**. This bundle
contains the converter, sequence-specific calibration generator, strict exposure
CSV handling, patch installer, launch helper, verifier, and tests.

## 1. Inside your existing Galactic Docker container

All paths below are **container paths**. Put this extracted `tumvie_galactic`
folder at `/ws/tumvie_galactic`, next to your existing `/ws/src/open_vins` checkout.
Your dataset must also be visible inside the container through a bind mount or
`docker cp`. You do not need to recreate the working container.

```bash
source /opt/ros/galactic/setup.bash
apt-get update
apt-get install -y python3-opencv python3-numpy python3-yaml \
  ros-galactic-rosbag2-py ros-galactic-ros2bag \
  ros-galactic-rosbag2-storage-default-plugins
```

Run apt as root, or prefix it with `sudo` if your container uses a non-root user.
Use `/usr/bin/python3`, not a Conda Python, so Galactic's Python bindings load.

## 2. Install the OpenVINS code update and rebuild

```bash
/usr/bin/python3 /ws/tumvie_galactic/install_patch.py --repo /ws/src/open_vins
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

The installer recognizes either our earlier exposure MVP patch or unmodified
upstream revision **69488123ed9362dd44b6f28e7f4680abbff1442b**. It checks before
applying, never commits or overwrites an existing conflicting edit, and is safe
to rerun. It includes the complete exposure patch, so the earlier download is
not needed for a clean checkout. If your checkout has diverged, it stops without
modifying files; retain that checkout and use a separate workspace at the pinned
revision if needed:

```bash
mkdir -p /ws_tumvie/src
cd /ws_tumvie/src
git clone https://github.com/rpng/open_vins.git
git -C open_vins checkout 69488123ed9362dd44b6f28e7f4680abbff1442b
/usr/bin/python3 /ws/tumvie_galactic/install_patch.py --repo /ws_tumvie/src/open_vins
cd /ws_tumvie
colcon build --symlink-install --packages-up-to ov_msckf
source /ws_tumvie/install/setup.bash
```

## 3. Extract one sequence and convert it

Start with `mocap-6dof`. Only its **vi_gt_data** archive is needed. Its expected
extracted layout is:

```text
/datasets/mocap-6dof/
  left_images/
    00000.jpg ...
    image_timestamps_left.txt
    image_exposures_left.txt
  right_images/ ...             (unused)
  imu_data.txt
  mocap_data.txt
```

If you have the archive instead of this layout:

```bash
mkdir -p /datasets/mocap-6dof
tar -xzf /datasets/mocap-6dof-vi_gt_data.tar.gz -C /datasets/mocap-6dof
```

Create a **new** output directory (the converter refuses to overwrite):

```bash
/usr/bin/python3 /ws/tumvie_galactic/convert_tumvie.py \
  --input /datasets/mocap-6dof \
  --sequence mocap-6dof \
  --output /datasets/mocap6dof_openvins

ros2 bag info /datasets/mocap6dof_openvins/bag
/usr/bin/python3 /ws/tumvie_galactic/verify_conversion.py /datasets/mocap6dof_openvins
```

The output contains:

- `bag/`: native Galactic SQLite3/CDR bag, `/cam0/image_raw` and `/imu0`.
- `exposure.csv`: integer `timestamp_ns,exposure_ns`, one row per image.
- `config/`: complete estimator, camera, and IMU YAML files.
- `groundtruth_imu.tum`: IMU ground-truth poses, when mocap is present.
- `conversion.json`: counts, calibration selection, input assumptions, completion flag.

Camera IDs and metadata are paired by **numerical image ID**, not archive order.
TUM-VIE timestamps and exposure durations are fractional microseconds; Decimal
conversion rounds to nanoseconds without an intermediate float. Bag header times,
bag record times, and CSV timestamps agree exactly. All original IMU readings
are retained, and the bag is written in timestamp order. No wall-clock timestamps,
rebasing, resampling, brightness-derived exposure, or synthetic IMU is introduced.

The released `imu_data.txt` explicitly says it is calibrated. The converter does
not apply bias/scale calibration again. It also preserves released synchronized
image/IMU times and defaults OpenVINS's additional camera-IMU offset to zero.
The JSON's `cam_time_offset_ns` is **not** blindly applied again. If a different
export genuinely requires an additional offset, `--camera-imu-offset SECONDS`
sets OpenVINS's convention `t_imu = t_cam + offset` and is recorded in the manifest.

Calibration A/B is selected by sequence name. The bundled original JSON files
provide camera 0 (left visual, not left event) KB4 parameters and `T_imu_cam`.
Generated OpenVINS YAML uses equidistant projection at the original 1024 x 1024
resolution, identity residual IMU intrinsics, supplied noise parameters, fixed
camera calibration, and `max_slam: 0`. It keeps all frames, including the startup
exposure alternation. Initializer tuning may still depend on sequence motion;
a successful conversion does not guarantee VIO initialization.

Ground truth is **not** fed to the estimator. Its marker pose is composed with
`inverse(T_imu_marker)` to obtain IMU pose in mocap world. No additional GT time
shift is applied to the released synchronized timestamps. Align this trajectory
with the estimated trajectory for evaluation, only where GT is available. The
`state_*.txt` output is OpenVINS's extended state format, not a TUM trajectory.

## 4. Run the estimator and bag in two container terminals

In each terminal source the same Galactic environment and built workspace.

**Terminal 1, exposure-aware run:**

```bash
source /opt/ros/galactic/setup.bash
source /ws/install/setup.bash
bash /ws/tumvie_galactic/run_openvins.sh /datasets/mocap6dof_openvins
```

If using the fresh workspace, source `/ws_tumvie/install/setup.bash` instead.
Wait until the node prints that it is subscribing to the camera and IMU.

**Terminal 2, playback:**

```bash
source /opt/ros/galactic/setup.bash
ros2 bag play /datasets/mocap6dof_openvins/bag --rate 0.1
```

Start slowly because this research patch fitter has not been optimized. Playback
rate changes arrival speed, not sensor timestamps or exposure duration. Wait for
the estimator to finish processing after playback ends, then press Ctrl+C in
Terminal 1. `[EXPOSURE]` debug lines show candidate and accepted patch fits. Zero
accepted fits can mean insufficient rotation blur, no sharp reference, or failed
fits; it is not itself proof the converter is broken.

The helper reads the generated configuration directly and enables
`serial_processing`. This uses one subscriber executor, processes images after
IMU coverage reaches the exposure end, and also drains already-covered images
when the image callback arrives. The patch fixes a callback timestamp captured
by reference in the earlier code and increases queue depths for slow bag replay.
A supplied CSV with an unmatched image timestamp now stops with a clear error.

**Baseline:** stop/restart the estimator, then replay the same bag from the start:

```bash
bash /ws/tumvie_galactic/run_openvins.sh /datasets/mocap6dof_openvins --baseline
```

This omits the CSV and uses ordinary KLT/default measurement noise in the patched
binary, with the same input, calibration and serial subscriber processing.
Outputs are `state_exposure.txt`, `state_baseline.txt`, their `state_std_*.txt`
files, and `timing_exposure.csv` / `timing_baseline.csv`. Repeating a mode replaces
that mode's output files, so copy results first if retaining multiple runs.

Do not move the converted output after generating it: config paths are absolute
container paths. Regenerate at the desired location if you move to another mount.
The converter accepts the released complete sequence layout. It intentionally
rejects missing image IDs, count mismatches, uncalibrated IMU headers, and IMU
that fails to bracket an exposure instead of guessing associations.

## Verification performed for this bundle

- Downloaded the official `mocap-6dof` visual/inertial archive.
- Converted all **390 left frames, 3,913 IMU readings, and 390 exposures** through
  the production conversion path using an independent Galactic CDR test adapter.
  Deserialized the result and checked counts, exact image/CSV/header stamps,
  topic types, monotonicity, image payload lengths, and IMU coverage.
- Verified generated YAML using OpenCV FileStorage. Ran Python unit tests for
  timestamp precision, missing-image rejection, quaternion conversion and
  marker-to-IMU transformation direction. Compiled/ran the actual C++ CSV parser
  with C++14, including malformed/empty/duplicate CSV rejection.
- Checked complete and incremental patch installation in separate checkouts,
  including repeat installation without reapplying.

**Not verified here:** native `rosbag2_py` execution in a Galactic installation,
full ROS 2 compilation of the updated estimator, DDS playback, or VIO trajectory
accuracy. ROS is unavailable in this workspace. The bag writer calls were checked
against Galactic's own bindings; `verify_conversion.py` performs the native
message-deserialization check in your container. The adapter test does not replace
that check. The exposure model remains the rotation-only research MVP discussed
previously, with uncalibrated feature uncertainty and ordinary KLT preceding fits.

## Sources and licenses

- TUM-VIE: https://cvg.cit.tum.de/data/datasets/visual-inertial-event-dataset
- Paper: https://arxiv.org/abs/2108.07329
- Calibration originals: `https://tumevent-vi.vision.in.tum.de/camera-calibration{A,B}.json`
  and `mocap-imu-calibration{A,B}.json`. TUM-VIE data/calibration attribution:
  Simon Klenk, Jason Chui, Nikolaus Demmel, Daniel Cremers, IROS 2021, CC BY 4.0.
- OpenVINS: https://github.com/rpng/open_vins , pinned revision above.
  The template and OpenVINS-derived patches are GPL-3.0-or-later; see
  `LICENSE_OPENVINS`. The new companion scripts are also GPL-3.0-or-later.
- Galactic writer API: https://github.com/ros2/rosbag2/tree/galactic/rosbag2_py
