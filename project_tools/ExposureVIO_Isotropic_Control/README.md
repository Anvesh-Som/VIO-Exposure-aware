# Step 1: scalar exposure-weighting control

This is the first experiment only. It adds a small mode switch to the existing monocular KLT pipeline. It does not recalibrate noise, change the covariance floor, extend reference lifetime, add a detector, or change the initializer, calibration, ROS callback threading, dataset conversion, or topics.

## Compatibility

Targets the code in `asked.zip` WITH the diagnostic patch already installed, as used to generate `mocapshake_debug.zip`. The installer checks the exact source hashes of TrackKLT.cpp and ExposureDebug.h. It stops on a mismatch. Keep the diagnostic patch installed. No fresh OpenVINS checkout or new GitHub link is needed.

## The two runs

| Mode | Feature coordinates | Measurement covariance | Patch references/fitting |
|---|---|---|---|
| baseline | Original KLT | Configured baseline R | Disabled |
| isotropic | Original KLT | Existing scalar blur rule | Disabled |

Both modes load the same exposure CSV, use the same IMU exposure buffer/camera readiness condition, and compute the same per-feature rotational streak predictor. The baseline ignores that prediction when choosing R. Thus the intended difference in measurement treatment is scalar covariance adaptation. This baseline is a control within our modified OpenVINS setup, not an independently verified stock-OpenVINS run.

For predicted streak L below 0.75 px, use the configured baseline measurement noise. For L at least 0.75 px, isotropic mode uses the existing fallback rule:

    R = min(25, max(4, 0.25 * L * L)) * I    [pixel squared]

In the current configuration baseline R=I. These are the previously used heuristic thresholds and caps, not a new calibrated model. No coordinate refinement or reference fitting runs in either control. Therefore unlike the full prototype, isotropic mode also retains inflated R on observations for which patch fitting would have succeeded.

The initializer consumes unchanged KLT coordinates and its configured reprojection noise; the current initializer does not use the feature database's per-observation covariance. Nevertheless, scheduling and solver nondeterminism can still affect initialization. The comparison script checks the logged initialization values and warns when they differ. Matching printed values is a coarse check, not proof of bit-identical initialization.

The earlier `run_openvins.sh --baseline` omitted the exposure CSV, which changes camera readiness timing. Use the NEW runner for BOTH sides of this particular comparison. The old launcher is not modified, and the original full prototype remains the default when OV_EXPOSURE_CONTROL is unset.

## Install

Extract this folder into the host workspace mounted at /ws. Inside Docker:

```bash
source /opt/ros/galactic/setup.bash
python3 /ws/ExposureVIO_Isotropic_Control/install.py /ws/src/open_vins --check-only
python3 /ws/ExposureVIO_Isotropic_Control/install.py /ws/src/open_vins
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

If installation reports a mismatch, stop and provide the changed files it lists. Do not force the patch or replace the project with a fresh checkout.

## Run A: baseline

Terminal 1 in Docker, with Galactic and /ws/install/setup.bash sourced:

```bash
bash /ws/ExposureVIO_Isotropic_Control/run.sh \
  /datasets/mocapshake_openvins baseline \
  /datasets/mocapshake_controls/baseline_1
```

Check for the banner:

```text
[EXPOSURE CONTROL] mode=baseline; patch fitting=disabled
```

In terminal 2, after the estimator is spinning:

```bash
ros2 bag play /datasets/mocapshake_openvins/bag --rate 1.0
```

Let the entire bag finish, then Ctrl+C the estimator. Do not leave another estimator or bag player running during the next trial.

## Run B: isotropic

Restart the estimator as a new process in terminal 1:

```bash
bash /ws/ExposureVIO_Isotropic_Control/run.sh \
  /datasets/mocapshake_openvins isotropic \
  /datasets/mocapshake_controls/isotropic_1
```

Check for:

```text
[EXPOSURE CONTROL] mode=isotropic; patch fitting=disabled
```

Play the same full bag from the beginning in terminal 2 using the same 1.0 command. Stop the estimator after playback ends.

The runner creates new output directories and refuses to reuse an existing one. It copies the input configuration and exposure metadata into each run directory, writes states/timing/logs there, and disables diagnostic dumping for this benchmark. Old results and existing launchers are preserved. The environment switch is local to the runner process.

## Compare

```bash
python3 /ws/ExposureVIO_Isotropic_Control/compare.py \
  /datasets/mocapshake_controls/baseline_1 \
  /datasets/mocapshake_controls/isotropic_1 \
  /datasets/mocapshake_openvins/groundtruth_imu.tum \
  | tee /datasets/mocapshake_controls/comparison_1.json
```

Needs Python 3 and NumPy only, already used by the existing evaluation pipeline. It checks source config snapshots, exposure files, sequence paths, mode banners, zero patch-fit counts, and that scalar weighting actually occurs. Pose comparison uses exact shared saved timestamps and a separate rigid SE(3) alignment for each estimate, without fitting scale. GT intervals longer than 50 ms are excluded from interpolation. It reports position RMSE, maximum/final aligned error, pose counts, initialization signatures, and logged processing times. No rotation-error metric is added in this first step.

If initialization differs, do not interpret the RMSE difference as purely the effect of weighting. Share the result and logs first. If any file or mode check fails, fix that issue before comparing accuracy. The script cannot verify the manually chosen playback rate or guarantee that all input messages were delivered. Different pose counts or temporal coverage also warrant inspection.

Send the comparison JSON plus both run folders, or their state.txt and run.log files. One completed pair is the first check. Repetition can follow after we inspect mode correctness, initialization, and coverage. A single pair cannot establish a general or statistically reliable accuracy advantage.

## Interpretation

- Better isotropic RMSE would show that this simple noise policy can help on that run. It would not validate patch refinement or anisotropic noise.
- Similar RMSE would suggest little measured benefit from this scalar rule under those conditions.
- Worse RMSE would suggest this scalar policy weakens or misweights useful visual information, subject to the initialization/timing checks.
- Compare the full prototype later under matched conditions if we want to isolate its additional contribution. Do not substitute an old run with different initialization or timing for that comparison.

## Disable or remove

The current full prototype remains the default when the environment variable is unset. The control runner sets it only for its own process. If you manually exported it, unset it before using the old launcher:

```bash
unset OV_EXPOSURE_CONTROL
```

To remove the source patch, reverse it and rebuild:

```bash
python3 /ws/ExposureVIO_Isotropic_Control/install.py /ws/src/open_vins --undo
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

See VALIDATION.txt for checks performed here. The optional synthetic tracker test can be rerun with `bash /ws/ExposureVIO_Isotropic_Control/tests/run_tracker_test.sh /ws/src/open_vins`. It verifies control wiring and unchanged coordinates, not real-data accuracy. A full ROS 2 Galactic build and dataset run must still be completed in your Docker environment. License: GPL-3.0-or-later, consistent with OpenVINS.
