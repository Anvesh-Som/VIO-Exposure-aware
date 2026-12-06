# Exposure VIO measurement diagnostics

This records the actual running C++ matcher and MSCKF whitening path. It is not a Python reimplementation of the exposure algorithm. It adds no ROS topics or GUI callbacks. Without `OV_EXPOSURE_DEBUG_DIR`, recording and diagnostic model evaluations are disabled.

## Compatibility

The supplied `asked.zip` was checked: all 32 uploaded files match the audited source, including the launcher. The installer checks SHA-256 hashes of the four modified files against that version. It refuses to apply to different sources. It does not overwrite another version or attempt a fuzzy installation. If it refuses after later edits, provide the changed files so the patch can be adapted.

## Install in the Galactic Docker container

Place this folder at `/ws/ExposureVIO_Diagnostics`. In a sourced Galactic shell:

```bash
python3 /ws/ExposureVIO_Diagnostics/install.py /ws/src/open_vins --check-only
python3 /ws/ExposureVIO_Diagnostics/install.py /ws/src/open_vins
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

## Record a diagnostic exposure run

Use a fresh directory for each recording. The included wrapper reproduces the current launcher's settings and directs state, timing, and log files into the diagnostic directory. Your existing benchmark outputs are preserved. Inside Docker:

```bash
bash /ws/ExposureVIO_Diagnostics/record.sh \
  /datasets/mocapshake_openvins /datasets/mocapshake_debug
```

In a second sourced Docker shell:

```bash
ros2 bag play /datasets/mocapshake_openvins/bag --rate 0.2
```

After playback ends, stop the estimator with Ctrl+C so all files close. Slower playback is intentional for this diagnostic run: additional model evaluations and file writes have overhead. Do not use its timing or trajectory as the benchmark result. Normal accuracy tests should have diagnostics disabled and run at the chosen benchmark rate.

All surviving KLT observations enter `observations.csv`; sampling affects only the image snapshots. `msckf_observations.csv` records observations that reach the measurement-whitening and track-gating stage. Snapshot selection is the first feature in each status category in every tenth processed camera frame, capped at 100 snapshots across the process. This includes failed fits and missing references, not only good-looking successes. Prefix the wrapper command with `OV_EXPOSURE_DEBUG_EVERY=1` and use a fresh output directory if you need denser snapshots of a short interval. `OV_EXPOSURE_DEBUG_MAX` changes the cap.

## Render and view

Inside Docker, install plotting dependencies only if imports fail:

```bash
python3 -c 'import cv2, numpy, matplotlib'
# If needed:
apt-get update
apt-get install -y python3-opencv python3-numpy python3-matplotlib
```

Then:

```bash
python3 /ws/ExposureVIO_Diagnostics/render.py /datasets/mocapshake_debug
```

On the Ubuntu host, open the generated gallery:

```bash
xdg-open ~/datasets/mocapshake_debug/viewer/index.html
```

The gallery works without a server or Internet connection. Select a category or observation, or use Previous/Next. Every panel is also a PNG under `viewer/`. `viewer/summary.json` contains statistics over all recorded KLT observations and MSCKF observation rows.

## What each snapshot means

1. **Stored reference, 41 by 41 pixels.** The actual raw patch retained when predicted rotational streak was below 0.75 pixels. This is an assumption of sharpness, not proof of an optically sharp or translation-free patch. A missing reference is shown explicitly.
2. **Current 81 by 81 crop.** Cyan shows the seven predicted exposure-time locations at their actual pixel scale. Yellow is KLT, magenta is the committed refined location. A 16 by 16 pixel inset makes small streaks visible. The prediction is derived from the IMU and exposure; it is not a measured optical-flow track or a reconstructed trajectory of the scene point.
3. **Blur model at the KLT location, 11 by 11.** Actual forward-rendered reference values, including the fitted affine brightness adjustment.
4. **Observed patch at KLT, 11 by 11.** The raw current-image samples used for comparison.
5. **Blur model at the fitted location.** If fitting fails after evaluating an endpoint, this is explicitly labeled **not committed**; the point kept by the estimator is still KLT.
6. **Observed patch at that fitted location.** The observation window can move with the candidate coordinate. Before/after costs consequently compare patch fits, not a fixed set of ground-truth pixel correspondences.
7. **Photometric residual.** Fixed display range of -40 to +40 intensity units. A low residual does not establish a geometrically correct correspondence.
8. **Measurement covariance.** Baseline R, fitted inverse-Hessian covariance before the floor, and R sent by the tracker. Ellipse axes have radius two standard deviations, on the same pixel axes and scale. This is **not** the filter state/pose covariance P, and these ellipses are not labeled as 95% joint confidence regions. When available, the footer also gives the actual R used by MSCKF and the associated track gate result. Without a matching updater row, the baseline display assumes the current configuration's 1 pixel squared and labels that assumption.

The matcher computes a fresh covariance per observation. There is no temporal Bayesian update from a previous image covariance to the next one. The useful comparison is **baseline isotropic R -> raw fitted R -> floored R -> actual updater R**.

## Questions the summary answers

- What fraction of surviving observations have predicted blur above 0.75 pixels?
- How many eligible-looking candidates actually fit, and why do others return early?
- How large are coordinate corrections (median, 95th percentile, and number below 0.01 pixels)?
- How many successful fits produce identity covariance after the eigenvalue floor?
- How many observation rows in the updater use an R different from baseline?
- How many retain appreciable anisotropy (eigenvalue ratio above 1.05)?
- Do selected tracker observations appear in tracks passing the MSCKF chi-square test?

Covariance is in pixel squared units. An eigenvalue ratio of 1 means an isotropic circle. The 1.05 and 0.01-pixel thresholds are descriptive diagnostic cutoffs, not calibrated correctness tests.

**No matching updater row is not proof of rejection.** The feature may be from initialization, still alive, dropped before triangulation, rejected by triangulation/refinement, unused when playback ended, or rejected earlier in the pipeline. The recorded chi-square decision is a whole-track decision after nullspace projection, not an independent per-observation decision. Repeated uses of an observation are recorded separately and summary names distinguish observation rows from unique tracker observations.

The visualization does not provide per-feature ground-truth coordinates or validate covariance calibration. Those require separate controlled experiments or independently established correspondences. It also does not show features already lost by KLT/RANSAC; this MVP's exposure fitting happens after that stage.

## Return to normal operation

The wrapper's environment settings are local to its process. If you also exported them manually in a terminal, clear them there:

```bash
unset OV_EXPOSURE_DEBUG_DIR OV_EXPOSURE_DEBUG_EVERY OV_EXPOSURE_DEBUG_MAX
```

No source removal is needed to disable recording. If you want to remove the patch entirely:

```bash
python3 /ws/ExposureVIO_Diagnostics/install.py /ws/src/open_vins --undo
cd /ws
colcon build --symlink-install --packages-up-to ov_msckf
source /ws/install/setup.bash
```

The reverse patch check refuses to remove incompatible later edits.

## Validation and limits

- The diagnostic patch and exact-source installer were checked against the available project source.
- The instrumented matcher and diagnostic writer were compiled and run on a controlled synthetic rotation-blur example. Diagnostic on/off outputs matched exactly in that test. Input midpoint error was 0.4301 pixels; fitted error was 0.00236 pixels. Raw covariance eigenvalues were 0.001933 and 0.004772 pixel squared; both became 1 after the floor. This is a controlled example, **not a measurement from TUM-VIE**, and is not evidence of real-data accuracy gains.
- The renderer was exercised on that actual C++ export, including the identity-floor case. The tracker/updater syntax checks are recorded in `VALIDATION.txt`.
- A complete ROS 2 Galactic build and rosbag playback need to be run in your Docker environment. No new pose-accuracy claim is made by this diagnostic package.

License: GPL-3.0-or-later, consistent with the OpenVINS source being instrumented.
