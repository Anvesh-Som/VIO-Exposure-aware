# TUM-VIE input tools for ROS 2 Galactic

These tools convert the released left conventional camera, calibrated IMU, and per-frame exposure metadata into exposure-aware OpenVINS inputs. See the [project README](../../README.md) for build, initialization, patch-fitting, and RMSE commands.

## Conversion

Run with Galactic's system Python:

```bash
source /opt/ros/galactic/setup.bash
/usr/bin/python3 convert_tumvie.py \
  --input /datasets/mocap-shake-vi_gt_data \
  --sequence mocap-shake \
  --output /datasets/mocapshake_openvins

/usr/bin/python3 verify_conversion.py /datasets/mocapshake_openvins
```

The input must contain `left_images/`, its timestamp and exposure files, and `imu_data.txt`. Optional `mocap_data.txt` supplies ground truth. The output directory must not exist.

| Output | Contents |
| --- | --- |
| `bag/` | Native Galactic SQLite3/CDR image and IMU messages |
| `exposure.csv` | Exact image-header timestamps and durations in nanoseconds |
| `config/` | Monocular estimator and camera/IMU configuration |
| `groundtruth_imu.tum` | Optional IMU-frame poses for evaluation |
| `conversion.json` | Calibration choice, counts, assumptions, and conversion status |

## Calibration and timing

- `calibration/` contains the released TUM-VIE camera/IMU and marker/IMU transforms. The semantic sequence name selects set A or B; mocap-6dof and mocap-shake use B.
- Images retain full resolution to match the supplied intrinsics.
- Released IMU samples are already calibrated. Identity residual intrinsics avoid applying that calibration twice.
- Ground truth uses `T_world_imu = T_world_marker * inverse(T_imu_marker)`.
- Decimal parsing retains nanosecond precision when converting fractional microseconds.
- The converter requires increasing timestamps and IMU coverage of the complete exposure. It does not silently repair unsupported recordings.
- Generated paths are absolute. Convert at the location used for playback inside the container.

The estimator template retains upstream defaults. Configure the moving-sequence initialization using the command in the project README.

## Tests

```bash
python3 tests/test_converter.py
```

`tests/integration_without_ros.py` is an optional adapter using `rosbags==0.9.23` to check serialization separately. Production conversion uses Galactic's native `rosbag2_py` writer.

License: [GNU GPL v3](LICENSE_OPENVINS). Dataset: [TUM-VIE](https://cvg.cit.tum.de/data/datasets/visual-inertial-event-dataset).
