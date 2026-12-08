#!/usr/bin/env python3
"""Convert the released TUM-VIE left visual camera and calibrated IMU to ROS 2 Galactic.

Run with Galactic's system Python after sourcing /opt/ros/galactic/setup.bash.
Native rosbag2_py writes SQLite3/CDR; no ROS 1 installation or event SDK is used.
"""
import argparse
import csv
import heapq
import json
import math
import re
import sys
from decimal import Decimal, InvalidOperation, ROUND_HALF_EVEN
from pathlib import Path

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
CALIBRATION_A = {"loop-floor0", "loop-floor1", "loop-floor2", "loop-floor3",
                 "mocap-desk", "mocap-desk2", "skate-easy"}
CALIBRATION_B = {"mocap-1d-trans", "mocap-3d-trans", "mocap-6dof", "mocap-shake",
                 "mocap-shake2", "office-maze", "running-easy", "running-hard",
                 "skate-hard", "floor2-dark", "slide", "bike-easy", "bike-hard",
                 "bike-dark", "bike-night"}


def us_to_ns(value):
    """Round fractional microseconds to the closest integer nanosecond, without float loss."""
    try:
        value = Decimal(str(value)) * 1000
        if not value.is_finite():
            raise ValueError("nonfinite timestamp or exposure")
        return int(value.to_integral_value(rounding=ROUND_HALF_EVEN))
    except InvalidOperation as exc:
        raise ValueError("invalid microsecond value: " + str(value)) from exc


def rows(path, columns):
    result = []
    with path.open(encoding="utf-8-sig") as stream:
        for line_no, line in enumerate(stream, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            fields = line.replace(",", " ").split()
            if len(fields) not in columns:
                raise ValueError("{}:{}: expected {} columns, got {}".format(path, line_no, columns, len(fields)))
            result.append(fields)
    if not result:
        raise ValueError("empty data file: " + str(path))
    return result


def ordered_times(values, label):
    if any(t < 0 or t // 10**9 > 2147483647 for t in values):
        raise ValueError(label + ": timestamp is outside ROS 2 builtin Time range")
    if any(b <= a for a, b in zip(values, values[1:])):
        raise ValueError(label + ": timestamps must be strictly increasing after ns rounding")


def image_files(directory):
    files = [p for p in directory.iterdir() if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png"}]
    if not files or any(not p.stem.isdigit() for p in files):
        raise ValueError("expected numbered image files (e.g. 00000.jpg) in " + str(directory))
    files.sort(key=lambda p: int(p.stem))
    ids = [int(p.stem) for p in files]
    if ids != list(range(len(files))):
        raise ValueError("image IDs must start at 0 and be contiguous; refusing to shift metadata onto wrong images")
    return files


def pose_matrix(values):
    """T_parent_child from a JSON pose with Hamilton quaternion [qx,qy,qz,qw]."""
    q = np.array([values[k] for k in ("qx", "qy", "qz", "qw")], dtype=float)
    if not np.isfinite(q).all() or not np.isclose(np.linalg.norm(q), 1, atol=1e-3):
        raise ValueError("invalid calibration quaternion")
    q /= np.linalg.norm(q)
    x, y, z, w = q
    T = np.eye(4)
    T[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    T[:3, 3] = [values[k] for k in ("px", "py", "pz")]
    if not np.isfinite(T).all():
        raise ValueError("nonfinite calibration transform")
    return T


def quaternion_xyzw(R):
    # OpenCV's Rodrigues avoids a new scipy dependency and the trace=-1 singularity.
    rvec, _ = cv2.Rodrigues(R)
    angle = float(np.linalg.norm(rvec))
    if angle < 1e-12:
        return np.array([0., 0., 0., 1.])
    return np.r_[rvec[:, 0] * (math.sin(angle / 2) / angle), math.cos(angle / 2)]


def write_yaml(path, value):
    # OpenCV FileStorage does not accept PyYAML's indentless block sequences.
    class OpenCVDumper(yaml.SafeDumper):
        def ignore_aliases(self, data):
            return True
    OpenCVDumper.add_representer(list, lambda dumper, seq: dumper.represent_sequence(
        "tag:yaml.org,2002:seq", seq, flow_style=True))
    text = "%YAML:1.0\n---\n" + yaml.dump(value, Dumper=OpenCVDumper, sort_keys=False, width=4096)
    path.write_text(text, encoding="utf-8")
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise ValueError("OpenCV could not parse generated config: " + str(path))
    fs.release()


def prepare_config(output, calibration, image_shape, camera_imu_offset):
    camera = calibration["intrinsics"][0]
    if camera["camera_type"] != "kb4":
        raise ValueError("this converter supports the released KB4 visual calibration")
    width, height = map(int, calibration["resolution"][0])
    if tuple(image_shape) != (height, width):
        raise ValueError("image resolution does not match calibration; use original full-resolution images")
    c = camera["intrinsics"]
    cam = {"T_imu_cam": pose_matrix(calibration["T_imu_cam"][0]).tolist(),
           "cam_overlaps": [], "camera_model": "pinhole", "distortion_model": "equidistant",
           "intrinsics": [float(c[k]) for k in ("fx", "fy", "cx", "cy")],
           "distortion_coeffs": [float(c[k]) for k in ("k1", "k2", "k3", "k4")],
           "resolution": [width, height], "rostopic": "/cam0/image_raw",
           "timeshift_cam_imu": camera_imu_offset}
    # The released imu_data.txt is already calibrated. Do not apply the JSON's
    # scale/misalignment/bias coefficients a second time.
    identity = np.eye(3).tolist()
    imu = {"T_i_b": np.eye(4).tolist(), "rostopic": "/imu0", "model": "kalibr",
           "time_offset": 0., "update_rate": float(calibration["imu_update_rate"]),
           "accelerometer_noise_density": float(max(calibration["accel_noise_std"])),
           "accelerometer_random_walk": float(max(calibration["accel_bias_std"])),
           "gyroscope_noise_density": float(max(calibration["gyro_noise_std"])),
           "gyroscope_random_walk": float(max(calibration["gyro_bias_std"])),
           "Tw": identity, "Ta": identity, "R_IMUtoGYRO": identity, "R_IMUtoACC": identity,
           "Tg": np.zeros((3, 3)).tolist()}
    config_dir = output / "config"
    config_dir.mkdir()
    write_yaml(config_dir / "kalibr_imucam_chain.yaml", {"cam0": cam})
    write_yaml(config_dir / "kalibr_imu_chain.yaml", {"imu0": imu})
    text = (HERE / "estimator_template.yaml").read_text()
    # Keep required OpenVINS options from the pinned upstream template.
    opts = yaml.safe_load(text.split("\n", 1)[1])
    opts.update(use_stereo=False, max_cameras=1, max_slam=0, use_aruco=False, use_mask=False,
                calib_cam_extrinsics=False, calib_cam_intrinsics=False, calib_cam_timeoffset=False,
                downsample_cameras=False, track_frequency=1000., histogram_method="NONE",
                record_timing_information=True, record_timing_filepath=str(output / "timing.csv"),
                filepath_est=str(output / "state_estimate.txt"), filepath_std=str(output / "state_std.txt"),
                filepath_gt=str(output / "state_groundtruth.txt"))
    opts.pop("mask0", None)
    opts.pop("mask1", None)
    write_yaml(config_dir / "estimator_config.yaml", opts)


def write_groundtruth(source, output, mocap_calibration):
    data = rows(source, {8})
    T_marker_imu = np.linalg.inv(pose_matrix(mocap_calibration["T_imu_marker"]))
    times = [us_to_ns(row[0]) for row in data]
    ordered_times(times, "ground truth")
    with (output / "groundtruth_imu.tum").open("w") as stream:
        stream.write("# timestamp[s] tx ty tz qx qy qz qw; IMU pose in mocap world\n")
        for t, row in zip(times, data):
            values = dict(zip(("px", "py", "pz", "qx", "qy", "qz", "qw"), map(float, row[1:])))
            T_world_imu = pose_matrix(values) @ T_marker_imu
            q = quaternion_xyzw(T_world_imu[:3, :3])
            stream.write("{}.{:09d} {}\n".format(t // 10**9, t % 10**9,
                         " ".join("{:.12g}".format(v) for v in np.r_[T_world_imu[:3, 3], q])))


def write_bag(output, files, stamps, imu_rows, imu_stamps):
    try:
        import rosbag2_py
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import Image, Imu
    except ImportError as exc:
        raise RuntimeError("Run inside the Galactic container with /usr/bin/python3 after sourcing "
                           "/opt/ros/galactic/setup.bash; install ros-galactic-rosbag2-py.") from exc
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(output / "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    for name, kind in [("/cam0/image_raw", "sensor_msgs/msg/Image"), ("/imu0", "sensor_msgs/msg/Imu")]:
        writer.create_topic(rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format="cdr"))
    # Heap merge preserves time ordering; IMU comes first on an exact timestamp tie.
    expected_shape = cv2.imread(str(files[0]), cv2.IMREAD_GRAYSCALE).shape
    records = heapq.merge(((t, 0, i) for i, t in enumerate(imu_stamps)),
                         ((t, 1, i) for i, t in enumerate(stamps)))
    for t, kind, i in records:
        if kind:
            image = cv2.imread(str(files[i]), cv2.IMREAD_GRAYSCALE)
            if image is None or image.dtype != np.uint8 or image.ndim != 2:
                raise ValueError("cannot decode image: " + str(files[i]))
            if image.shape != expected_shape:
                raise ValueError("image dimensions changed within sequence: " + str(files[i]))
            msg = Image()
            msg.header.frame_id = "cam0"
            msg.height, msg.width = image.shape
            msg.encoding = "mono8"
            msg.is_bigendian = 0
            msg.step = int(image.shape[1])
            msg.data = np.ascontiguousarray(image).tobytes()
            topic = "/cam0/image_raw"
        else:
            msg = Imu()
            msg.header.frame_id = "imu0"
            msg.orientation.w = 1.
            msg.orientation_covariance[0] = -1.  # No orientation is measured by this dataset IMU.
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, imu_rows[i][1:4])
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, imu_rows[i][4:7])
            topic = "/imu0"
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 10**9)
        writer.write(topic, serialize_message(msg), t)
    del writer  # Galactic closes SQLite and writes metadata.yaml in the destructor.


def convert(args):
    source, output = args.input.resolve(), args.output.resolve()
    if output.exists():
        raise ValueError("output already exists; choose a new directory: " + str(output))
    sequence = args.sequence or re.sub(r"-vi_gt_data$", "", source.name)
    if args.calibration_set == "auto":
        if sequence in CALIBRATION_A:
            selected = "A"
        elif sequence in CALIBRATION_B:
            selected = "B"
        else:
            raise ValueError("unknown sequence name; set --sequence or explicitly select --calibration-set A/B")
    else:
        selected = args.calibration_set
    calibration = json.loads((HERE / "calibration" / ("camera-calibration" + selected + ".json")).read_text())["value0"]
    mocap = json.loads((HERE / "calibration" / ("mocap-imu-calibration" + selected + ".json")).read_text())["value0"]
    image_dir = source / "left_images"
    files = image_files(image_dir)
    stamps = [us_to_ns(r[0]) for r in rows(image_dir / "image_timestamps_left.txt", {1})]
    exposures = [us_to_ns(r[0]) for r in rows(image_dir / "image_exposures_left.txt", {1})]
    if not (len(files) == len(stamps) == len(exposures)):
        raise ValueError("image/timestamp/exposure counts differ: {}, {}, {}".format(len(files), len(stamps), len(exposures)))
    ordered_times(stamps, "images")
    if any(e <= 0 or e > 10**9 for e in exposures):
        raise ValueError("exposures must be positive and at most 1 second")
    imu_path = source / "imu_data.txt"
    if "calibrated imu data" not in imu_path.open().readline().lower():
        raise ValueError("expected the released calibrated imu_data.txt; refusing to assume raw IMU calibration")
    imu_rows = rows(imu_path, {7, 8})
    imu_stamps = [us_to_ns(r[0]) for r in imu_rows]
    ordered_times(imu_stamps, "IMU")
    if not np.isfinite(np.array([list(map(float, r[1:7])) for r in imu_rows])).all():
        raise ValueError("nonfinite IMU measurements")
    offset_ns = int(round(args.camera_imu_offset * 10**9))
    # Several released sequences start with one image taken before the first IMU sample: drop such leading images.
    skip = 0
    while 2 * (stamps[skip] + offset_ns - imu_stamps[0]) < exposures[skip]:
        skip += 1
    files, stamps, exposures = files[skip:], stamps[skip:], exposures[skip:]
    print("Dropped {} leading images without IMU coverage".format(skip))
    for t, e in zip(stamps, exposures):
        if 2 * (t + offset_ns - imu_stamps[0]) < e or 2 * (imu_stamps[-1] - t - offset_ns) < e:
            raise ValueError("IMU does not bracket an image exposure; check that the complete released IMU file is present")
    first_image = cv2.imread(str(files[0]), cv2.IMREAD_GRAYSCALE)
    if first_image is None:
        raise ValueError("cannot read first image")
    width, height = calibration["resolution"][0]
    if first_image.shape != (height, width):
        raise ValueError("image resolution differs from supplied full-resolution calibration")
    if not args.prepare_only:
        try:
            import rosbag2_py  # noqa: F401
            from rclpy.serialization import serialize_message  # noqa: F401
        except ImportError as exc:
            raise RuntimeError("Source Galactic inside Docker and run /usr/bin/python3; "
                               "rosbag2_py is required to create the bag. No output was written.") from exc
    # Do input validation before opening any bag or creating output.
    output.mkdir(parents=True)
    prepare_config(output, calibration, first_image.shape, args.camera_imu_offset)
    with (output / "exposure.csv").open("w", newline="") as stream:
        w = csv.writer(stream)
        w.writerow(["timestamp_ns", "exposure_ns"])
        w.writerows(zip(stamps, exposures))
    if (source / "mocap_data.txt").exists():
        write_groundtruth(source / "mocap_data.txt", output, mocap)
    manifest = {"sequence": sequence, "calibration_set": selected, "images": len(files), "imu": len(imu_rows),
                "exposure_ms_range": [min(exposures) / 1e6, max(exposures) / 1e6],
                "image_timestamp": "released mid-exposure timestamp, microseconds rounded to nanoseconds",
                "camera_imu_offset_seconds": args.camera_imu_offset,
                "imu_processing": "released calibrated measurements; no additional bias/scale/time correction",
                "ground_truth": "released marker poses composed with inverse(T_imu_marker); no time shift applied",
                "input": str(source), "complete": False}
    (output / "conversion.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if args.prepare_only:
        print("Prepared metadata/configuration only. No bag created. Output: " + str(output))
        return
    write_bag(output, files, stamps, imu_rows, imu_stamps)
    manifest["complete"] = True
    (output / "conversion.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print("Created {} images and {} IMU messages in {}".format(len(files), len(imu_rows), output / "bag"))
    print("Exposure CSV: " + str(output / "exposure.csv"))
    print("Config: " + str(output / "config" / "estimator_config.yaml"))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--input", required=True, type=Path, help="extracted directory containing left_images/ and imu_data.txt")
    p.add_argument("--output", required=True, type=Path, help="new output directory, visible inside your Docker container")
    p.add_argument("--sequence", help="e.g. mocap-6dof; inferred from input directory if omitted")
    p.add_argument("--calibration-set", choices=["auto", "A", "B"], default="auto")
    p.add_argument("--camera-imu-offset", type=float, default=0.,
                   help="OpenVINS t_imu=t_cam+offset; default 0 for released synchronized data")
    p.add_argument("--prepare-only", action="store_true", help="validate metadata and generate config/CSV without ROS dependencies")
    args = p.parse_args()
    if not math.isfinite(args.camera_imu_offset):
        p.error("camera-imu offset must be finite")
    try:
        convert(args)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
