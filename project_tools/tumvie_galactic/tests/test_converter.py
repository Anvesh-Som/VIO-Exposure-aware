import json
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from convert_tumvie import us_to_ns, image_files, pose_matrix, quaternion_xyzw, write_yaml, write_groundtruth


class ConverterTests(unittest.TestCase):
    def test_decimal_precision_from_real_archive(self):
        self.assertEqual(us_to_ns("1.143278858000000007e+06"), 1143278858)
        self.assertEqual(us_to_ns("9.992900000000000205e+01"), 99929)
        self.assertEqual(us_to_ns("1700000000000000.123"), 1700000000000000123)
        with self.assertRaises(ValueError):
            us_to_ns("nan")

    def test_numeric_image_order_and_gap_rejection(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            for i in [2, 0, 1]:
                (p / ("%05d.jpg" % i)).touch()
            self.assertEqual([x.stem for x in image_files(p)], ["00000", "00001", "00002"])
            (p / "00001.jpg").unlink()
            with self.assertRaises(ValueError):
                image_files(p)

    def test_config_is_readable_by_opencv(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "config.yaml"
            write_yaml(p, {"cam0": {"T_imu_cam": np.eye(4).tolist(), "intrinsics": [748., 748., 490., 506.]},
                           "use_stereo": False})
            fs = cv2.FileStorage(str(p), cv2.FILE_STORAGE_READ)
            self.assertTrue(fs.isOpened())
            n = fs.getNode("cam0").getNode("T_imu_cam")
            self.assertEqual(n.size(), 4)
            self.assertEqual(n.at(0).at(0).real(), 1.)
            fs.release()

    def test_marker_to_imu_lever_arm_direction(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            source = p / "mocap_data.txt"
            source.write_text("# marker pose\n1000000 10 0 0 0 0 0 1\n")
            # T_IM has the marker one meter along IMU x. Thus IMU x is 9, not 11.
            calibration = {"T_imu_marker": dict(px=1, py=0, pz=0, qx=0, qy=0, qz=0, qw=1)}
            write_groundtruth(source, p, calibration)
            result = np.loadtxt(p / "groundtruth_imu.tum")
            self.assertEqual(result[1], 9.)
            np.testing.assert_allclose(result[4:], [0, 0, 0, 1])

    def test_pose_quaternion_roundtrip(self):
        q = dict(px=1, py=2, pz=3, qx=0, qy=0, qz=1, qw=0)
        T = pose_matrix(q)
        np.testing.assert_allclose(quaternion_xyzw(T[:3, :3]), [0, 0, 1, 0], atol=1e-8)


if __name__ == "__main__":
    unittest.main()
