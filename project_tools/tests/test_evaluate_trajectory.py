# SPDX-License-Identifier: GPL-3.0-or-later
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from evaluate_trajectory import associate, evaluate, load_states, rigid_errors


class TrajectoryEvaluationTests(unittest.TestCase):
    def setUp(self):
        self.points = np.array([[0., 0., 0.], [1., 0., 0.], [0., 2., 0.],
                                [0., 0., 3.], [1., 2., 3.]])

    def test_rigid_transform_has_zero_error(self):
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        truth = self.points @ rotation + [8., -4., 2.]
        np.testing.assert_allclose(rigid_errors(self.points, truth), 0., atol=1e-12)

    def test_alignment_does_not_fit_scale(self):
        self.assertGreater(float(rigid_errors(self.points, 2. * self.points).mean()), 0.1)

    def test_reflection_is_not_a_rigid_rotation(self):
        reflected = self.points * [-1., 1., 1.]
        self.assertGreater(float(rigid_errors(self.points, reflected).mean()), 0.1)

    def test_interpolation_skips_long_gaps_but_keeps_exact_samples(self):
        gt_times = np.array([0., .01, 1., 1.01])
        times = np.array([0., .005, .01, .5, 1., 1.005, 1.01, 2.])
        gt_positions = np.column_stack([gt_times, 2. * gt_times, -gt_times])
        positions = np.column_stack([times, 2. * times, -times])
        kept, selected, truth, counts = associate(times, positions, gt_times, gt_positions, .05)
        np.testing.assert_allclose(kept, [0., .005, .01, 1., 1.005, 1.01])
        np.testing.assert_allclose(selected, truth)
        self.assertEqual(counts, {"excluded_outside_gt": 1, "excluded_gt_gaps": 1})

    def test_rejects_tum_input_as_full_state(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "state.txt"
            np.savetxt(path, np.zeros((3, 8)))
            with self.assertRaises(ValueError):
                load_states(path)

    def test_file_evaluation_uses_openvins_position_columns(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            times = np.arange(5) * .01
            state = np.zeros((5, 17))
            state[:, 0] = times
            state[:, 5:8] = self.points + [4., 7., -2.]
            truth = np.column_stack([times, self.points, np.zeros((5, 3)), np.ones(5)])
            np.savetxt(root / "state.txt", state)
            np.savetxt(root / "gt.tum", truth)
            result = evaluate(root / "state.txt", root / "gt.tum")
            self.assertEqual(result["compared_poses"], 5)
            self.assertLess(result["position_rmse_m"], 1e-12)

    def test_invalid_gap_is_rejected(self):
        for gap in [0., -1., float("nan")]:
            with self.assertRaises(ValueError):
                evaluate(Path("unused"), Path("unused"), gap)


if __name__ == "__main__":
    unittest.main()
