#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Evaluate saved OpenVINS IMU positions against IMU-frame TUM ground truth."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def load_states(path):
    """Read OpenVINS state rows: time, quaternion, position, velocity, biases."""
    values = np.loadtxt(path, ndmin=2)
    if len(values) < 3 or values.shape[1] < 17:
        raise ValueError("Expected at least three OpenVINS full-state rows with 17 or more columns")
    if not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) <= 0):
        raise ValueError("State rows must be finite with strictly increasing timestamps")
    return values[:, 0], values[:, 5:8]


def load_groundtruth(path):
    """Read TUM rows: time, position, quaternion; only position is evaluated."""
    values = np.loadtxt(path, ndmin=2)
    if len(values) < 2 or values.shape[1] != 8:
        raise ValueError("Expected TUM ground truth with eight columns and at least two poses")
    if not np.isfinite(values).all() or np.any(np.diff(values[:, 0]) <= 0):
        raise ValueError("Ground-truth rows must be finite with strictly increasing timestamps")
    return values[:, 0], values[:, 1:4]


def associate(times, positions, gt_times, gt_positions, max_gap):
    """Interpolate positions within ground-truth coverage without bridging long gaps."""
    covered = (times >= gt_times[0]) & (times <= gt_times[-1])
    selected_times, selected_positions = times[covered], positions[covered]
    upper = np.searchsorted(gt_times, selected_times, side="left")
    lower = np.maximum(upper - 1, 0)
    exact = gt_times[upper] == selected_times
    usable = exact | ((upper > 0) & (gt_times[upper] - gt_times[lower] <= max_gap))
    matched_times = selected_times[usable]
    if len(matched_times) < 3:
        raise ValueError("Fewer than three estimated poses have valid ground-truth coverage")
    truth = np.column_stack([
        np.interp(matched_times, gt_times, gt_positions[:, axis]) for axis in range(3)
    ])
    return matched_times, selected_positions[usable], truth, {
        "excluded_outside_gt": int(np.count_nonzero(~covered)),
        "excluded_gt_gaps": int(np.count_nonzero(~usable)),
    }


def rigid_errors(estimate, truth):
    """Fit a proper rigid alignment, retaining the estimate's metric scale."""
    centered_estimate = estimate - estimate.mean(axis=0)
    centered_truth = truth - truth.mean(axis=0)
    left, _, right = np.linalg.svd(centered_estimate.T @ centered_truth)
    rotation = left @ np.diag([1.0, 1.0, np.linalg.det(left @ right)]) @ right
    aligned = centered_estimate @ rotation + truth.mean(axis=0)
    return np.linalg.norm(aligned - truth, axis=1)


def evaluate(estimate_path, groundtruth_path, max_gap=0.05):
    if not np.isfinite(max_gap) or max_gap <= 0:
        raise ValueError("The maximum ground-truth interpolation gap must be positive and finite")
    times, positions = load_states(estimate_path)
    gt_times, gt_positions = load_groundtruth(groundtruth_path)
    matched_times, matched_positions, truth, excluded = associate(
        times, positions, gt_times, gt_positions, max_gap
    )
    errors = rigid_errors(matched_positions, truth)
    rmse = float(np.sqrt(np.mean(errors ** 2)))
    return {
        "estimate": str(estimate_path),
        "groundtruth": str(groundtruth_path),
        "alignment": "rigid SE(3), no scale fit",
        "compared_poses": len(matched_times),
        "first_compared_timestamp_s": float(matched_times[0]),
        "last_compared_timestamp_s": float(matched_times[-1]),
        "max_gt_interpolation_gap_s": float(max_gap),
        "position_rmse_m": rmse,
        "position_rmse_cm": 100.0 * rmse,
        "mean_position_error_m": float(errors.mean()),
        "maximum_position_error_m": float(errors.max()),
        "final_aligned_error_m": float(errors[-1]),
        **excluded,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--estimate", required=True, type=Path,
                        help="OpenVINS state_exposure.txt or another saved full-state trajectory")
    parser.add_argument("--groundtruth", required=True, type=Path,
                        help="groundtruth_imu.tum from the converter")
    parser.add_argument("--max-gt-gap", type=float, default=0.05,
                        help="maximum gap between interpolated GT poses in seconds (default: 0.05)")
    args = parser.parse_args()
    try:
        result = evaluate(args.estimate, args.groundtruth, args.max_gt_gap)
    except (OSError, ValueError, np.linalg.LinAlgError) as error:
        print(f"Evaluation failed: {error}", file=sys.stderr)
        return 2
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
