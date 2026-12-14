"""Regression tests for trajectory format handling and timestamp association."""

import math
import tempfile
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))

from trajectory_io import (
    align_trajectory,
    associate_timestamps,
    associate_trajectories,
    compute_rpe,
    compute_rpe_seconds,
    compute_scale_drift,
    evaluate_trajectory,
    load_trajectory_full,
    save_trajectory,
)


def rotation_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class TrajectoryAssociationTest(unittest.TestCase):
    def test_timestamp_association_skips_unmatched_poses(self):
        estimated = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
        groundtruth = np.array([[10.0, 0.0, 0.0], [20.0, 0.0, 0.0]])

        est, gt = associate_trajectories(
            estimated,
            np.array([0.0, 1.0, 2.0]),
            groundtruth,
            np.array([0.01, 2.01]),
            max_time_difference=0.02,
        )

        np.testing.assert_array_equal(est, estimated[[0, 2]])
        np.testing.assert_array_equal(gt, groundtruth)

    def test_index_association_for_timestamp_free_format(self):
        estimated = np.arange(12, dtype=float).reshape(4, 3)
        groundtruth = np.arange(6, dtype=float).reshape(2, 3)

        est, gt = associate_trajectories(estimated, None, groundtruth, None)

        np.testing.assert_array_equal(est, estimated[:2])
        np.testing.assert_array_equal(gt, groundtruth)

    def test_alignment_rejects_stationary_trajectory(self):
        stationary = np.zeros((3, 3))
        groundtruth = np.eye(3)

        with self.assertRaises(ValueError):
            align_trajectory(stationary, groundtruth)

    def test_alignment_handles_rotation_scale_and_translation(self):
        estimated = np.array(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [2.0, 1.0, 0.0]]
        )
        rotation = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        groundtruth = (2.5 * rotation @ estimated.T).T + np.array([3.0, -1.0, 4.0])

        np.testing.assert_allclose(align_trajectory(estimated, groundtruth), groundtruth)

    def test_euroc_round_trip_uses_native_timestamp_and_quaternion_order(self):
        positions = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
        timestamps = np.array([1.4e9, 1.4e9 + 0.05])
        quaternions = np.array([[0.1, 0.2, 0.3, 0.9], [0.0, 0.0, 0.0, 1.0]])

        import tempfile

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "state_groundtruth_estimate0.csv"
            save_trajectory(str(path), positions, timestamps, quaternions, format="euroc")
            loaded_positions, loaded_timestamps, loaded_quaternions = load_trajectory_full(
                str(path), "euroc"
            )

        np.testing.assert_allclose(loaded_positions, positions)
        np.testing.assert_allclose(loaded_timestamps, timestamps)
        np.testing.assert_allclose(loaded_quaternions, quaternions)



class RelativePoseErrorTest(unittest.TestCase):
    def test_rpe_matches_per_pair_reference(self):
        rng = np.random.default_rng(42)
        est = rng.normal(size=(15, 3))[::2]
        gt = rng.normal(size=(15, 3))[::2]
        for delta in (0, 1, 3, len(est) - 1):
            with self.subTest(delta=delta):
                errors = np.array([
                    np.linalg.norm((est[i + delta] - est[i]) - (gt[i + delta] - gt[i]))
                    for i in range(len(est) - delta)
                ])
                expected = [
                    np.sqrt(np.mean(errors**2)), errors.mean(), np.median(errors),
                    errors.std(), errors.min(), errors.max(),
                ]
                stats = compute_rpe(est, gt, delta)
                np.testing.assert_allclose(
                    [stats[key] for key in ("rmse", "mean", "median", "std", "min", "max")],
                    expected,
                )

    def test_no_frame_pair_preserves_zero_stats(self):
        poses = np.zeros((2, 3))
        self.assertEqual(
            compute_rpe(poses, poses, delta=2),
            dict(rmse=0.0, mean=0.0, median=0.0, std=0.0, min=0.0, max=0.0),
        )



class MetricsTest(unittest.TestCase):
    def test_nearest_ground_truth_is_associated(self):
        est = np.array([1.000, 2.000, 3.000])
        gt = np.array([0.981, 0.991, 1.001, 1.999, 2.5, 3.019])
        est_idx, gt_idx = associate_timestamps(est, gt, 0.02)
        np.testing.assert_array_equal(est_idx, [0, 1, 2])
        np.testing.assert_array_equal(gt_idx, [2, 3, 5])

    def test_each_ground_truth_sample_is_used_once(self):
        est_idx, gt_idx = associate_timestamps(np.array([1.0, 1.01]), np.array([1.004]), 0.02)
        np.testing.assert_array_equal(est_idx, [0])
        np.testing.assert_array_equal(gt_idx, [0])

    def test_scale_drift(self):
        t = np.linspace(0, 2 * math.pi, 120)
        gt = np.column_stack([np.cos(t), np.sin(t), 0.1 * t])
        self.assertAlmostEqual(compute_scale_drift(0.5 * gt, gt, 20), 1.0, places=9)
        shrinking = gt * np.linspace(1.0, 0.25, len(gt))[:, None]
        self.assertGreater(compute_scale_drift(shrinking, gt, 20), 2.0)
        self.assertTrue(math.isnan(compute_scale_drift(gt[:10], gt[:10], 20)))

    def test_rpe_uses_a_fixed_time_interval(self):
        stamps = np.arange(0.0, 5.0, 0.1)
        gt = np.column_stack([stamps, np.zeros_like(stamps), np.zeros_like(stamps)])
        est = gt.copy()
        est[:, 1] = 0.05 * stamps  # drifts 5 cm per second sideways
        rpe = compute_rpe_seconds(est, gt, stamps, 1.0)
        self.assertAlmostEqual(rpe["rmse"], 0.05, places=9)
        self.assertGreater(rpe["pairs"], 30)

    def test_evaluate_trajectory_is_invariant_to_similarity(self):
        stamps = np.arange(0.0, 6.0, 0.05)
        gt = np.column_stack([np.cos(stamps), np.sin(stamps), 0.2 * stamps])
        R = rotation_z(0.7)
        est = 3.0 * (R @ gt.T).T + np.array([1.0, -2.0, 0.5])
        with tempfile.TemporaryDirectory() as tmp:
            est_path, gt_path = Path(tmp) / "est.tum", Path(tmp) / "gt.tum"
            save_trajectory(str(gt_path), gt, stamps)
            save_trajectory(str(est_path), est[::2], stamps[::2] + 0.004)
            result = evaluate_trajectory(str(est_path), str(gt_path), num_frames=len(stamps))
        self.assertLess(result["ate"]["rmse"], 1e-9)
        self.assertAlmostEqual(result["alignment_scale"], 1 / 3.0, places=9)
        self.assertAlmostEqual(result["tracked_ratio"], 0.5)
        self.assertAlmostEqual(result["scale_drift"], 1.0, places=6)

if __name__ == "__main__":
    unittest.main()
