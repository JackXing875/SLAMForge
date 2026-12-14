"""Regression tests for trajectory format handling and timestamp association."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))

from trajectory_io import (
    align_trajectory,
    associate_trajectories,
    compute_rpe,
    load_trajectory_full,
    save_trajectory,
)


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


if __name__ == "__main__":
    unittest.main()
