"""Smoke tests for the slamforge Python extension.

Run with the build tree's package directory on PYTHONPATH, which ctest sets:
    PYTHONPATH=build/python python3 tests/python/test_bindings.py
"""

import tempfile
import unittest
from pathlib import Path

import numpy as np

import slamforge


def make_scene(width=640, height=480):
    rng = np.random.default_rng(0x5A17)
    image = rng.integers(0, 256, size=(height, width), dtype=np.uint8)
    for y in range(40, height - 40, 80):
        for x in range(40, width - 40, 80):
            image[y : y + 22, x : x + 22] = (x + y) % 256
            image[y + 30 : y + 42, x + 30 : x + 42] = (2 * x + y) % 256
    return image


def shifted(image, pixels):
    """View of the scene after the camera moved sideways by `pixels`."""
    view = np.zeros_like(image)
    view[:, : image.shape[1] - pixels] = image[:, pixels:]
    return view


def make_config():
    config = slamforge.SystemConfig.default()
    camera = config.camera
    camera.width, camera.height = 640, 480
    camera.fx = camera.fy = 500.0
    camera.cx, camera.cy = 320.0, 240.0
    config.camera = camera
    config.orb.num_features = 1000
    config.tracking.min_features_for_tracking = 40
    config.tracking.min_parallax_deg = 0.5
    config.tracking.max_reprojection_error = 3.0
    return config


class BindingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scene = make_scene()
        cls.frames = [shifted(scene, s) for s in (0, 24, 28, 32, 36, 40)]
        cls.config = make_config()

    def test_version_and_camera(self):
        self.assertTrue(slamforge.__version__)
        camera = slamforge.Camera(self.config.camera)
        self.assertEqual((camera.width, camera.height), (640, 480))
        self.assertAlmostEqual(camera.fx, 500.0)

    def test_orb_extractor(self):
        extractor = slamforge.OrbExtractor(self.config.orb)
        count, keypoints, descriptors = extractor.extract(self.frames[0])
        self.assertGreater(count, 100)
        self.assertEqual(len(keypoints), count)
        self.assertEqual(descriptors.shape, (count, 32))

    def test_system_tracks_and_saves(self):
        with slamforge.System(self.config) as slam:
            poses = [slam.track_monocular(f, 0.1 * i) for i, f in enumerate(self.frames)]
        self.assertIsNone(poses[0])
        tracked = [p for p in poses if p is not None]
        self.assertGreaterEqual(len(tracked), 4)
        self.assertEqual(tracked[-1].shape, (4, 4))

        trajectory = slam.trajectory()
        self.assertEqual(len(trajectory), len(tracked))
        self.assertEqual(trajectory[-1].Tcw.shape, (4, 4))
        self.assertGreaterEqual(slam.num_keyframes, 2)
        self.assertEqual(slam.map_points().shape, (slam.num_map_points, 3))

        stages = {stage["name"]: stage for stage in slam.timing()}
        self.assertEqual(stages["tracking.total"]["count"], len(self.frames))
        self.assertGreaterEqual(stages["tracking.total"]["total_ms"],
                                stages["tracking.total"]["max_ms"])
        self.assertIn("mapping.local_ba", stages)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trajectory.txt"
            slam.save_trajectory(str(path), "tum")
            lines = path.read_text().splitlines()
            self.assertEqual(len(lines), len(trajectory))
            self.assertEqual(len(lines[0].split()), 8)
            with self.assertRaises(ValueError):
                slam.save_trajectory(str(path), "bogus")

        with self.assertRaises(RuntimeError):
            slam.track_monocular(self.frames[0], 10.0)

    def test_system_accepts_non_contiguous_and_rejects_bad_shapes(self):
        slam = slamforge.System(self.config)
        reversed_columns = self.frames[0][:, ::-1]
        self.assertFalse(reversed_columns.flags["C_CONTIGUOUS"])
        self.assertIsNone(slam.track_monocular(reversed_columns, 0.0))
        with self.assertRaises(ValueError):
            slam.track_monocular(np.zeros((4, 4, 2), dtype=np.uint8), 0.1)
        slam.shutdown()


if __name__ == "__main__":
    unittest.main()
