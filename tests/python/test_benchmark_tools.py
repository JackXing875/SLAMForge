#!/usr/bin/env python3
"""Tests for the benchmark tools: dataset registry, ground-truth conversion and
archive extraction."""

import io
import math
import sys
import tarfile
import tempfile
import unittest
import zipfile
import zlib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))

from benchmark import _quat_to_rot, _rot_to_quat, prepare_groundtruth  # noqa: E402
from dataset_registry import canonical_name, locate  # noqa: E402
from download_datasets import (  # noqa: E402
    _ensure_absent,
    extract_tum,
    inflate_member,
    member_data_offset,
)
from trajectory_io import load_trajectory_full  # noqa: E402


def rotation_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class RegistryTest(unittest.TestCase):
    def test_short_names(self):
        self.assertEqual(canonical_name("euroc", "MH01"), "MH_01_easy")
        self.assertEqual(canonical_name("euroc", "v2_03"), "V2_03_difficult")
        self.assertEqual(canonical_name("tum", "fr1_xyz"), "freiburg1_xyz")
        self.assertEqual(canonical_name("tum", "rgbd_dataset_freiburg3_long_office_household"),
                         "freiburg3_long_office_household")
        self.assertEqual(canonical_name("kitti", "7"), "07")
        with self.assertRaises(ValueError):
            canonical_name("euroc", "MH06")

    def test_configs_exist_for_every_camera(self):
        for dataset, name in [("euroc", "V1_01_easy"), ("tum", "fr1_desk"), ("tum", "fr2_xyz"),
                              ("tum", "fr3_sitting_xyz"), ("kitti", "00"), ("kitti", "03"),
                              ("kitti", "10")]:
            config = locate(dataset, name, Path("data")).config
            self.assertTrue(config.exists(), config)
        self.assertEqual(locate("kitti", "03", Path("data")).config.name, "kitti_03.yaml")


class GroundTruthTest(unittest.TestCase):
    def test_quaternion_round_trip(self):
        for axis_angle in ([0.3, -0.2, 0.9], [math.pi - 1e-3, 0.0, 0.0], [0.0, 0.0, 0.0]):
            angle = np.linalg.norm(axis_angle)
            q = (np.array([0.0, 0.0, 0.0, 1.0]) if angle == 0 else
                 np.append(np.sin(angle / 2) * np.array(axis_angle) / angle, np.cos(angle / 2)))
            R = _quat_to_rot(*q)
            np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)
            np.testing.assert_allclose(_quat_to_rot(*_rot_to_quat(R)), R, atol=1e-12)

    def test_euroc_ground_truth_moves_to_the_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            seq = locate("euroc", "MH_01_easy", root)
            seq.images.mkdir(parents=True)
            seq.groundtruth.parent.mkdir(parents=True)
            # Camera 0.1 m along the body x axis, rotated 90 degrees about z.
            (seq.images.parent / "sensor.yaml").write_text(
                "sensor_type: camera\nT_BS:\n  cols: 4\n  rows: 4\n"
                "  data: [0.0, -1.0, 0.0, 0.1,\n         1.0, 0.0, 0.0, 0.0,\n"
                "         0.0, 0.0, 1.0, 0.0,\n         0.0, 0.0, 0.0, 1.0]\n")
            # Body at (1, 2, 3), yawed 90 degrees: qw first in the file.
            qw = qz = math.sqrt(0.5)
            seq.groundtruth.write_text(
                "#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],q_RS_w [],q_RS_x [],"
                "q_RS_y [],q_RS_z []\n"
                f"1403636579763555584,1.0,2.0,3.0,{qw},0.0,0.0,{qz}\n")
            out = root / "out"
            out.mkdir()
            positions, stamps, quats = load_trajectory_full(str(prepare_groundtruth(seq, out)))
            self.assertAlmostEqual(stamps[0], 1403636579.763555584, places=5)
            # The body x axis points along world y, so the lever arm adds (0, 0.1, 0).
            np.testing.assert_allclose(positions[0], [1.0, 2.1, 3.0], atol=1e-9)
            np.testing.assert_allclose(_quat_to_rot(*quats[0]), rotation_z(math.pi), atol=1e-9)

    def test_kitti_ground_truth_gets_timestamps(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            seq = locate("kitti", "04", root)
            seq.images.mkdir(parents=True)
            seq.groundtruth.parent.mkdir(parents=True)
            seq.timestamps.write_text("0.000000e+00\n1.000000e-01\n")
            seq.groundtruth.write_text("1 0 0 0 0 1 0 0 0 0 1 0\n1 0 0 0.5 0 1 0 0 0 0 1 1.5\n")
            out = root / "out"
            out.mkdir()
            positions, stamps, _ = load_trajectory_full(str(prepare_groundtruth(seq, out)))
            np.testing.assert_allclose(stamps, [0.0, 0.1])
            np.testing.assert_allclose(positions[1], [0.5, 0.0, 1.5])


class EurocArchiveTest(unittest.TestCase):
    def test_member_data_is_located_inflated_and_checked(self):
        payload = bytes(range(256)) * 400
        buffer = io.BytesIO()
        with zipfile.ZipFile(buffer, "w", zipfile.ZIP_DEFLATED) as archive:
            archive.writestr("machine_hall/readme.txt", "hello")
            archive.writestr("machine_hall/MH_01_easy/MH_01_easy.zip", payload)
        info = zipfile.ZipFile(buffer).getinfo("machine_hall/MH_01_easy/MH_01_easy.zip")
        offset = member_data_offset(buffer, info)
        raw = buffer.getvalue()[offset:offset + info.compress_size]
        with tempfile.TemporaryDirectory() as tmp:
            packed, inner = Path(tmp) / "packed", Path(tmp) / "inner.zip"
            packed.write_bytes(raw)
            inflate_member(packed, inner, info.compress_type, info.CRC, info.file_size)
            self.assertEqual(inner.read_bytes(), payload)
            with self.assertRaises(RuntimeError):
                inflate_member(packed, inner, info.compress_type, info.CRC ^ 1, info.file_size)
            # A stored member passes through unchanged.
            inflate_member(packed, inner, zipfile.ZIP_STORED, zlib.crc32(raw), len(raw))
            self.assertEqual(inner.read_bytes(), raw)



def make_tum_archive(directory: Path, name: str, files: tuple[str, ...]) -> Path:
    """A TUM-style archive holding ``files`` under rgbd_dataset_<name>/."""
    root = directory / "src" / f"rgbd_dataset_{name}"
    for relative in files:
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("# test\n")
    archive = directory / f"{name}.tgz"
    with tarfile.open(archive, "w:gz") as tar:
        tar.add(root, arcname=root.name)
    return archive


class TumExtractionTest(unittest.TestCase):
    def test_extracts_only_what_monocular_evaluation_needs(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = make_tum_archive(Path(tmp), "freiburg1_xyz", (
                "rgb/1.0.png", "depth/1.0.png", "rgb.txt", "depth.txt", "groundtruth.txt"))
            seq = locate("tum", "fr1_xyz", Path(tmp) / "data")
            extract_tum(archive, seq)
            self.assertEqual(seq.missing(), [])
            self.assertEqual(sorted(p.name for p in seq.root.iterdir()),
                             ["groundtruth.txt", "rgb", "rgb.txt"])
            # Nothing is left next to the sequence, such as the staging directory.
            self.assertEqual([p.name for p in seq.root.parent.iterdir()], [seq.root.name])

    def test_incomplete_archive_is_not_published(self):
        with tempfile.TemporaryDirectory() as tmp:
            archive = make_tum_archive(Path(tmp), "freiburg1_xyz", ("rgb/1.0.png", "rgb.txt"))
            seq = locate("tum", "fr1_xyz", Path(tmp) / "data")
            with self.assertRaisesRegex(RuntimeError, "groundtruth.txt"):
                extract_tum(archive, seq)
            self.assertFalse(seq.root.exists())

    def test_incomplete_sequence_directory_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            seq = locate("tum", "fr1_xyz", Path(tmp))
            (seq.root / "rgb").mkdir(parents=True)
            with self.assertRaisesRegex(RuntimeError, "incomplete"):
                _ensure_absent(seq)


if __name__ == "__main__":
    unittest.main()
