"""Public benchmark datasets: sequence lists, layouts and configurations.

Shared by download_datasets.py and benchmark.py.  A sequence is described by
where its images, image timestamps and ground truth live once downloaded, so
the benchmark can run SLAMForge on it and evaluate the result.

Layout under the data directory (``--data-dir``, ``$SLAMFORGE_DATA`` or
``./datasets``)::

    euroc/MH_01_easy/mav0/cam0/data/*.png              EuRoC MAV (ASL format)
    tum/rgbd_dataset_freiburg1_xyz/rgb/*.png           TUM RGB-D
    kitti/sequences/00/image_0/*.png, kitti/poses/00.txt   KITTI odometry
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
CONFIG_DIR = REPO_ROOT / "config"

EUROC_SEQUENCES = [
    "MH_01_easy", "MH_02_easy", "MH_03_medium", "MH_04_difficult", "MH_05_difficult",
    "V1_01_easy", "V1_02_medium", "V1_03_difficult",
    "V2_01_easy", "V2_02_medium", "V2_03_difficult",
]

# Sequences commonly used to evaluate monocular SLAM on TUM RGB-D.
TUM_SEQUENCES = [
    "freiburg1_xyz", "freiburg1_desk", "freiburg1_desk2", "freiburg1_room",
    "freiburg2_xyz", "freiburg2_desk",
    "freiburg3_long_office_household", "freiburg3_sitting_xyz",
    "freiburg3_structure_texture_far", "freiburg3_nostructure_texture_near_withloop",
]

# KITTI odometry sequences with public ground truth.
KITTI_SEQUENCES = [f"{i:02d}" for i in range(11)]

DATASETS = {"euroc": EUROC_SEQUENCES, "tum": TUM_SEQUENCES, "kitti": KITTI_SEQUENCES}

# Where the archives come from.  EuRoC is resolved through its permanent
# handle (DOI 10.3929/ethz-b-000690084) because the repository serves each
# environment as one large zip that contains a zip per sequence.
EUROC_HANDLE = "20.500.11850/690084"
EUROC_API = "https://www.research-collection.ethz.ch/server/api"
EUROC_ARCHIVES = {"MH": "machine_hall", "V1": "vicon_room1", "V2": "vicon_room2"}
TUM_URL = "https://cvg.cit.tum.de/rgbd/dataset/freiburg{camera}/rgbd_dataset_{name}.tgz"

LICENSES = {
    "euroc": "EuRoC MAV: in copyright, non-commercial use permitted",
    "tum": "TUM RGB-D: CC BY 4.0",
    "kitti": "KITTI: CC BY-NC-SA 3.0",
}


def default_data_dir() -> Path:
    return Path(os.environ.get("SLAMFORGE_DATA", "datasets"))


@dataclass(frozen=True)
class Sequence:
    """A downloaded sequence, ready to run and evaluate."""

    dataset: str
    name: str
    root: Path
    images: Path
    timestamps: Path
    groundtruth: Path
    config: Path

    def missing(self) -> list[Path]:
        return [p for p in (self.images, self.timestamps, self.groundtruth) if not p.exists()]


def canonical_name(dataset: str, name: str) -> str:
    """Accept short spellings: 'MH01', 'fr1_xyz', '0'."""
    if dataset == "euroc":
        compact = name.replace("_", "").lower()
        for seq in EUROC_SEQUENCES:
            if compact in (seq.replace("_", "").lower(), seq[:5].replace("_", "").lower()):
                return seq
    elif dataset == "tum":
        name = name.removeprefix("rgbd_dataset_")
        if name.startswith("fr") and not name.startswith("freiburg"):
            name = "freiburg" + name[2:]
        if name in TUM_SEQUENCES or name.startswith("freiburg"):
            return name
    elif dataset == "kitti":
        if name.isdigit():
            return f"{int(name):02d}"
    else:
        raise ValueError(f"unknown dataset '{dataset}' (choose from {', '.join(DATASETS)})")
    raise ValueError(f"unknown {dataset} sequence '{name}'")


def tum_camera(name: str) -> int:
    return int(name[len("freiburg")])


def kitti_config(name: str) -> Path:
    index = int(name)
    if index <= 2:
        return CONFIG_DIR / "kitti.yaml"
    if index == 3:
        return CONFIG_DIR / "kitti_03.yaml"
    return CONFIG_DIR / "kitti_04-12.yaml"


def locate(dataset: str, name: str, data_dir: Path) -> Sequence:
    name = canonical_name(dataset, name)
    if dataset == "euroc":
        root = data_dir / "euroc" / name
        cam = root / "mav0" / "cam0"
        return Sequence(dataset, name, root, cam / "data", cam / "data.csv",
                        root / "mav0" / "state_groundtruth_estimate0" / "data.csv",
                        CONFIG_DIR / "euroc.yaml")
    if dataset == "tum":
        root = data_dir / "tum" / f"rgbd_dataset_{name}"
        return Sequence(dataset, name, root, root / "rgb", root / "rgb.txt",
                        root / "groundtruth.txt", CONFIG_DIR / f"tum_fr{tum_camera(name)}.yaml")
    root = data_dir / "kitti"
    seq = root / "sequences" / name
    return Sequence(dataset, name, root, seq / "image_0", seq / "times.txt",
                    root / "poses" / f"{name}.txt", kitti_config(name))
