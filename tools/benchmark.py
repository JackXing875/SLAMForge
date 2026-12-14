#!/usr/bin/env python3
"""Run SLAMForge on public benchmark sequences and evaluate the trajectories.

Usage:
    python3 tools/benchmark.py tum fr1_xyz fr3_long_office_household
    python3 tools/benchmark.py euroc all --jobs 4
    python3 tools/benchmark.py kitti 00 05 07 --cli build/apps/slamforge_cli

Sequences are read from the data directory that download_datasets.py fills
(--data-dir, $SLAMFORGE_DATA or ./datasets).  Each run uses the configuration
shipped for its camera (see tools/dataset_registry.py) in reproducible offline
mode, and is evaluated against ground truth converted to camera poses:

  frames tracked   poses written / frames in the sequence
  ATE RMSE         after Sim(3) alignment of all tracked poses (meters)
  RPE RMSE         translation drift over 1 s, after the same alignment (meters)
  scale drift      max / min Sim(3) scale over six windows along the trajectory
  run time         wall time of the whole run, including image decoding

Results go to --out (default benchmark-results/<dataset>): per-sequence
trajectory, log and stats, plus results.json, results.csv and results.md.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import platform
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from dataset_registry import (
    DATASETS,
    LICENSES,
    REPO_ROOT,
    Sequence,
    canonical_name,
    default_data_dir,
    locate,
)
from trajectory_io import evaluate_trajectory

TIMEOUT_S = 4 * 3600


# ── Ground truth as camera poses in TUM format ─────────────────────────────────

def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _rot_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """Rotation matrix to (qx, qy, qz, qw)."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s)


def _write_tum(path: Path, rows: list[tuple[float, np.ndarray, np.ndarray]]) -> None:
    with path.open("w") as out:
        out.write("# timestamp tx ty tz qx qy qz qw (camera to world)\n")
        for stamp, position, rotation in rows:
            q = _rot_to_quat(rotation)
            out.write(f"{stamp:.9f} {position[0]:.9f} {position[1]:.9f} {position[2]:.9f} "
                      f"{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")


def _euroc_body_to_camera(sensor_yaml: Path) -> np.ndarray:
    """T_BS of cam0: the camera pose in the body (IMU) frame."""
    match = re.search(r"T_BS:.*?data:\s*\[([^\]]*)\]", sensor_yaml.read_text(), re.S)
    if not match:
        raise ValueError(f"no T_BS in {sensor_yaml}")
    return np.array([float(v) for v in match.group(1).replace("\n", " ").split(",")]).reshape(4, 4)


def prepare_groundtruth(seq: Sequence, out: Path) -> Path:
    """Write the ground truth as camera-to-world poses in TUM format (seconds)."""
    path = out / "groundtruth.tum"
    if seq.dataset == "tum":
        return seq.groundtruth  # already camera poses in TUM format
    rows = []
    if seq.dataset == "euroc":
        # The ground truth tracks the body (IMU) frame; move it to cam0.
        T_BS = _euroc_body_to_camera(seq.images.parent / "sensor.yaml")
        data = np.atleast_2d(np.loadtxt(seq.groundtruth, delimiter=",", comments="#"))
        for row in data:
            R_WB = _quat_to_rot(row[5], row[6], row[7], row[4])  # file stores qw first
            rows.append((row[0] * 1e-9, row[1:4] + R_WB @ T_BS[:3, 3], R_WB @ T_BS[:3, :3]))
    else:  # kitti: camera-0 poses, one per frame, timestamps in times.txt
        poses = np.loadtxt(seq.groundtruth).reshape(-1, 3, 4)
        stamps = np.loadtxt(seq.timestamps).reshape(-1)
        if len(poses) != len(stamps):
            raise ValueError(f"{seq.groundtruth}: {len(poses)} poses for {len(stamps)} frames")
        rows = [(float(t), pose[:, 3], pose[:, :3]) for t, pose in zip(stamps, poses)]
    _write_tum(path, rows)
    return path


# ── Running and evaluating ─────────────────────────────────────────────────────

def count_frames(seq: Sequence) -> int:
    return sum(1 for p in seq.images.iterdir() if p.suffix.lower() in (".png", ".jpg"))


def run_sequence(seq: Sequence, cli: Path, out: Path) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    row = {"dataset": seq.dataset, "sequence": seq.name, "config": seq.config.name,
           "status": "ok"}
    try:
        groundtruth = prepare_groundtruth(seq, out)
        row["frames"] = count_frames(seq)
        cmd = [str(cli), "run", "--config", str(seq.config), "--input", str(seq.images),
               "--timestamps", str(seq.timestamps), "--output", str(out / "trajectory.tum"),
               "--output-format", "tum", "--stats", str(out / "stats.json")]
        with (out / "log.txt").open("w") as log:
            result = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT,
                                    timeout=TIMEOUT_S, check=False)
        if result.returncode != 0:
            row["status"] = f"exit code {result.returncode}"
            return row
        stats = json.loads((out / "stats.json").read_text())
        row.update(poses=stats["poses"], keyframes=stats["keyframes"],
                   loops=stats["loops_closed"], time_s=stats["wall_time_s"],
                   fps=stats["frames"] / max(stats["wall_time_s"], 1e-9))
        row["tracked"] = stats["poses"] / row["frames"] if row["frames"] else 0.0
        try:
            metrics = evaluate_trajectory(str(out / "trajectory.tum"), str(groundtruth),
                                          num_frames=row["frames"])
        except ValueError as error:  # too few poses, or no motion to align
            row["status"] = f"not evaluated: {error}"
            return row
        row.update(matched=metrics["matched"], ate_m=metrics["ate"]["rmse"],
                   rpe_1s_m=metrics["rpe_1s"]["rmse"], scale_drift=metrics["scale_drift"],
                   gt_length_m=metrics["gt_path_length"])
    except subprocess.TimeoutExpired:
        row["status"] = "timeout"
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as error:
        row["status"] = f"error: {error}"
    return row


def _fmt(value, spec: str, suffix: str = "") -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return "—"
    return format(value, spec) + suffix


def markdown_table(rows: list[dict]) -> str:
    lines = ["| Sequence | Frames | Tracked | ATE RMSE (m) | RPE 1 s (m) | Scale drift | "
             "Keyframes | Run time (s) | Status |",
             "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for r in rows:
        lines.append(
            f"| {r['sequence']} | {_fmt(r.get('frames'), 'd')} | {_fmt(r.get('tracked'), '.1%')} | "
            f"{_fmt(r.get('ate_m'), '.3f')} | {_fmt(r.get('rpe_1s_m'), '.3f')} | "
            f"{_fmt(r.get('scale_drift'), '.2f', '×')} | {_fmt(r.get('keyframes'), 'd')} | "
            f"{_fmt(r.get('time_s'), '.1f')} | {r['status']} |")
    return "\n".join(lines) + "\n"


def environment(cli: Path) -> dict:
    def capture(cmd: list[str]) -> str:
        try:
            return subprocess.run(cmd, capture_output=True, text=True, check=False,
                                  cwd=REPO_ROOT).stdout.strip()
        except OSError:
            return ""
    cpu = platform.processor()
    cpuinfo = Path("/proc/cpuinfo")
    if cpuinfo.exists():
        match = re.search(r"model name\s*:\s*(.+)", cpuinfo.read_text())
        cpu = match.group(1).strip() if match else cpu
    return {
        "date": datetime.now(timezone.utc).strftime("%Y-%m-%d"),
        "commit": capture(["git", "describe", "--always", "--dirty"]),
        "slamforge": (capture([str(cli), "--version"]).splitlines() or [""])[0],
        "cpu": cpu,
        "os": platform.platform(),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("dataset", choices=list(DATASETS))
    parser.add_argument("sequences", nargs="*", default=["all"],
                        help="sequence names (default: all)")
    parser.add_argument("--data-dir", type=Path, default=default_data_dir())
    parser.add_argument("--cli", type=Path, default=REPO_ROOT / "build" / "apps" / "slamforge_cli",
                        help="slamforge_cli executable (default: build/apps/slamforge_cli)")
    parser.add_argument("--out", type=Path, help="results directory "
                        "(default: benchmark-results/<dataset>)")
    parser.add_argument("--jobs", type=int, default=1,
                        help="sequences to run in parallel (each run uses two threads)")
    args = parser.parse_args()

    if not args.cli.exists():
        parser.error(f"{args.cli} not found; build the CLI or pass --cli")
    names = DATASETS[args.dataset] if args.sequences == ["all"] else \
        [canonical_name(args.dataset, s) for s in args.sequences]
    sequences = [locate(args.dataset, n, args.data_dir) for n in names]
    available = [s for s in sequences if not s.missing()]
    for seq in sequences:
        if seq.missing():
            print(f"skipping {seq.dataset}/{seq.name}: missing {seq.missing()[0]}")
    if not available:
        print("No sequences to run.  Download them with tools/download_datasets.py "
              "(KITTI: see docs/benchmarks.md).")
        return 1

    out_root = args.out or Path("benchmark-results") / args.dataset
    out_root.mkdir(parents=True, exist_ok=True)
    print(f"Running {len(available)} {args.dataset} sequence(s), {args.jobs} at a time")

    def job(seq: Sequence) -> dict:
        row = run_sequence(seq, args.cli.resolve(), out_root / seq.name)
        print(f"  {seq.name}: {row['status']}"
              + (f", ATE {row['ate_m']:.3f} m, tracked {row['tracked']:.1%}"
                 if "ate_m" in row else ""), flush=True)
        return row

    with ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        rows = list(pool.map(job, available))

    report = {"environment": environment(args.cli), "license": LICENSES[args.dataset],
              "results": rows}
    (out_root / "results.json").write_text(json.dumps(report, indent=2) + "\n")
    fields = ["dataset", "sequence", "config", "frames", "poses", "matched", "tracked", "ate_m",
              "rpe_1s_m", "scale_drift", "gt_length_m", "keyframes", "loops", "time_s", "fps",
              "status"]
    with (out_root / "results.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    table = markdown_table(rows)
    (out_root / "results.md").write_text(table)
    print("\n" + table)
    print(f"Results written to {out_root}{os.sep}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
