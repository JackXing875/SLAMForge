#!/usr/bin/env python3
"""Accuracy gate on the synthetic room loop.

Renders the loop with exact ground truth, runs slamforge_cli on it twice and
checks frames tracked, Sim(3)-aligned ATE, scale drift, loop closure and
run-to-run determinism against thresholds.json.  Exits with status 1 when a
check fails.

ctest runs it as accuracy_synthetic_loop.  To run it directly:

    python3 tests/accuracy/accuracy_gate.py --cli build/apps/slamforge_cli \\
        --renderer build/tests/accuracy/slamforge_render_room --work-dir /tmp/gate

The thresholds hold the current baseline plus a margin.  When a change
improves the numbers, tighten the thresholds in the same pull request so the
improvement cannot silently regress.
"""

from __future__ import annotations

import argparse
import filecmp
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "tools"))

from trajectory_io import evaluate_trajectory  # noqa: E402


def run_slam(cli: Path, config: Path, sequence: Path, out: Path) -> dict:
    out.mkdir(parents=True, exist_ok=True)
    cmd = [
        str(cli), "run",
        "--config", str(config),
        "--input", str(sequence / "images"),
        "--timestamps", str(sequence / "times.txt"),
        "--output", str(out / "trajectory.txt"),
        "--output-format", "tum",
        "--map-output", str(out / "map.ply"),
        "--stats", str(out / "stats.json"),
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    (out / "log.txt").write_text(result.stdout + result.stderr)
    if result.returncode != 0:
        print(result.stdout[-2000:] + result.stderr[-2000:], file=sys.stderr)
        raise RuntimeError(f"slamforge_cli failed with exit code {result.returncode}")
    return json.loads((out / "stats.json").read_text())


def is_rendered(groundtruth: Path, frames: int, renderer: Path) -> bool:
    """True when a complete render, newer than the renderer executable, exists."""
    if not groundtruth.exists() or groundtruth.stat().st_mtime < renderer.stat().st_mtime:
        return False
    poses = [line for line in groundtruth.read_text().splitlines()
             if line.strip() and not line.startswith("#")]
    return len(poses) == frames


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--cli", type=Path, required=True, help="slamforge_cli executable")
    parser.add_argument("--renderer", type=Path, required=True,
                        help="slamforge_render_room executable")
    parser.add_argument("--work-dir", type=Path, required=True,
                        help="directory for the rendered sequence and the runs")
    parser.add_argument("--thresholds", type=Path, default=HERE / "thresholds.json")
    parser.add_argument("--config", type=Path, default=HERE / "room.yaml")
    parser.add_argument("--report", type=Path, help="write the measured values as JSON")
    args = parser.parse_args()

    limits = json.loads(args.thresholds.read_text())
    frames = int(limits["frames"])
    sequence = args.work_dir / f"room_{frames}"
    groundtruth = sequence / "groundtruth.txt"
    # Render once per work directory, and again after the renderer is rebuilt or when an
    # earlier render was interrupted.
    if not is_rendered(groundtruth, frames, args.renderer):
        subprocess.run([str(args.renderer), str(sequence), str(frames)], check=True)

    stats = [run_slam(args.cli, args.config, sequence, args.work_dir / f"run{i}") for i in (1, 2)]
    run1, run2 = args.work_dir / "run1", args.work_dir / "run2"
    metrics = evaluate_trajectory(str(run1 / "trajectory.txt"), str(groundtruth),
                                  num_frames=frames, drift_window=int(limits["drift_window"]))
    deterministic = all(filecmp.cmp(run1 / name, run2 / name, shallow=False)
                        for name in ("trajectory.txt", "map.ply"))

    tracked = metrics["tracked_ratio"]
    ate = metrics["ate"]["rmse"]
    drift = metrics["scale_drift"]
    checks = [
        ("frames tracked", f"{metrics['poses']}/{frames}",
         f">= {limits['min_tracked_ratio']:.0%}", tracked >= limits["min_tracked_ratio"]),
        ("ATE RMSE", f"{ate:.3f} m", f"<= {limits['max_ate_rmse_m']:.3f} m",
         ate <= limits["max_ate_rmse_m"]),
        ("scale drift", f"{drift:.2f}x", f"<= {limits['max_scale_drift']:.2f}x",
         not math.isnan(drift) and drift <= limits["max_scale_drift"]),
        ("loops closed", str(stats[0]["loops_closed"]), f">= {limits['min_loops_closed']}",
         stats[0]["loops_closed"] >= limits["min_loops_closed"]),
        ("deterministic", "yes" if deterministic else "NO", "identical runs", deterministic),
    ]

    print(f"\nSynthetic room loop ({frames} frames, {metrics['gt_path_length']:.2f} m path)")
    print(f"  {'check':<16}{'measured':>14}{'threshold':>18}  result")
    for name, value, threshold, ok in checks:
        print(f"  {name:<16}{value:>14}{threshold:>18}  {'pass' if ok else 'FAIL'}")
    print(f"\n  RPE (1 s) RMSE    {metrics['rpe_1s']['rmse']:.3f} m")
    print(f"  keyframes         {stats[0]['keyframes']}")
    print(f"  map points        {stats[0]['map_points']}")
    print(f"  run time          {stats[0]['wall_time_s']:.1f} s, {stats[1]['wall_time_s']:.1f} s")

    if args.report:
        args.report.write_text(json.dumps({"metrics": metrics, "stats": stats[0],
                                           "deterministic": deterministic}, indent=2))
    failed = [name for name, _, _, ok in checks if not ok]
    if failed:
        print(f"\nAccuracy gate FAILED: {', '.join(failed)}")
        return 1
    print("\nAccuracy gate passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
