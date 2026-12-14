# Benchmarks

SLAMForge measures its accuracy in two ways: an accuracy gate on a synthetic sequence, which CI
runs on every change, and benchmarks on public datasets. This page describes both, the
per-stage timing, and the current results. Changes that affect the numbers update this page
(see the [roadmap](../ROADMAP.md)).

## Synthetic room loop: the accuracy gate

`slamforge_render_room` (built with the tests) renders what a 640×480 camera sees as it walks
once around a 1.6 m-radius circle inside a textured box room, looking outward, with a slight
vertical bob: 180 frames at 30 Hz over a 10.1 m path, with exact ground truth. The end of the loop revisits
the start, so loop closing is exercised too. Its textures are generated with integer
arithmetic from `std::mt19937`, so every platform renders the same images: Ubuntu 22.04 (GCC 11,
OpenCV 4.5.4) and Ubuntu 24.04 (GCC 13, OpenCV 4.6) produce byte-identical frames.

The `accuracy_synthetic_loop` test renders the loop, runs the CLI on it twice in offline mode,
and fails when a check in [`tests/accuracy/thresholds.json`](../tests/accuracy/thresholds.json)
fails:

| Check                           | Ubuntu 24.04 | Ubuntu 22.04 | Threshold |
| ------------------------------- | ------------ | ------------ | --------- |
| Frames tracked                  | 179 / 180    | 179 / 180    | ≥ 97%     |
| ATE RMSE (Sim(3)-aligned)       | 1.110 m      | 1.107 m      | ≤ 1.3 m   |
| Scale drift (30-frame windows)  | 6.49×        | 7.60×        | ≤ 9×      |
| Loops closed                    | 1            | 1            | ≥ 1       |
| Two runs byte-identical         | yes          | yes          | required  |

Ubuntu 24.04 uses Ceres 2.2 and Ubuntu 22.04 uses Ceres 2.0. On Ubuntu 22.04, GCC 11 and
Clang 14 builds produce identical results; different library versions shift them slightly,
which the margins absorb.

The baseline is poor: an ATE of 69% of the loop radius. The thresholds encode the current state
with margins of 15–20%. **When a change improves the numbers, tighten the thresholds in the
same pull request**, so that the improvement cannot silently regress.

Run the gate locally (about 40 seconds in a Release build):

```bash
ctest --test-dir build -L accuracy --output-on-failure
# or directly, keeping the rendered sequence and both runs in /tmp/gate
python3 tests/accuracy/accuracy_gate.py --cli build/apps/slamforge_cli \
    --renderer build/tests/accuracy/slamforge_render_room --work-dir /tmp/gate
```

Quick test runs can skip it with `ctest -LE accuracy`. The renderer also produces other
variants: `slamforge_render_room <dir> 720 120` renders the same loop at four times the frame
rate. On that variant initialization takes 71 frames (a tenth of the loop), 649 of 720 frames
are tracked, and the ATE RMSE is 1.064 m.

## Public datasets

### Results

Measured in December 2026 with the code at the commit that last changed these tables: a Release
build of SLAMForge 3.2.0-beta.2 (GCC 13.3, OpenCV 4.6, Ceres 2.2) on an Intel Core i7-14650HX
under Ubuntu 24.04 on WSL 2, one sequence at a time.

**TUM RGB-D** (monocular: RGB images only)

| Sequence | Frames | Tracked | Path (m) | ATE RMSE (m) | RPE 1 s (m) | Scale drift | Keyframes | Run time (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| fr1_xyz | 798 | 98.9% | 7.9 | 0.022 | 0.031 | 1.10× | 70 | 41.2 |
| fr1_desk | 613 | 98.4% | 9.4 | 0.845 | 0.455 | 103× | 120 | 45.0 |
| fr2_desk | 2,965 | 98.3% | 18.5 | 1.368 | 0.205 | 8.87× | 463 | 287.6 |
| fr3_long_office_household | 2,585 | 97.2% | 21.8 | 0.094 | 0.037 | 1.21× | 344 | 267.3 |

Tracking holds on every sequence (97–99% of frames), but the monocular scale breaks on two of
the four, in two different ways. Both are roadmap phase 2 work.

- **fr1_xyz and fr3_long_office_household keep their scale** (drift of 1.1–1.2×): 2.2 cm ATE
  on small motions in front of a desk, and 9.4 cm on a 22 m loop around two desks without loop
  closing.
- **fr1_desk loses it through a tracking fallback.** On fast sweeps over four desks, every
  tracker but the last fallback fails on frames 208–212. That relative-motion fallback, with no
  velocity to go by, moves the camera a fixed 0.003 map units per frame, and the keyframes built
  from those poses shrink the map about 20×. A longer run of failures, frames 417–442, changes
  the scale again.
- **fr2_desk loses it during ordinary tracking.** The camera moves slowly. After 1,500 frames
  at a steady scale, the scale changes up to 10× within 150 frames (frames 1960–2160) while the
  motion model tracks every frame, no fallback runs, and keyframes arrive at the usual rate. The
  cause is not known yet.
- **Initialization** takes 51 frames (1.7 s) on fr2_desk and 73 (2.4 s) on
  fr3_long_office_household: all of their untracked frames.
- **Run time** is 10 to 19 frames per second, below the cameras' 30 Hz. Tracking takes half or
  more of it. On the long sequences, most of that goes to projecting the whole map every frame:
  `tracking.local_map` takes 45–49 ms per frame on fr2_desk and fr3_long_office_household
  (29,000–34,000 map points), against 10 ms on fr1_xyz (3,860). Waiting for local mapping at
  keyframes takes 27–41%.
- **Ground truth has gaps on fr2_desk**, the longest 12 s (frames 938–1297), so its ATE covers
  the 2,206 of 2,914 poses that have ground truth within 20 ms.

**EuRoC MAV** and **KITTI odometry**: not measured yet. The scripts below support both; the
results will be added here.

### Reproducing the results

```bash
# Download (resumable; EuRoC fetches only the requested sequences out of each archive)
python3 tools/download_datasets.py tum fr1_xyz fr1_desk fr2_desk fr3_long_office_household
python3 tools/download_datasets.py euroc MH_01_easy V1_01_easy
python3 tools/download_datasets.py --list           # every supported sequence

# Run and evaluate; results go to benchmark-results/<dataset>/
python3 tools/benchmark.py tum fr1_xyz fr1_desk
python3 tools/benchmark.py euroc all --jobs 4
```

Data goes to `./datasets` unless `--data-dir` or `$SLAMFORGE_DATA` says otherwise. KITTI
requires registration on the [KITTI odometry page](https://www.cvlibs.net/datasets/kitti/eval_odometry.php).
Download the grayscale images (`data_odometry_gray.zip`, 22 GB) and the ground-truth poses
(`data_odometry_poses.zip`), then:

```bash
unzip data_odometry_gray.zip -d datasets && unzip data_odometry_poses.zip -d datasets
mv datasets/dataset datasets/kitti   # sequences/00/image_0/ and poses/00.txt
python3 tools/benchmark.py kitti 00 05 07
```

`benchmark.py` writes each sequence's trajectory, log and `stats.json` (frame counts and
per-stage timing), plus `results.json`, `results.csv` and the Markdown table used above.

### Methodology

- **Runs.** Each sequence runs once in offline mode, which is deterministic: repeated runs
  produce identical trajectories, and only the run time varies.
- **Configurations.** The shipped configuration for each camera: `euroc.yaml`, `tum_fr1.yaml`,
  `tum_fr2.yaml`, `tum_fr3.yaml`, `kitti.yaml` (sequences 00–02), `kitti_03.yaml` and
  `kitti_04-12.yaml`. Loop closing is disabled on the public datasets until it is rewritten
  (roadmap phase 3), so these numbers measure the monocular core.
- **Input.** EuRoC: the left camera (`cam0`, 752×480, 20 Hz). TUM RGB-D: the color images
  (640×480, 30 Hz). KITTI: the left grayscale camera (`image_0`, 10 Hz). Lens distortion is
  modeled with each camera's published calibration.
- **Ground truth.** TUM provides camera poses. EuRoC tracks the body (IMU) frame, which is moved
  to `cam0` with the `T_BS` extrinsics from `cam0/sensor.yaml`. KITTI camera-0 poses are stamped
  with `times.txt`.
- **Association.** Each pose is paired with the nearest ground-truth sample within 20 ms, and
  each sample is used once, as in TUM's `associate.py`.
- **Frames tracked.** Poses written / images in the sequence. Frames before initialization
  completes and frames after tracking is lost have no pose.
- **Path.** The length of the ground-truth trajectory through the evaluated poses.
- **ATE RMSE.** The estimated positions are aligned to the ground truth with a similarity
  transform (Umeyama); ATE is the RMSE of the position errors, in meters.
- **RPE 1 s.** After the same alignment, the RMSE of the translation error of relative motions
  over pose pairs one second apart, in meters.
- **Scale drift.** The trajectory is cut into half-overlapping windows of one sixth of its poses
  (30 frames on the synthetic loop), and a Sim(3) scale is fitted to each. Scale drift is the
  ratio of the largest to the smallest scale: 1.0 means a consistent scale.
- **Run time.** Wall time from the first frame until `Shutdown()` returns, including image
  decoding and excluding output writing.

### Dataset licenses

The scripts download data for local evaluation; the repository does not redistribute it.
EuRoC MAV: in copyright, non-commercial use permitted. TUM RGB-D: CC BY 4.0. KITTI: CC BY-NC-SA
3.0.

## Per-stage timing

Every stage of the pipeline records its wall time. Read it with:

- `slamforge_cli run ... --timing`, which prints a table after the summary;
- `slamforge_cli run ... --stats run.json`, which writes the run summary and the timing as JSON;
- `System::Timing()` in C++, or `System.timing()` in Python.

The synthetic loop, on the machine above:

```
  Stage                         Calls   Total s   Mean ms    Max ms
  tracking.features               180      2.89     16.06     32.97
  tracking.initialize               2      0.16     79.97    159.92
  tracking.total                  180      4.46     24.79    179.07
  tracking.optical_flow            44      0.39      8.77     20.88
  tracking.local_map              178      0.61      3.43      7.65
  tracking.motion_model           134      0.29      2.17      3.46
  tracking.new_keyframe            44      0.00      0.10      0.27
  mapping.process_keyframe         46      0.02      0.51      1.13
  mapping.triangulation            46      6.90    150.00    188.14
  mapping.cull_points              46      0.03      0.75      1.89
  mapping.local_ba                 46      2.50     54.40     81.68
  mapping.total                    46      9.46    205.66    247.44
  loop.detect                      46      1.23     26.82    231.17
  loop.verify                       3      0.05     16.71     22.70
  loop.global_search                1      1.74   1740.61   1740.61
  loop.correct                      1      0.00      4.44      4.44
  system.wait_for_mapping          45      9.47    210.35    247.52
  system.finalize                   1      3.03   3029.73   3029.73
```

How to read it:

- `tracking.total` covers one `TrackMonocular()` call, except the time an offline System waits
  for local mapping at each new keyframe (`system.wait_for_mapping`). The tracking fallbacks
  (`motion_model`, `optical_flow`, `reference_keyframe`, `relocalization`, `relative_motion`)
  count how often each was tried. Here the 44 optical-flow calls are the frames right after each
  new keyframe: once local BA has moved the keyframe, offline mode drops the motion model's
  velocity, and the next frame reacquires its landmarks by optical flow.
- `mapping.*` stages run on the local-mapping thread, once per keyframe. `loop.detect` and
  `loop.verify` run per keyframe on the loop-closing thread (in offline mode, during
  `Shutdown()`); `loop.global_search` and `loop.correct` run once at the end.
- `system.finalize` is the whole `Shutdown()` call.

On the synthetic loop, the run spends half its time waiting for local mapping, and triangulation
takes 73% of local mapping, about 150 ms per keyframe. On longer sequences, tracking's
projection of the whole map dominates instead (see the TUM RGB-D notes above).
