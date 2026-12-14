# SLAMForge Roadmap

This document states what SLAMForge is for, where it stands today, and the order in which its
gaps will be closed. It is updated as phases complete; every item that changes the algorithm
must report its effect on the benchmarks described below.

## Positioning

**SLAMForge is a lightweight, reproducible monocular SLAM toolkit: from a video to a camera
trajectory and a colored point cloud.**

Three commitments guide every decision:

1. **Approachable.** It builds from system packages, one `System` class drives the pipeline,
   the code is small enough to read, and Python is a first-class interface.
2. **Reproducible.** Offline runs are deterministic, so every change can be measured exactly
   and every regression is visible.
3. **Honest.** Accuracy is reported on public benchmarks, and limitations are documented
   rather than hidden.

**Users.** Developers who need camera poses and point clouds from ordinary videos (3D
reconstruction preprocessing, robotics prototypes, AR experiments), and students and researchers
who want a SLAM pipeline they can read, run and modify.

**Relation to other projects.** ORB-SLAM3 remains the accuracy reference for feature-based SLAM
and supports many sensor setups, but it is research code that is demanding to build and embed.
COLMAP produces very accurate offline reconstructions, but it is slow on long videos.
SLAMForge aims to be the easiest of these to build, script and modify, with reproducible runs
and a built-in dense output, while closing the accuracy gap step by step.

**Not goals for now.** Stereo, RGB-D or inertial input, learned front ends, and embedded real-time
targets. They are reconsidered once the monocular core meets the targets of phases 2 and 3.

## Where we are

### Baseline measurements

Measured with the CLI in offline mode on an Intel i7-14650HX (Ubuntu 24.04 on WSL 2). The
pipeline still produces outputs byte-identical to commit `b45d89d` (v3.2.0-beta.2 + 3) on the
regression sequence used during the cleanup. Methodology, commands and full tables are in
[docs/benchmarks.md](docs/benchmarks.md).

**Synthetic room loop** (the CI accuracy gate). A rendered textured room, 640×480 pixels, with
the camera on a 1.6 m radius circle and exact ground truth; 180 frames, rendered by
`tests/accuracy/render_room.cpp`.

| Metric                                  | Value                               |
| --------------------------------------- | ----------------------------------- |
| Frames tracked                          | 179 / 180                           |
| Keyframes / map points / loops closed   | 46 / 7,995 / 1                      |
| ATE RMSE (Sim(3)-aligned)               | 1.110 m (69% of the loop radius)    |
| RPE RMSE (1 s)                          | 1.227 m                             |
| Scale drift                             | 6.5×: the largest Sim(3) scale fitted to a 30-frame window is 6.5 times the smallest |
| Run time                                | 18.0 s (10 frames per second); half of it is spent waiting for local mapping at keyframes, where triangulation takes 150 ms per keyframe |

The same loop rendered at 4× the frame rate (720 frames, smaller motion between frames) needs
71 frames to initialize, tracks 649 of 720 frames and reaches an ATE RMSE of 1.064 m.

**TUM monoVO sequence 01** (release gate): 4,556 of 4,757 frames tracked, ATE RMSE 1.554 m against
the partial ground truth.

**TUM RGB-D** (monocular, loop closing off):

| Sequence | Path | Frames tracked | ATE RMSE | RPE 1 s | Scale drift |
| --- | ---: | ---: | ---: | ---: | ---: |
| fr1_xyz | 7.9 m | 98.9% | 0.022 m | 0.031 m | 1.10× |
| fr1_desk | 9.4 m | 98.4% | 0.845 m | 0.455 m | 103× |
| fr2_desk | 18.5 m | 98.3% | 1.368 m | 0.205 m | 8.87× |
| fr3_long_office_household | 21.8 m | 97.2% | 0.094 m | 0.037 m | 1.21× |

Tracking holds, but two of the four sequences lose the monocular scale: fr1_desk through the
relative-motion fallback and fr2_desk during ordinary tracking (see the weaknesses below).

**EuRoC MAV, KITTI**: not measured yet.

### Known weaknesses

Found while reviewing the code during the cleanup, and since then through the benchmarks:

| Area            | Weakness                                                                                   | Location |
| --------------- | ------------------------------------------------------------------------------------------ | -------- |
| Initialization  | A failed attempt replaces the reference frame, so slow motion struggles to accumulate parallax; the 720-frame synthetic variant takes 71 frames to initialize | `tracking/initializer.cpp`, `tracking/tracker.cpp` |
| Scale           | Absolute thresholds despite arbitrary monocular scale, such as a 0.01–200 depth range and a fixed 0.5° parallax in local mapping | `mapping/local_mapper.cpp` |
| Scale           | On TUM fr2_desk the scale changes up to 10× within 150 frames of ordinary tracking (frames 1960–2160), with no fallback involved | not yet known |
| Scale           | When every other tracker fails, the relative-motion fallback takes its translation length from the last velocity. Offline mode resets the velocity at every keyframe, so the fallback then moves the camera a fixed 0.003 map units per frame, whatever the map's scale, and the keyframes built from those poses rescale the map. On TUM fr1_desk, five such frames (208–212) shrink the map about 20× | `Tracker::TrackRelativeMotion` |
| Pose estimation | The PnP pose is averaged 50/50 with the constant-velocity prediction instead of being refined by a robust motion-only optimization | `Tracker::EstimatePose` |
| Local map       | Local map tracking projects every map point, so per-frame cost grows with the map: 10 ms per frame with 3,860 map points (TUM fr1_xyz), 49 ms with 29,341 (fr3_long_office_household) | `Tracker::TrackLocalMap` |
| Local BA        | Finding the fixed keyframes scans every keyframe in the map                                | `LocalMapper::LocalBundleAdjustment` |
| Triangulation   | No epipolar check before triangulating a match                                             | `LocalMapper::TriangulateWithKf` |
| Features        | Keypoints are not distributed spatially (no grid or quadtree per pyramid level)            | `features/orb_extractor.cpp` |
| Map maintenance | No keyframe culling; viewing direction and scale are not used to predict matches           | `mapping/`, `core/map_point.h` |
| Loop closing    | Exhaustive descriptor scoring with hand-tuned heuristics; correction by interpolation, applied only at shutdown; no pose graph | `loop_closing/` |
| Relocalization  | Searches only the five most recent keyframes                                               | `Tracker::Relocalization` |
| ROS 2           | Image subscription is fixed to best-effort QoS, which drops large color images in DDS      | `apps/slamforge_ros_node.cpp` |

## Plan

Each phase ends with a release and an updated results table.

### Phase 0: Foundation ✅

Completed with the cleanup that introduced this roadmap.

- Removed unused optional backends (g2o, FBOW, Sophus, spdlog) and dead code; Ceres and yaml-cpp
  are now required, so every build has the same behavior.
- Added the `System` class in C++ and Python, and moved trajectory writing into the library.
- Reduced the CLI to `run`; evaluation lives in `tools/`.
- Python bindings built and tested in CI; the ROS 2 node now configures and builds, and CI
  builds it.
- Rewrote the documentation to match the code.

### Phase 1: Make quality measurable (in progress)

- ✅ The synthetic sequence generator is in the repository, and a CI accuracy gate checks frames
  tracked, ATE, scale drift, loop closure and determinism in every Release job.
- ✅ Benchmark scripts for EuRoC (MH01–05, V101–V203), TUM RGB-D (fr1, fr2, fr3 monocular) and
  KITTI odometry (00–10): download (EuRoC and TUM; KITTI requires registration), run, and
  evaluate Sim(3)-aligned ATE, RPE, scale drift, frames tracked and run time.
- ✅ Per-stage timing in the CLI (`--timing`, `--stats`), `System::Timing()` and Python.
- Published results: TUM RGB-D has a first set in `docs/benchmarks.md`; EuRoC and KITTI remain.

*Exit criteria:* published numbers for all three datasets; CI fails when the synthetic gate
regresses (met).

### Phase 2: A robust monocular core

In order of expected impact:

- Initialization that keeps its reference frame until parallax and inlier support suffice,
  and that can reinitialize after early tracking loss.
- Motion-only bundle adjustment with a robust loss (Ceres) instead of the PnP/prediction average.
- Thresholds expressed relative to scene depth instead of absolute units.
- Tracking fallbacks that keep the map's scale: recover from failures against the local map
  instead of guessing the translation length of an essential-matrix motion.
- Find and fix the scale collapse during ordinary tracking on TUM fr2_desk.
- Covisibility-based local maps for tracking and local BA, so per-frame cost no longer grows
  with the map.
- Epipolar checks for triangulation; viewing direction and scale prediction in projection
  matching.
- Spatially distributed ORB keypoints.
- Keyframe culling.

*Exit criteria:* on the synthetic loop, ATE RMSE below 8 cm (5% of the radius) and scale drift
below 1.2×; the 720-frame variant initializes within 10 frames; scale drift below 1.5× on TUM
fr1_desk and fr2_desk; at least 95% of frames tracked on EuRoC MH01–MH03 and V101–V102.

### Phase 3: Place recognition, loop closing, relocalization

- Bag-of-words place recognition with a DBoW2-compatible vocabulary, replacing exhaustive
  descriptor scoring.
- Sim(3) pose-graph optimization over the essential graph with Ceres, followed by optional
  global bundle adjustment.
- Loop corrections applied while running in online mode, not only at shutdown.
- Relocalization against the whole map through the bag-of-words index.

*Exit criteria:* loops closed online on EuRoC and TUM fr3 long office; ATE within 2× of
published ORB-SLAM3 monocular results on EuRoC.

### Phase 4: Usability and interoperability

- Map save and load, and a localization-only mode.
- Real-time online mode: 30 frames per second at 640×480 on a laptop CPU, with a policy for
  dropping frames under load.
- Export of poses and sparse points to COLMAP and nerfstudio formats, so SLAMForge can feed
  Gaussian splatting and NeRF pipelines.
- Python wheels on PyPI, dataset readers, a visualization example and notebooks.
- ROS 2: an ament package with launch files, an RViz configuration and configurable QoS.
- Desktop: a calibration assistant and tracking-quality feedback.

### Phase 5: More sensors

After phases 2 and 3 meet their targets: stereo and RGB-D input with metric scale on the same
map and back end; visual-inertial odometry as a longer-term option.

## Continuous work

- **Releases.** Semantic versioning with a changelog entry per release. The next release is a
  major version because the CLI and the Python API changed.
- **API.** `System`, `SystemConfig`, `io::WriteTrajectory` and their Python equivalents are the
  supported interface; lower-level classes may still change between minor versions.
- **Documentation.** README claims stay in sync with measured numbers.
- **Community.** Issue and pull request templates, good-first-issue labels and a code of conduct.
