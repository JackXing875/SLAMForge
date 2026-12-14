# Changelog

All notable changes to SLAMForge will be documented in this file.

## [Unreleased]

Repositioned SLAMForge as a lightweight, reproducible monocular SLAM toolkit; see
[ROADMAP.md](ROADMAP.md). The SLAM output is byte-identical to 3.2.0-beta.2 on the regression
sequence, and offline runs are about 12% faster.

### Added

- `slamforge::System`, a single entry point that owns the tracker, local mapper and loop closing.
  `ProcessingMode::kOffline` gives reproducible batch runs; `ProcessingMode::kOnline` runs the
  workers concurrently.
- `slamforge::io::WriteTrajectory` and `ParseTrajectoryFormat` for TUM, KITTI and EuRoC files.
- Python `slamforge.System` with `track_monocular`, `trajectory`, `save_trajectory`, `save_map`,
  `map_points` and context-manager support. Images may be gray or BGR and non-contiguous.
- `ROADMAP.md` with the project's positioning, baseline measurements and phased plan.
- CI builds and tests the Python bindings and builds the ROS 2 node.
- An accuracy gate: `slamforge_render_room` renders a synthetic room loop with exact ground
  truth, and the `accuracy_synthetic_loop` test (ctest label `accuracy`) fails when frames
  tracked, ATE, scale drift or loop closure regress, or when two runs differ. CI runs it in
  every Release job.
- Per-stage timing: `System::Timing()`, Python `System.timing()`, and the CLI's `--timing`
  table and `--stats` JSON summary.
- `tools/download_datasets.py` downloads EuRoC MAV and TUM RGB-D sequences (resumable, parallel,
  and only the requested EuRoC sequence out of each multi-gigabyte archive).
- Configurations for TUM RGB-D (`tum_fr1.yaml`, `tum_fr2.yaml`, `tum_fr3.yaml`) and the
  remaining KITTI cameras (`kitti_03.yaml`, `kitti_04-12.yaml`).
- [docs/benchmarks.md](docs/benchmarks.md) with the methodology and the first public results.

### Changed

- **Breaking:** Ceres Solver and yaml-cpp are required dependencies.
- **Breaking:** `slamforge_cli` keeps only the `run` subcommand. Use `tools/evaluate_ate.py`,
  `tools/evaluate_rpe.py` and `tools/benchmark.py` instead of `eval` and `benchmark`.
- **Breaking:** the configuration keeps only the keys the pipeline reads.
  `loop_closing.min_match_ratio` replaces `fallback_min_match_ratio`, which is still accepted.
- **Breaking:** the Python and C++ APIs drop helpers nothing used, including
  `slamforge.load_config`; use `SystemConfig.load_from_yaml`. `Camera` is constructed from a
  `CameraConfig`.
- The CLI and the ROS 2 node are built on `System`. The ROS 2 node writes the loop-corrected
  trajectory when it shuts down.
- The ORB extractor creates its OpenCV detectors once instead of on every frame.
- **Breaking:** `tools/benchmark.py` takes a dataset and sequence names
  (`benchmark.py tum fr1_xyz`), finds the configuration and ground truth itself, and reports
  frames tracked, ATE, RPE over one second, scale drift and run time.
- Trajectory evaluation pairs each pose with its nearest ground-truth sample, as TUM's
  `associate.py` does, instead of the first sample within the time tolerance.
- The CLI's run summary includes the run time.
- CI also runs on pull requests into branches other than `main`, such as stacked pull requests.
- The Docker image is a multi-stage build on distribution packages.

### Removed

- Optional Sophus, g2o, FBOW and spdlog backends, which the pipeline never used at runtime,
  together with the unused pose-graph and global-BA classes.
- The legacy 1.x prototype and stale project files.

### Fixed

- The ROS 2 node failed at CMake configuration and did not compile on ROS 2 Humble.
- Python bindings ignored array strides and misread non-contiguous images.
- `OrbExtractor` could leave stale results in its outputs when it returned early.

## [3.2.0-beta.2] — 2026-07-17

### Changed

- Aligned the Windows desktop package with the validated Linux video-processing baseline by
  pinning OpenCV 4.6.0 and its historically compatible FFmpeg 4.4.3 runtime.
- Made video input prefer the FFmpeg backend on every desktop platform, with automatic backend
  fallback only when FFmpeg cannot open the source.
- Expanded CLI and run diagnostics to report the SLAMForge, OpenCV, Ceres, compiler, and active
  video-backend versions.

### Packaging

- Added Windows package smoke validation that rejects a release if it resolves an unexpected
  OpenCV runtime.
- Kept the SLAM algorithm unchanged from beta.1 so this release isolates platform and decoder
  differences during Windows-versus-Linux evaluation.

## [3.2.0-beta.1] — 2026-07-17

### Added

- Added offline dense reconstruction with the Apache-2.0 Depth Anything V2 Small model and ONNX
  Runtime, bundled in Windows and Linux desktop packages for fully local inference.
- Added robust per-keyframe depth scale/shift calibration from sparse SLAM landmarks, adjacent-view
  consistency filtering, deterministic voxel fusion, and colored ASCII PLY export.
- Added a dense colored desktop viewer and two-result workflow: `map.ply` for the fused surface and
  `sparse_map.ply` for geometric landmarks.
- Added dense reconstruction YAML tuning, CLI `--dense-output` / `--depth-model` options, and depth
  calibration regression coverage.

### Fixed

- Rejected weak extreme-scale loop candidates and changed verified PnP loop application to rigid
  endpoint correction, preventing sparse closures from expanding route interiors by 20–30x.
- Made equal-weight covisibility and local-BA residual ordering deterministic, preventing a
  long-video numerical branch that previously caused tracking loss and a discontinuous pose jump.

### Packaging

- Pinned and checksum-verifies ONNX Runtime 1.27.1 and the 99 MB Depth Anything V2 Small ONNX model
  in the release workflow; no Python installation or runtime download is required.

### Validation

- Two complete runs of the 4,757-frame rectified reference sequence produced byte-identical
  trajectories and sparse maps: 4,556 poses, no post-initialization lost frames, 598 keyframes,
  two rigid loop corrections, and an 886,813-point dense surface cloud.
- The partial 954-pose ground-truth interval measured 1.554 m Sim(3)-aligned ATE RMSE. This is a
  regression result for one calibrated sequence, not a general accuracy benchmark.

## [3.1.0-beta.2] — 2026-07-16

### Changed

- Reworked video tracking with robust PnP, optical-flow support, essential-matrix recovery, and
  safer pose synchronization after local optimization.
- Rebuilt landmark triangulation and local bundle adjustment to reject underconstrained or invalid
  residuals instead of allowing unstable solver steps to corrupt the map.
- Added deterministic batch finalization and multi-loop Sim(3) drift correction, including a
  geometric fallback that remains available without optional FBOW or g2o dependencies.
- Improved trajectory and sparse-map exports with stable ordering and outlier filtering.

### Fixed

- Prevented long videos from remaining permanently lost after temporary tracking degradation.
- Prevented non-finite Ceres steps and dense Cholesky failures caused by points crossing the camera
  plane or single-view landmarks entering bundle adjustment.
- Rejected false loop closures that could rotate the reconstructed map by approximately 180 degrees.

### Validation

- The 4,757-frame reference sequence now exports 4,554 poses, closes the complete route, and no
  longer emits the repeated linear-solver failures seen in beta.1.
- All build, unit, desktop, documentation, lint, and Docker CI workflows pass on the release source.

## [3.1.0-beta.1] — 2026-07-15

### Added

- First public SLAMForge Desktop beta for Windows x64 and Linux x86_64.
- Drag-and-drop video workflow with camera configuration and local result directory selection.
- Interactive sparse-map and camera-trajectory result viewer with relative-scale disclosure.
- Thread-safe ASCII PLY sparse-map export through the C++ API and `--map-output` CLI option.
- Cancellable isolated SLAM worker process, progress reporting, persistent run logs, and result
  export.
- Cross-platform release automation for a Windows portable ZIP and Linux AppImage.

### Known limitations

- Camera intrinsics must be supplied through a calibrated SLAMForge YAML file.
- Monocular results have an unknown absolute scale.
- This beta renders completed results; live per-frame 3D updates remain planned.
- Release packages do not currently enable the optional g2o/FBOW loop-closing backend.

## [3.0.0] — 2026-07-15

### Breaking changes

- Renamed the project and all public interfaces to **SLAMForge**: C++ headers,
  namespace, CMake package, CLI, ROS2 node, Python package, and build options.
- Relicensed the project under **GPL-3.0-only**.

### Release readiness

- Added relocatable installation resources, package-consumer smoke coverage,
  and CI checks for formatting, static analysis, and Docker delivery.

## [2.0.0] — 2026-07-14

### Added
- Complete ORB-SLAM3-inspired architecture with three-thread design
- **Tracking**: Two-view initialization, constant-velocity motion model, local map tracking, relocalization
- **Local Mapping**: Map point triangulation, Ceres-based local bundle adjustment, keyframe/point culling
- **Loop Closing**: FBOW-based visual vocabulary, loop detection with geometric verification, Sim(3) correction, g2o pose graph optimization, global BA
- ORB feature extractor with quadtree distribution
- SE(3) and Sim(3) Lie algebra utilities
- Comprehensive geometry tools: Epipolar geometry (essential/fundamental/homography), PnP, triangulation
- YAML-based configuration system with schema
- CLI application with `run`, `eval`, and `benchmark` subcommands
- ROS2 node for real-time SLAM
- Python bindings via pybind11
- Evaluation tools: ATE, RPE, trajectory plotting, batch benchmarking
- Docker support with one-command build
- VS Code devcontainer configuration
- Comprehensive Doxygen API documentation
- GoogleTest unit tests (12 test suites)
- Google Benchmark micro-benchmarks (ORB, PnP, triangulation)
- GitHub Actions CI (build + test + lint + docs + Docker)
- CPack and Conan packaging
- English and Chinese documentation

### Changed
- Complete rewrite from the 1,327-line prototype to industrial-grade system
- C++20 standard with modern CMake practices
- Modular architecture with clear subsystem boundaries

### Fixed
- N/A (this is the first release of the new architecture)

## [1.0.0] — 2025-03-01

### Added
- Initial prototype: basic monocular VO with KLT tracking
- Essential matrix estimation (MAGSAC)
- PnP pose estimation
- Triangulation with quality filters
- CSV trajectory output
- Basic matplotlib 3D viewer
