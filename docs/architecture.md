# SLAMForge Architecture

SLAMForge is a feature-based monocular SLAM system in the style of ORB-SLAM, followed by an
optional offline dense reconstruction stage. This document describes how the pipeline is put
together today; [ROADMAP.md](../ROADMAP.md) describes where it is going.

## Pipeline

```
                     System::TrackMonocular(image, timestamp)
                                   │
┌──────────────────────────────────▼───────────────────────────────────┐
│ TRACKING (caller's thread)                                           │
│   ORB extraction → two-view initialization (first frames only)       │
│   → motion model / optical flow / reference keyframe / relocalization│
│   → local map tracking → keyframe decision                           │
└──────────────────────────────────┬───────────────────────────────────┘
                                   │ new keyframe
┌──────────────────────────────────▼───────────────────────────────────┐
│ LOCAL MAPPING (worker thread)                                        │
│   covisibility update → triangulation with covisible keyframes       │
│   → map point culling → local bundle adjustment (Ceres)              │
└──────────────────────────────────┬───────────────────────────────────┘
                                   │ keyframe
┌──────────────────────────────────▼───────────────────────────────────┐
│ LOOP CLOSING (worker thread online; one pass at shutdown offline)    │
│   candidate search → geometric verification (F, Sim(3), PnP)         │
│   → correction distributed along the trajectory                      │
└──────────────────────────────────┬───────────────────────────────────┘
                                   │ final poses + sparse landmarks
┌──────────────────────────────────▼───────────────────────────────────┐
│ DENSE RECONSTRUCTION (optional, offline, after SLAM)                 │
│   learned depth → per-keyframe scale calibration                     │
│   → multi-view consistency → colored voxel fusion                    │
└──────────────────────────────────────────────────────────────────────┘
```

## The System class

`slamforge::System` (`include/slamforge/system.h`) owns the camera model, the tracker, the local
mapper and, when `loop_closing.enabled` is set, the loop-closing worker. Every front end (CLI,
Python, ROS 2 node, desktop app via the CLI) drives the pipeline through it:

```cpp
slamforge::System slam(config, slamforge::ProcessingMode::kOffline);
slam.TrackMonocular(image, timestamp);  // once per frame
slam.Shutdown();                        // drain workers, apply loop corrections
auto trajectory = slam.Trajectory();    // loop-corrected poses of every tracked frame
```

`ProcessingMode` decides how the workers are scheduled:

| Mode       | Local mapping                                    | Loop closing                       |
| ---------- | ------------------------------------------------ | ---------------------------------- |
| `kOffline` | Tracking waits for it at every new keyframe      | Runs once on the final map         |
| `kOnline`  | Runs concurrently with tracking                  | Runs concurrently with tracking    |

Offline mode also makes OpenCV single-threaded and seeds its random number generator. Together
with the keyframe synchronization this makes runs reproducible: the same input yields
byte-identical trajectories and maps. The CLI and the Python examples use offline mode; the
ROS 2 node uses online mode.

In both modes loop corrections are applied by `Shutdown()`, after tracking and mapping have
stopped, so that no worker moves coordinates underneath the live motion model. `Trajectory()`
applies each correction to every buffered pose, not only to the keyframes that remain in the map.

## Tracking

`tracking::Tracker::Track()` runs on the caller's thread and is a small state machine:

- **Initialization.** `MonocularInitializer` estimates a homography and a fundamental matrix
  between a reference frame and the current frame in parallel, scores both by inlier support,
  recovers the relative pose from the better model, triangulates an initial map and creates the
  first two keyframes.
- **Frame-to-frame tracking.** In order, until one succeeds: projection of the last frame's map
  points with a constant-velocity motion model, pyramidal optical flow, descriptor matching
  against the reference keyframe, relocalization against the most recent keyframes, and a
  relative-motion fallback. The map-based strategies estimate the pose with PnP RANSAC and
  nonlinear refinement; the fallback recovers it from an essential matrix between consecutive
  frames.
- **Local map tracking.** Map points are projected into the current frame to add 3D-2D matches
  and refine the pose.
- **Keyframe decision.** A new keyframe is inserted when tracking weakens or enough frames have
  passed (`tracking.min_frames_between_kf`, `tracking.max_frames_between_kf`). It is handed to
  local mapping and, when enabled, to loop closing.

## Local mapping

`mapping::LocalMapper` processes one keyframe at a time on its own thread:

1. **Covisibility update**: connect the keyframe to keyframes that observe the same map points.
2. **Triangulation**: match against the best covisible keyframes and triangulate new points,
   checking parallax, positive depth and reprojection error.
3. **Map point culling**: remove recently created points that are rarely re-observed.
4. **Local bundle adjustment**: optimize the keyframe, its covisible neighborhood
   (`mapping.sliding_window_size`) and their points with Ceres and a Huber loss.

## Loop closing

`loop_closing::LoopClosing` consumes keyframes on its own queue:

- **Detection** (`LoopDetector`): scores the current keyframe against older, non-covisible
  keyframes by the fraction of matching ORB descriptors (`loop_closing.min_match_ratio`), at
  least `loop_closing.min_frame_separation` frames apart, and requires
  `loop_closing.min_consecutive_loops` consistent detections.
- **Verification** (`LoopVerifier`): fundamental-matrix RANSAC on the matches, Sim(3) RANSAC on
  the corresponding map points, and PnP refinement of the loop pose.
- **Correction** (`LoopCorrector`): the closure is distributed along the trajectory. The old
  region stays fixed, the current region receives the full Sim(3) correction, and keyframes in
  between receive a smoothly interpolated fraction of it.

There is no bag-of-words index and no pose-graph optimization yet; both are on the roadmap.

## Dense reconstruction

`mapping::DenseMapper` runs after SLAM has finished, only when the build has ONNX Runtime
(`SLAMFORGE_ENABLE_DENSE`) and a dense output was requested:

1. **Keyframe selection**: sample up to `dense_mapping.max_keyframes` keyframes along the route.
2. **Depth inference**: run Depth Anything V2 Small on each selected keyframe.
3. **Calibration**: fit an inverse-depth or direct-depth model to the SLAM landmarks visible in
   that keyframe and reject keyframes whose fit is poor.
4. **Consistency**: discard depths that disagree with adjacent calibrated views.
5. **Fusion**: accumulate position, color and confidence into voxels and export a colored PLY.

## Map and data structures

- **`Map`** owns all keyframes and map points.
- **`KeyFrame`** stores a world-to-camera pose `Tcw`, undistorted keypoints, ORB descriptors,
  the map point observed by each keypoint, weighted covisibility edges and a spanning-tree
  parent.
- **`MapPoint`** stores a world position, a representative descriptor and the keyframes that
  observe it.

Identifiers (`FrameId`, `MapPointId`) come from process-wide counters, so several `System`
instances can coexist in one process.

## Concurrency

The map uses two locks:

- a `std::shared_mutex` that protects the keyframe and map-point collections, taken internally
  by `Map` accessors;
- a recursive graph lock (`Map::AcquireGraphLock()`) that tracking, local mapping and loop
  closing hold around operations that read or modify poses, observations and graph edges as one
  transaction.

Keyframe fields are guarded by a mutex shared by all keyframes, and each map point guards its
position with its own mutex. Workers take the graph lock first; the collection lock and the
object mutexes are taken inside it.

## Source layout

| Directory                       | Contents                                             |
| ------------------------------- | ---------------------------------------------------- |
| `include/slamforge/system.h`    | `System`, the pipeline entry point                   |
| `core/`                         | Types, camera, frame, keyframe, map point, map, YAML configuration |
| `features/`                     | ORB extraction                                       |
| `geometry/`                     | SE(3)/Sim(3) helpers, PnP, triangulation, Sim(3) RANSAC |
| `tracking/`                     | Tracker, two-view initializer, feature matching      |
| `mapping/`                      | Local mapper, dense mapper                           |
| `loop_closing/`                 | Detection, verification, correction, worker          |
| `optimization/`                 | Bundle adjustment with Ceres                         |
| `io/`                           | Trajectory writer, PLY map export, video input       |

## Dependencies

| Library                         | Role                                         | Required |
| ------------------------------- | -------------------------------------------- | -------- |
| OpenCV 4                        | Image I/O, ORB, optical flow, PnP, RANSAC     | Yes      |
| Eigen 3.3+                      | Linear algebra, SE(3)/Sim(3)                 | Yes      |
| Ceres Solver                    | Local bundle adjustment                      | Yes      |
| yaml-cpp                        | Configuration files                          | Yes      |
| CLI11                           | Command-line parsing (fetched by CMake)      | CLI only |
| pybind11                        | Python bindings (fetched by CMake)           | Python only |
| ONNX Runtime + Depth Anything V2 Small | Dense depth inference                 | Dense stage only |
| Qt 6                            | Desktop application                          | Desktop only |
| ROS 2                           | ROS node                                     | ROS only |
