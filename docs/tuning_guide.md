# SLAMForge Tuning Guide

Every parameter lives in the YAML configuration file; `config/default.yaml` lists all of them
with their defaults. Start from the preset closest to your data, change one thing at a time,
and measure the effect with `tools/evaluate_ate.py`. Offline runs are reproducible, so any
difference between two runs comes from your change.

## Before tuning

Most failures come from the input, not from the parameters:

- **Calibration.** Intrinsics and distortion must belong to the camera that recorded the data.
  A preset for a different camera will not work.
- **Motion.** Monocular initialization needs translation, not only rotation. Start recordings
  with a slow sideways movement.
- **Texture and blur.** Plain walls, motion blur, strong exposure changes and repetitive patterns
  starve the feature tracker.

## Camera

```yaml
camera:
  width: 752        # must match the images
  height: 480
  fx: 458.654       # focal lengths and principal point in pixels
  fy: 457.296
  cx: 367.215
  cy: 248.375
  k1: -0.28340811   # radial-tangential (OpenCV) distortion
  k2: 0.07395907
  p1: 0.00019359
  p2: 1.76187114e-05
  k3: 0.0
```

## ORB features

```yaml
orb:
  num_features: 1200
  scale_factor: 1.2
  num_levels: 8
  ini_threshold: 20   # keypoints closer than this (px) to the border are dropped
  min_threshold: 7    # FAST corner threshold
  patch_size: 31
```

- **`num_features`**: 1000–2000 is typical. More features make tracking more robust and every
  stage slower. Increase it for high-resolution images or low texture.
- **`scale_factor` / `num_levels`**: 1.2 and 8 cover about 3.6× of scale change. Fewer levels are
  faster but tolerate less change in distance to the scene.
- **`min_threshold`**: lower values find corners in weak texture but also more noise.
- **`ini_threshold`**: raise it if the image border is dark or vignetted (common with
  undistorted wide-angle images).

## Tracking

```yaml
tracking:
  min_features_for_tracking: 50
  max_frames_between_kf: 40
  min_frames_between_kf: 5
  max_reprojection_error: 4.0
  min_parallax_deg: 1.0
```

- **`min_features_for_tracking`**: minimum features and matches for initialization; motion-model
  tracking requires a fraction of it. Lower it for small or low-texture images.
- **`max_reprojection_error`** (pixels): search radius when projecting map points into a new
  frame and RANSAC threshold during initialization. Increase it for fast motion or imprecise
  calibration.
- **`min_parallax_deg`**: parallax required to accept the initial two-view reconstruction. Lower
  values initialize sooner with a less accurate initial map.
- **`min_frames_between_kf` / `max_frames_between_kf`**: bounds on keyframe spacing. A new
  keyframe is also created when the number of tracked points drops below 75% of the reference
  keyframe's. Reduce the maximum for fast camera motion.

## Local mapping

```yaml
mapping:
  sliding_window_size: 20
  min_observations: 3
  max_reprojection_error: 4.0
```

- **`sliding_window_size`**: number of covisible keyframes optimized by local bundle adjustment.
  Larger windows are more accurate and slower.
- **`min_observations`**: keyframes that must observe a new map point before it stops being a
  culling candidate. Lower values keep more, noisier points.
- **`max_reprojection_error`** (pixels): triangulation reprojection threshold and the Huber loss
  scale of bundle adjustment.

## Loop closing

```yaml
loop_closing:
  enabled: false
  min_match_ratio: 0.03
  min_frame_separation: 500
  min_consecutive_loops: 3
```

- **`enabled`**: off by default. Turn it on for sequences that revisit places.
- **`min_match_ratio`**: fraction of ORB descriptors that must match a past keyframe for it to
  become a candidate. Raise it if wrong loops are accepted.
- **`min_frame_separation`**: minimum distance, in frames, between the current frame and a loop
  candidate. Set it below the number of frames between two visits of the same place.
- **`min_consecutive_loops`**: number of consistent detections required before verification.

Corrections are applied when the run finishes. In the CLI and Python offline mode this happens
automatically; online users must call `Shutdown()` before reading `Trajectory()`.

## Dense reconstruction

Only used when a dense output is requested and the build includes ONNX Runtime.

```yaml
dense_mapping:
  max_keyframes: 96             # keyframes sent to depth inference
  output_width: 320             # width of calibrated depth maps
  pixel_stride: 2               # pixel sampling interval for fusion
  min_sparse_samples: 20        # sparse landmarks needed to calibrate a keyframe
  max_calibration_error: 0.35   # median relative depth residual allowed after calibration
  consistency_tolerance: 0.22   # relative depth disagreement allowed between views
  voxel_size_ratio: 0.012       # voxel size relative to the median scene depth
  max_output_points: 750000     # upper bound on exported points
```

More keyframes and a larger `output_width` produce denser surfaces and take longer. If many
keyframes are rejected, the sparse map is too thin: improve tracking first, or lower
`min_sparse_samples`.

## Output

```yaml
output_format: "tum"   # tum | kitti | euroc
```

## Profiling

```bash
cmake -B build -DSLAMFORGE_BUILD_BENCHMARKS=ON && cmake --build build
./build/tests/bench/bench_orb
./build/tests/bench/bench_pnp
./build/tests/bench/bench_triangulation
```
