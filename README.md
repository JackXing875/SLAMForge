# SLAMForge

[![Build & Test](https://github.com/JackXing875/SLAMForge/actions/workflows/build.yml/badge.svg)](https://github.com/JackXing875/SLAMForge/actions/workflows/build.yml)
[![License: GPL v3](https://img.shields.io/badge/License-GPL--3.0--only-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-blue?logo=c%2B%2B)](https://isocpp.org/)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python)](pybind/README.md)

[中文版本 (Chinese Version)](README_ch.md)

**A lightweight, reproducible monocular SLAM toolkit: from a video to a camera trajectory and a
colored point cloud.**

SLAMForge is a compact feature-based monocular visual SLAM system written in C++20, modeled after
ORB-SLAM. One `System` class runs the whole pipeline (tracking, local mapping with Ceres bundle
adjustment, loop closing), and the same pipeline is available from C++, Python, a command-line
tool, a ROS 2 node and a desktop application. An optional offline stage fuses learned monocular
depth at the estimated poses into a dense colored point cloud.

> **Project status: beta.** SLAMForge works best on calibrated, well-textured footage with
> steady motion. On public benchmarks it keeps tracking, but the monocular scale still breaks
> on two of four TUM RGB-D sequences ([results](docs/benchmarks.md)), and loop closure is
> applied after the run rather than live. The [roadmap](ROADMAP.md) lists what is missing and
> the order in which it will be addressed.

## Why SLAMForge

- **Easy to build.** System packages only: OpenCV, Eigen, Ceres and yaml-cpp. No vocabulary file to
  download, no viewer framework, no custom forks.
- **Small and readable.** About 9,000 lines of modern C++ for the core library, organized by
  pipeline stage and covered by unit tests.
- **Reproducible.** In offline mode, repeated runs on the same input produce byte-identical
  trajectories and maps, which makes regressions visible and experiments repeatable.
- **Python as a first-class interface.** `pip install ./pybind`, then feed NumPy images and get
  NumPy poses and points back.
- **Video to colored point cloud.** Sparse landmarks for geometry, plus an optional dense stage
  (Depth Anything V2 Small through ONNX Runtime, calibrated against the SLAM landmarks), all
  running locally.

**Who it is for:** developers who need camera poses and point clouds from ordinary videos, and
students and researchers who want a SLAM pipeline they can read, run and modify.

**Not a goal (yet):** stereo, RGB-D or inertial input, metric scale, or competing with ORB-SLAM3
on benchmark accuracy. See the [roadmap](ROADMAP.md).

## Quick start

### Desktop beta — no development environment required

Download `SLAMForge Desktop 3.2.0-beta.2` from the
[GitHub Releases page](https://github.com/JackXing875/SLAMForge/releases/tag/v3.2.0-beta.2)
(Windows x64 ZIP or Linux x86_64 AppImage). Drop a video into the window, select a YAML file
calibrated for that camera, choose a results directory and start mapping. Processing is local; the
application shows the dense colored surface and the trajectory and exports `map.ply`,
`sparse_map.ply`, `trajectory.txt` and `run.log`. See [docs/desktop.md](docs/desktop.md).

> Monocular SLAM has no absolute scale and requires accurate camera intrinsics. Neither the
> desktop application nor the CLI infers calibration from arbitrary videos.

### Build from source (Ubuntu 22.04 / 24.04)

```bash
sudo apt-get install -y build-essential cmake \
    libopencv-dev libeigen3-dev libceres-dev libyaml-cpp-dev

cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"

./build/apps/slamforge_cli run --config config/euroc.yaml \
    --input /path/to/images --output trajectory.txt --map-output sparse_map.ply
```

### Docker

```bash
docker build -t slamforge -f docker/Dockerfile .
docker run --rm -v "$PWD/data:/data" slamforge run \
    --config /usr/local/share/slamforge/config/kitti.yaml \
    --input /data/images --output /data/trajectory.txt
```

### Python

```bash
pip install ./pybind
```

```python
import slamforge

cfg = slamforge.SystemConfig.load_from_yaml("config/euroc.yaml")
with slamforge.System(cfg) as slam:  # ProcessingMode.OFFLINE by default
    for image, timestamp in frames:  # (H x W) gray or (H x W x 3) BGR uint8 arrays
        pose = slam.track_monocular(image, timestamp)  # 4x4 world-to-camera, or None

slam.save_trajectory("trajectory.txt", "tum")  # loop-corrected camera-to-world poses
points = slam.map_points()                     # (N x 3) NumPy array
```

### C++

```cpp
#include <fstream>
#include <slamforge/slamforge.h>

auto config = slamforge::SystemConfig::LoadFromYAML("config/euroc.yaml");
slamforge::System slam(*config);  // ProcessingMode::kOffline
for (const auto& [image, timestamp] : frames) {
    if (std::optional<slamforge::SE3> Tcw = slam.TrackMonocular(image, timestamp)) {
        // *Tcw is this frame's world-to-camera pose
    }
}
slam.Shutdown();  // drains local mapping and applies loop corrections

std::ofstream out("trajectory.txt");
slamforge::io::WriteTrajectory(out, slam.Trajectory(), slamforge::io::TrajectoryFormat::kTum);
```

After `cmake --install build`, link against the library with
`find_package(SLAMForge REQUIRED)` and `target_link_libraries(app PRIVATE SLAMForge::slamforge_core)`.

## Command-line tool

```bash
# Image sequence; keep source timestamps for TUM/EuRoC-style data
slamforge_cli run --config config/euroc.yaml --input /data/mav0/cam0/data \
    --timestamps /data/mav0/cam0/data.csv --output trajectory.txt --output-format euroc

# Video, with sparse and dense maps (dense requires a build with ONNX Runtime)
slamforge_cli run --config my_camera.yaml --input video.mp4 \
    --map-output sparse_map.ply --dense-output map.ply
```

`--timing` prints the wall time of every pipeline stage, and `--stats run.json` writes the run
summary and timing as JSON.

Evaluation lives in Python scripts that work with any TUM, KITTI or EuRoC trajectory:

```bash
python3 tools/evaluate_ate.py trajectory.txt groundtruth.txt --plot   # Sim(3)-aligned ATE
python3 tools/evaluate_rpe.py trajectory.txt groundtruth.txt           # relative pose error
```

Public benchmarks are one command each to download and to run
([methodology and results](docs/benchmarks.md)):

```bash
python3 tools/download_datasets.py tum fr1_xyz fr1_desk     # also: euroc MH_01_easy ...
python3 tools/benchmark.py tum fr1_xyz fr1_desk             # ATE, RPE, scale drift, run time
```

## ROS 2 node

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cmake -B build -DSLAMFORGE_BUILD_ROS2=ON && cmake --build build
./build/apps/slamforge_ros_node --ros-args -p config_path:=config/euroc.yaml
```

The node subscribes to `image` (remap it with `-r image:=/camera/image_raw`) and publishes `~/pose`
(`PoseStamped`), `~/map_cloud` (`PointCloud2`), `~/keyframes` (`Marker`) and the `odom` →
`camera_link` transform. It runs the pipeline in online mode and writes the loop-corrected
trajectory to the `output_trajectory` path when it shuts down.

## How it works

```
images ──► Tracking ──────────► Local mapping ─────────► Loop closing ───► Dense stage
           ORB features          triangulation            candidate search   (optional, offline)
           two-view init         map point culling        Sim(3) + PnP       learned depth
           motion model / PnP    local BA (Ceres)         verification       scale calibration
           local map tracking                             trajectory-wide    multi-view filter
           keyframe decision                              correction         voxel fusion
```

Tracking runs on the caller's thread and local mapping on a worker thread. Loop closing runs on
a second worker in online mode, and once after the last frame in offline mode. Details are in
[docs/architecture.md](docs/architecture.md).

| Component     | Status | Notes                                                               |
| ------------- | ------ | ------------------------------------------------------------------- |
| Tracking      | ✅      | Two-view initialization, motion model, local map tracking            |
| Local mapping | ✅      | Triangulation with covisible keyframes, local BA with Ceres          |
| Loop closing  | 🧪      | Descriptor-based detection; correction applied after the run         |
| Dense mapping | 🧪      | Needs ONNX Runtime and the Depth Anything V2 Small model             |
| Interfaces    | ✅      | C++ `System`, Python, CLI, ROS 2 node, Qt desktop app                |
| Evaluation    | ✅      | Dataset download and benchmark scripts, CI accuracy gate, stage timing |
| Not yet       | —      | Bag-of-words place recognition, pose graph, map save/load, stereo/RGB-D/IMU |

## Reference results

Accuracy is measured on a synthetic loop, which CI checks on every change, and on public
datasets; [docs/benchmarks.md](docs/benchmarks.md) has the methodology and the full tables.
Offline mode, Sim(3)-aligned ATE, loop closing off on the public datasets:

| Sequence | Path | Frames tracked | ATE RMSE | Scale drift |
| --- | ---: | ---: | ---: | ---: |
| Synthetic room loop (CI gate) | 10.1 m | 99.4% | 1.110 m | 6.49× |
| TUM fr1_xyz | 7.9 m | 98.9% | 0.022 m | 1.10× |
| TUM fr1_desk | 9.4 m | 98.4% | 0.845 m | 103× |
| TUM fr2_desk | 18.5 m | 98.3% | 1.368 m | 8.87× |
| TUM fr3_long_office_household | 21.8 m | 97.2% | 0.094 m | 1.21× |

The release gate runs a calibrated, rectified 4,757-frame TUM MonoVO sequence twice; both runs
produce byte-identical trajectories and sparse maps.

| Poses | Lost after init | Keyframes | Rigid loops | Dense points | Partial-GT ATE RMSE |
| ----- | --------------- | --------- | ----------- | ------------ | ------------------- |
| 4,556 | 0               | 598       | 2           | 886,813      | 1.554 m             |

ATE uses global Sim(3) alignment over the 954 poses that have finite ground truth.

## Project layout

```
include/slamforge/     Public headers
  system.h             System: the pipeline entry point
  core/                Types, camera, frame, keyframe, map point, map, configuration
  features/            ORB extraction
  geometry/            SE(3)/Sim(3), PnP, triangulation
  tracking/            Tracker, two-view initializer, feature matching
  mapping/             Local mapper, dense mapper
  loop_closing/        Loop detection, verification, correction
  optimization/        Bundle adjustment (Ceres)
  io/                  Trajectory, map and video input/output
src/                   Implementation, mirroring include/
apps/                  CLI, ROS 2 node, Qt desktop application
pybind/                Python bindings and packaging
tests/                 Unit tests (GoogleTest), Python tests, accuracy gate, micro-benchmarks
tools/                 Dataset download, benchmark and trajectory evaluation scripts
config/                Camera and algorithm presets (KITTI, EuRoC, TUM)
docs/                  Architecture, quick start, tuning guide, desktop app
```

## Documentation

- [Quick start](docs/quick_start.md): from installation to an evaluated trajectory
- [Architecture](docs/architecture.md): pipeline, threads and data structures
- [Tuning guide](docs/tuning_guide.md): what each configuration parameter does
- [Desktop application](docs/desktop.md): building and using the Qt app
- [Roadmap](ROADMAP.md): positioning, current limitations and the plan to address them
- [API reference](https://JackXing875.github.io/SLAMForge/): Doxygen

## Contributing

Contributions are welcome. [CONTRIBUTING.md](CONTRIBUTING.md) covers the development setup, code
style and the checks every pull request must pass; [ROADMAP.md](ROADMAP.md) is the best place to
find work that matters.

## License

GNU General Public License v3.0 only. See [LICENSE](LICENSE).
