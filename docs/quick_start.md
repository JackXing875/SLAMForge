# SLAMForge Quick Start

From a clean machine to an evaluated trajectory. For a no-build option, use the
[desktop application](desktop.md).

## 1. Build

### Native (Ubuntu 22.04 / 24.04)

```bash
sudo apt-get install -y build-essential cmake \
    libopencv-dev libeigen3-dev libceres-dev libyaml-cpp-dev

git clone https://github.com/JackXing875/SLAMForge.git && cd SLAMForge
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
```

Useful options: `-DSLAMFORGE_BUILD_TESTS=ON` (unit tests), `-DSLAMFORGE_BUILD_PYBIND=ON` (Python
module, also needs `python3-dev`), `-DSLAMFORGE_BUILD_ROS2=ON` (ROS 2 node).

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
python3 -c "import slamforge; print(slamforge.__version__)"
```

## 2. Get data

SLAMForge needs a monocular image sequence (or a video) and the intrinsics of the camera that
recorded it.

| Dataset | Images | Preset |
| ------- | ------ | ------ |
| [EuRoC MAV](https://projects.asl.ethz.ch/datasets/euroc-mav/) | `mav0/cam0/data/`, timestamps in `mav0/cam0/data.csv` | `config/euroc.yaml` |
| [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset) | `rgb/`, timestamps in `rgb.txt` | `config/tum_fr1.yaml`, `tum_fr2.yaml`, `tum_fr3.yaml` |
| [KITTI odometry](https://www.cvlibs.net/datasets/kitti/eval_odometry.php) | `sequences/XX/image_0/`, timestamps in `times.txt` | `config/kitti.yaml` (00–02), `kitti_03.yaml`, `kitti_04-12.yaml` |
| [TUM monoVO](https://cvg.cit.tum.de/data/datasets/mono-dataset) | rectified images | `config/tum_mono_sequence01_rectified.yaml` |

`tools/download_datasets.py` fetches EuRoC and TUM RGB-D sequences into `./datasets`:

```bash
python3 tools/download_datasets.py euroc MH_01_easy
python3 tools/download_datasets.py tum fr1_xyz
```

For your own camera, copy `config/default.yaml` and replace the camera block with your
calibration (for example from OpenCV's `calibrateCamera` or Kalibr):

```yaml
camera:
  width: 1920
  height: 1080
  fx: 1000.0
  fy: 1000.0
  cx: 960.0
  cy: 540.0
  k1: 0.0   # radial-tangential distortion
  k2: 0.0
  p1: 0.0
  p2: 0.0
  k3: 0.0
```

A video can be passed directly with `--input video.mp4`; `--fps` sets the timestamps of image
directories that come without a timestamp file.

## 3. Run

```bash
./build/apps/slamforge_cli run --config config/euroc.yaml \
    --input /data/MH_01_easy/mav0/cam0/data \
    --timestamps /data/MH_01_easy/mav0/cam0/data.csv \
    --output trajectory.txt --map-output sparse_map.ply
```

The trajectory is written in the format named by `output_format` in the YAML file (TUM by
default); `--output-format tum|kitti|euroc` overrides it. `sparse_map.ply` opens in MeshLab,
CloudCompare or Open3D.

From Python:

```python
import cv2
import slamforge

cfg = slamforge.SystemConfig.load_from_yaml("config/euroc.yaml")
with slamforge.System(cfg) as slam:
    for timestamp, path in images:
        slam.track_monocular(cv2.imread(path), timestamp)
slam.save_trajectory("trajectory.txt", "tum")
slam.save_map("sparse_map.ply")
```

## 4. Evaluate

```bash
# Absolute trajectory error after Sim(3) alignment (monocular scale is arbitrary)
python3 tools/evaluate_ate.py trajectory.txt groundtruth.txt --format tum --plot

# Relative pose error
python3 tools/evaluate_rpe.py trajectory.txt groundtruth.txt --delta 1 --format tum

# Plot the trajectory against ground truth
python3 tools/plot_trajectory.py trajectory.txt --groundtruth groundtruth.txt
```

EuRoC ground truth (`mav0/state_groundtruth_estimate0/data.csv`) can be read with
`--groundtruth-format euroc`; it tracks the IMU rather than the camera, which
`tools/benchmark.py` accounts for.

For the downloaded datasets, `tools/benchmark.py` does all of this in one step and adds frames
tracked, scale drift and run time:

```bash
python3 tools/benchmark.py tum fr1_xyz --cli build/apps/slamforge_cli
```

Add `--timing` to the CLI to see where the time goes; [docs/benchmarks.md](benchmarks.md)
explains the table and the benchmark methodology.

## Next steps

- [Tuning guide](tuning_guide.md): adapt the parameters to your camera and scene
- [Architecture](architecture.md): how the pipeline works
- [Python bindings](../pybind/README.md)
