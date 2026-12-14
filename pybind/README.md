# SLAMForge Python bindings

This package builds SLAMForge's native `pybind11` extension and exposes it as
`import slamforge`.

Building from source requires CMake, a C++20 compiler and the development
files of OpenCV, Eigen3, Ceres Solver and yaml-cpp (on Ubuntu:
`libopencv-dev libeigen3-dev libceres-dev libyaml-cpp-dev`).

```bash
pip install ./pybind
```

```python
import numpy as np
import slamforge

cfg = slamforge.SystemConfig.load_from_yaml("config/euroc.yaml")
with slamforge.System(cfg) as slam:  # ProcessingMode.OFFLINE by default
    for image, timestamp in frames:  # (H x W) gray or (H x W x 3) BGR uint8
        pose = slam.track_monocular(image, timestamp)  # 4x4 Tcw or None

slam.save_trajectory("trajectory.txt", "tum")  # loop-corrected camera-to-world poses
points = slam.map_points()                     # (N x 3) numpy array
for stage in slam.timing():                    # wall time per pipeline stage
    print(stage["name"], stage["count"], stage["mean_ms"])
```

The lower-level building blocks (`Tracker`, `LocalMapper`, `Map`,
`OrbExtractor`, ...) are exposed as well.
