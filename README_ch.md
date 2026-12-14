# SLAMForge

[![Build & Test](https://github.com/JackXing875/SLAMForge/actions/workflows/build.yml/badge.svg)](https://github.com/JackXing875/SLAMForge/actions/workflows/build.yml)
[![License: GPL v3](https://img.shields.io/badge/License-GPL--3.0--only-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-blue?logo=c%2B%2B)](https://isocpp.org/)
[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python)](pybind/README.md)

[English Version](README.md)

**轻量、可复现的单目 SLAM 工具包：从一段视频得到相机轨迹和彩色点云。**

SLAMForge 是一个用 C++20 编写的紧凑型特征点单目视觉 SLAM 系统，架构参考 ORB-SLAM。
一个 `System` 类即可驱动完整流程（跟踪、基于 Ceres 光束法平差的局部建图、回环闭合），
同一套流程可以通过 C++、Python、命令行、ROS 2 节点和桌面应用调用。可选的离线稠密阶段
会在估计出的位姿上融合学习式单目深度，生成稠密彩色点云。

> **项目状态：Beta。** SLAMForge 在已标定、纹理丰富、运动平稳的视频上效果最好。公开数据集
> 评测显示，它能持续跟踪，但在 4 个 TUM RGB-D 序列中有 2 个单目尺度仍会崩坏
> （[评测结果](docs/benchmarks.md)）；回环校正目前在运行结束后才应用，而不是实时生效。
> [路线图](ROADMAP.md) 列出了现存的不足以及解决顺序。

## 为什么选择 SLAMForge

- **容易构建。** 只依赖系统包：OpenCV、Eigen、Ceres 和 yaml-cpp。不需要下载词袋文件，
  不依赖可视化框架，也没有魔改的第三方分支。
- **小而易读。** 核心库约 9000 行现代 C++，按流水线阶段组织，并有单元测试覆盖。
- **可复现。** 离线模式下，对同一输入重复运行会得到逐字节一致的轨迹和地图，回归问题一目了然，
  实验也能稳定复现。
- **Python 是一等接口。** `pip install ./pybind` 之后，输入 NumPy 图像，直接拿到 NumPy
  格式的位姿和点云。
- **从视频到彩色点云。** 稀疏路标点提供几何结构，可选的稠密阶段（通过 ONNX Runtime 运行
  Depth Anything V2 Small，并用 SLAM 路标点校准尺度）补全表面，全部在本地运行。

**适合谁：** 需要从普通视频中获得相机位姿和点云的开发者，以及希望拥有一套能读懂、能跑通、
能修改的 SLAM 流程的学生和研究者。

**暂不追求：** 双目、RGB-D 或惯性输入，绝对尺度，以及在基准精度上与 ORB-SLAM3 竞争。
详见[路线图](ROADMAP.md)。

## 快速开始

### 桌面 Beta——无需开发环境

从 [GitHub Releases](https://github.com/JackXing875/SLAMForge/releases/tag/v3.2.0-beta.2)
下载 `SLAMForge Desktop 3.2.0-beta.2`（Windows x64 ZIP 或 Linux x86_64 AppImage）。
将视频拖入窗口，选择与该相机匹配的标定 YAML，指定结果目录并开始建图。所有处理都在本地
完成；软件会显示稠密彩色表面和相机轨迹，并导出 `map.ply`、`sparse_map.ply`、
`trajectory.txt` 和 `run.log`。详见 [docs/desktop.md](docs/desktop.md)。

> 单目 SLAM 无法确定绝对尺度，并且依赖准确的相机内参。桌面应用和命令行都不会从任意视频中
> 自动推断标定参数。

### 从源码构建（Ubuntu 22.04 / 24.04）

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
with slamforge.System(cfg) as slam:  # 默认 ProcessingMode.OFFLINE
    for image, timestamp in frames:  # (H x W) 灰度或 (H x W x 3) BGR uint8 数组
        pose = slam.track_monocular(image, timestamp)  # 4x4 世界到相机变换，或 None

slam.save_trajectory("trajectory.txt", "tum")  # 经回环校正的相机到世界位姿
points = slam.map_points()                     # (N x 3) NumPy 数组
```

### C++

```cpp
#include <fstream>
#include <slamforge/slamforge.h>

auto config = slamforge::SystemConfig::LoadFromYAML("config/euroc.yaml");
slamforge::System slam(*config);  // ProcessingMode::kOffline
for (const auto& [image, timestamp] : frames) {
    if (std::optional<slamforge::SE3> Tcw = slam.TrackMonocular(image, timestamp)) {
        // *Tcw 是当前帧的世界到相机位姿
    }
}
slam.Shutdown();  // 等待局部建图完成并应用回环校正

std::ofstream out("trajectory.txt");
slamforge::io::WriteTrajectory(out, slam.Trajectory(), slamforge::io::TrajectoryFormat::kTum);
```

执行 `cmake --install build` 后，可通过 `find_package(SLAMForge REQUIRED)` 和
`target_link_libraries(app PRIVATE SLAMForge::slamforge_core)` 链接本库。

## 命令行工具

```bash
# 图像序列；TUM/EuRoC 风格数据可保留原始时间戳
slamforge_cli run --config config/euroc.yaml --input /data/mav0/cam0/data \
    --timestamps /data/mav0/cam0/data.csv --output trajectory.txt --output-format euroc

# 视频输入，同时输出稀疏和稠密地图（稠密地图需要启用 ONNX Runtime 构建）
slamforge_cli run --config my_camera.yaml --input video.mp4 \
    --map-output sparse_map.ply --dense-output map.ply
```

`--timing` 会打印每个流水线阶段的耗时，`--stats run.json` 会把运行摘要和耗时写成 JSON。

评估由 Python 脚本完成，适用于任何 TUM、KITTI 或 EuRoC 格式的轨迹：

```bash
python3 tools/evaluate_ate.py trajectory.txt groundtruth.txt --plot   # Sim(3) 对齐后的 ATE
python3 tools/evaluate_rpe.py trajectory.txt groundtruth.txt           # 相对位姿误差
```

公开数据集的下载和评测各只需一条命令（[方法与结果](docs/benchmarks.md)）：

```bash
python3 tools/download_datasets.py tum fr1_xyz fr1_desk     # 也支持 euroc MH_01_easy 等
python3 tools/benchmark.py tum fr1_xyz fr1_desk             # ATE、RPE、尺度漂移、运行时间
```

## ROS 2 节点

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cmake -B build -DSLAMFORGE_BUILD_ROS2=ON && cmake --build build
./build/apps/slamforge_ros_node --ros-args -p config_path:=config/euroc.yaml
```

节点订阅 `image` 话题（可用 `-r image:=/camera/image_raw` 重映射），发布 `~/pose`
（`PoseStamped`）、`~/map_cloud`（`PointCloud2`）、`~/keyframes`（`Marker`）以及
`odom` → `camera_link` 变换。节点以在线模式运行，并在退出时把经回环校正的轨迹写到
`output_trajectory` 参数指定的路径。

## 工作原理

```
图像 ──► 跟踪 ────────────► 局部建图 ────────────► 回环闭合 ─────────► 稠密阶段
         ORB 特征             三角化                 候选检索             （可选，离线）
         双视图初始化         地图点剔除             Sim(3) + PnP         学习式深度
         运动模型 / PnP       局部 BA（Ceres）       几何验证             尺度校准
         局部地图跟踪                                全轨迹校正           多视图过滤
         关键帧决策                                                       体素融合
```

跟踪运行在调用者线程上，局部建图运行在工作线程上。回环闭合在在线模式下运行于第二个工作线程，
在离线模式下于最后一帧之后运行一次。详见 [docs/architecture.md](docs/architecture.md)。

| 模块       | 状态 | 说明                                                   |
| ---------- | ---- | ------------------------------------------------------ |
| 跟踪       | ✅    | 双视图初始化、运动模型、局部地图跟踪                    |
| 局部建图   | ✅    | 基于共视关键帧的三角化、Ceres 局部 BA                   |
| 回环闭合   | 🧪    | 基于描述子的检测；校正在运行结束后应用                  |
| 稠密建图   | 🧪    | 需要 ONNX Runtime 与 Depth Anything V2 Small 模型       |
| 接口       | ✅    | C++ `System`、Python、命令行、ROS 2 节点、Qt 桌面应用   |
| 评估       | ✅    | 数据集下载与基准测试脚本、CI 精度门禁、分阶段计时       |
| 尚未支持   | —    | 词袋位置识别、位姿图优化、地图保存/加载、双目/RGB-D/IMU |

## 参考结果

精度在两类数据上衡量：一是合成回环序列，CI 对每次改动都会检查；二是公开数据集。方法和完整
表格见 [docs/benchmarks.md](docs/benchmarks.md)。以下均为离线模式、Sim(3) 对齐后的 ATE，
公开数据集上关闭回环：

| 序列 | 路径长度 | 跟踪帧比例 | ATE RMSE | 尺度漂移 |
| --- | ---: | ---: | ---: | ---: |
| 合成房间回环（CI 门禁） | 10.1 m | 99.4% | 1.110 m | 6.49× |
| TUM fr1_xyz | 7.9 m | 98.9% | 0.022 m | 1.10× |
| TUM fr1_desk | 9.4 m | 98.4% | 0.845 m | 103× |
| TUM fr2_desk | 18.5 m | 98.3% | 1.368 m | 8.87× |
| TUM fr3_long_office_household | 21.8 m | 97.2% | 0.094 m | 1.21× |

发布门禁会对一段已标定、已矫正的 4757 帧 TUM MonoVO 序列运行两次；两次输出的轨迹和稀疏
地图逐字节一致。

| 位姿数 | 初始化后丢失 | 关键帧 | 刚性回环 | 稠密点数 | 部分真值 ATE RMSE |
| ------ | ------------ | ------ | -------- | -------- | ----------------- |
| 4556   | 0            | 598    | 2        | 886813   | 1.554 m           |

ATE 是在 954 个具有有限真值的位姿上进行全局 Sim(3) 对齐后的结果。

## 项目结构

```
include/slamforge/     公共头文件
  system.h             System：流水线入口
  core/                基础类型、相机、帧、关键帧、地图点、地图、配置
  features/            ORB 特征提取
  geometry/            SE(3)/Sim(3)、PnP、三角化
  tracking/            跟踪器、双视图初始化、特征匹配
  mapping/             局部建图、稠密建图
  loop_closing/        回环检测、验证、校正
  optimization/        光束法平差（Ceres）
  io/                  轨迹、地图与视频的输入输出
src/                   实现文件，目录结构与 include/ 对应
apps/                  命令行、ROS 2 节点、Qt 桌面应用
pybind/                Python 绑定与打包
tests/                 单元测试（GoogleTest）、Python 测试、精度门禁、微基准测试
tools/                 数据集下载、基准测试与轨迹评估脚本
config/                相机与算法预设（KITTI、EuRoC、TUM）
docs/                  架构、快速开始、调参指南、桌面应用
```

## 文档

- [快速开始](docs/quick_start.md)：从安装到评估一条轨迹
- [架构说明](docs/architecture.md)：流水线、线程与数据结构
- [调参指南](docs/tuning_guide.md)：每个配置参数的作用
- [桌面应用](docs/desktop.md)：构建和使用 Qt 应用
- [路线图](ROADMAP.md)：项目定位、当前局限与改进计划
- [API 参考](https://JackXing875.github.io/SLAMForge/)：Doxygen

## 参与贡献

欢迎贡献。[CONTRIBUTING.md](CONTRIBUTING.md) 介绍了开发环境、代码风格以及每个 Pull Request
必须通过的检查；想找有价值的工作，可以从 [ROADMAP.md](ROADMAP.md) 开始。

## 许可证

GNU General Public License v3.0 only，详见 [LICENSE](LICENSE)。
