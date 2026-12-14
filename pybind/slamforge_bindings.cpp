// =============================================================================
// SLAMForge Python bindings — single-file pybind11 module
// =============================================================================
//
// Exposes the SLAM pipeline (System) and its building blocks: configuration,
// camera, tracker, map, map points, keyframes, frames, and SE(3) utilities.
//
// Maps Eigen types  <-> numpy arrays (via pybind11/eigen.h)
// Maps STL containers <-> Python lists / dicts / optionals (via pybind11/stl.h)
//
// SE(3) = Eigen::Transform<double, 3, Eigen::Isometry> (Isometry3d).
// Exchanged with Python as 4x4 numpy arrays (Eigen::Matrix4d).

#include <opencv2/core/mat.hpp>
#include <opencv2/features2d.hpp>

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <cstring>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "slamforge/slamforge.h"

namespace py = pybind11;

// ═════════════════════════════════════════════════════════════════════════════
// Internal helpers
// ═════════════════════════════════════════════════════════════════════════════

/// C-contiguous uint8 image array; pybind11 copies non-contiguous input.
using ImageArray = py::array_t<uint8_t, py::array::c_style | py::array::forcecast>;

/// Wrap an (H x W) or (H x W x 3) uint8 array as a cv::Mat without copying.
/// The numpy array must remain alive while the cv::Mat is in use.
static cv::Mat ArrayToMat(const ImageArray& arr, bool allow_color) {
    const auto info = arr.request();
    const bool gray = info.ndim == 2;
    const bool color = allow_color && info.ndim == 3 && info.shape[2] == 3;
    if (!gray && !color) {
        throw std::invalid_argument(allow_color
                                        ? "Image must be an (H x W) or (H x W x 3) uint8 array"
                                        : "Image must be an (H x W) uint8 array");
    }
    return cv::Mat(static_cast<int>(info.shape[0]), static_cast<int>(info.shape[1]),
                   gray ? CV_8UC1 : CV_8UC3, info.ptr);
}

/// Convert a CV_8UC1 cv::Mat to an owning numpy array.
///
/// Descriptor accessors often return a temporary cv::Mat header; borrowing
/// its storage would leave Python with a dangling buffer once that header is
/// destroyed.  Copying the small ORB descriptor matrix keeps the Python API
/// memory-safe and also handles non-contiguous OpenCV rows.
static py::object MatToNumpy(const cv::Mat& m) {
    if (m.empty())
        return py::none();
    if (m.type() != CV_8UC1 || m.dims != 2) {
        throw std::runtime_error("Expected a 2-D CV_8UC1 matrix");
    }

    py::array_t<uint8_t> result({m.rows, m.cols});
    auto* output = result.mutable_data();
    for (int row = 0; row < m.rows; ++row) {
        std::memcpy(output + static_cast<size_t>(row) * static_cast<size_t>(m.cols),
                    m.ptr<uint8_t>(row), static_cast<size_t>(m.cols));
    }
    return result;
}

/// Convert an SE3 to a 4x4 Eigen matrix (numpy-compatible).
static Eigen::Matrix4d Se3ToMat(const slamforge::SE3& T) {
    return T.matrix();
}

/// Construct an SE3 from a 4x4 Eigen matrix (numpy-compatible).
static slamforge::SE3 MatToSe3(const Eigen::Matrix4d& m) {
    slamforge::SE3 T;
    T.matrix() = m;
    return T;
}

// ═════════════════════════════════════════════════════════════════════════════
// Module definition
// ═════════════════════════════════════════════════════════════════════════════

PYBIND11_MODULE(_slamforge, m) {
    m.doc() = "SLAMForge — Monocular Visual SLAM and Dense Reconstruction";

    // ── Version ────────────────────────────────────────────────────────────
    m.attr("__version__") = slamforge::kVersionString;

    // =========================================================================
    // TrackingState enum
    // =========================================================================

    py::enum_<slamforge::tracking::TrackingState>(m, "TrackingState")
        .value("NOT_INITIALIZED", slamforge::tracking::TrackingState::NOT_INITIALIZED)
        .value("INITIALIZING", slamforge::tracking::TrackingState::INITIALIZING)
        .value("OK", slamforge::tracking::TrackingState::OK)
        .value("LOST", slamforge::tracking::TrackingState::LOST)
        .export_values();

    // =========================================================================
    // ID types
    // =========================================================================

    py::class_<slamforge::FrameId>(m, "FrameId")
        .def(py::init<>())
        .def(py::init<uint64_t>(), py::arg("id"))
        .def_readwrite("id", &slamforge::FrameId::id)
        .def("__eq__",
             [](const slamforge::FrameId& a, const slamforge::FrameId& b) { return a == b; })
        .def("__ne__",
             [](const slamforge::FrameId& a, const slamforge::FrameId& b) { return a != b; })
        .def("__lt__",
             [](const slamforge::FrameId& a, const slamforge::FrameId& b) { return a < b; })
        .def("__hash__", [](const slamforge::FrameId& f) { return std::hash<uint64_t>{}(f.id); })
        .def("__repr__",
             [](const slamforge::FrameId& f) { return "FrameId(" + std::to_string(f.id) + ")"; });

    py::class_<slamforge::MapPointId>(m, "MapPointId")
        .def(py::init<>())
        .def(py::init<uint64_t>(), py::arg("id"))
        .def_readwrite("id", &slamforge::MapPointId::id)
        .def("__eq__",
             [](const slamforge::MapPointId& a, const slamforge::MapPointId& b) { return a == b; })
        .def("__ne__",
             [](const slamforge::MapPointId& a, const slamforge::MapPointId& b) { return a != b; })
        .def("__lt__",
             [](const slamforge::MapPointId& a, const slamforge::MapPointId& b) { return a < b; })
        .def("__hash__",
             [](const slamforge::MapPointId& mp) { return std::hash<uint64_t>{}(mp.id); })
        .def("__repr__", [](const slamforge::MapPointId& mp) {
            return "MapPointId(" + std::to_string(mp.id) + ")";
        });

    // =========================================================================
    // Configuration structs
    // =========================================================================

    py::class_<slamforge::CameraConfig>(m, "CameraConfig")
        .def(py::init<>())
        .def_readwrite("width", &slamforge::CameraConfig::width)
        .def_readwrite("height", &slamforge::CameraConfig::height)
        .def_readwrite("fx", &slamforge::CameraConfig::fx)
        .def_readwrite("fy", &slamforge::CameraConfig::fy)
        .def_readwrite("cx", &slamforge::CameraConfig::cx)
        .def_readwrite("cy", &slamforge::CameraConfig::cy)
        .def_readwrite("k1", &slamforge::CameraConfig::k1)
        .def_readwrite("k2", &slamforge::CameraConfig::k2)
        .def_readwrite("p1", &slamforge::CameraConfig::p1)
        .def_readwrite("p2", &slamforge::CameraConfig::p2)
        .def_readwrite("k3", &slamforge::CameraConfig::k3)
        .def("__repr__", [](const slamforge::CameraConfig& c) {
            return "<CameraConfig " + std::to_string(c.width) + "x" + std::to_string(c.height) +
                   " fx=" + std::to_string(c.fx) + ">";
        });

    py::class_<slamforge::OrbConfig>(m, "OrbConfig")
        .def(py::init<>())
        .def_readwrite("num_features", &slamforge::OrbConfig::num_features)
        .def_readwrite("scale_factor", &slamforge::OrbConfig::scale_factor)
        .def_readwrite("num_levels", &slamforge::OrbConfig::num_levels)
        .def_readwrite("ini_threshold", &slamforge::OrbConfig::ini_threshold)
        .def_readwrite("min_threshold", &slamforge::OrbConfig::min_threshold)
        .def_readwrite("patch_size", &slamforge::OrbConfig::patch_size)
        .def("__repr__", [](const slamforge::OrbConfig& o) {
            return "<OrbConfig features=" + std::to_string(o.num_features) +
                   " levels=" + std::to_string(o.num_levels) + ">";
        });

    py::class_<slamforge::TrackingConfig>(m, "TrackingConfig")
        .def(py::init<>())
        .def_readwrite("min_features_for_tracking",
                       &slamforge::TrackingConfig::min_features_for_tracking)
        .def_readwrite("max_frames_between_kf", &slamforge::TrackingConfig::max_frames_between_kf)
        .def_readwrite("min_frames_between_kf", &slamforge::TrackingConfig::min_frames_between_kf)
        .def_readwrite("max_reprojection_error", &slamforge::TrackingConfig::max_reprojection_error)
        .def_readwrite("min_parallax_deg", &slamforge::TrackingConfig::min_parallax_deg);

    py::class_<slamforge::MappingConfig>(m, "MappingConfig")
        .def(py::init<>())
        .def_readwrite("sliding_window_size", &slamforge::MappingConfig::sliding_window_size)
        .def_readwrite("min_observations", &slamforge::MappingConfig::min_observations)
        .def_readwrite("max_reprojection_error", &slamforge::MappingConfig::max_reprojection_error);

    py::class_<slamforge::LoopClosingConfig>(m, "LoopClosingConfig")
        .def(py::init<>())
        .def_readwrite("enabled", &slamforge::LoopClosingConfig::enabled)
        .def_readwrite("min_match_ratio", &slamforge::LoopClosingConfig::min_match_ratio)
        .def_readwrite("min_consecutive_loops",
                       &slamforge::LoopClosingConfig::min_consecutive_loops)
        .def_readwrite("min_frame_separation", &slamforge::LoopClosingConfig::min_frame_separation);

    py::class_<slamforge::SystemConfig>(m, "SystemConfig")
        .def(py::init<>())
        .def_readwrite("camera", &slamforge::SystemConfig::camera)
        .def_readwrite("orb", &slamforge::SystemConfig::orb)
        .def_readwrite("tracking", &slamforge::SystemConfig::tracking)
        .def_readwrite("mapping", &slamforge::SystemConfig::mapping)
        .def_readwrite("loop_closing", &slamforge::SystemConfig::loop_closing)
        .def_readwrite("output_format", &slamforge::SystemConfig::output_format)
        .def_static("default", &slamforge::SystemConfig::Default)
        .def_static("load_from_yaml", &slamforge::SystemConfig::LoadFromYAML, py::arg("path"),
                    "Load configuration from a YAML file.\n\n"
                    "Returns std::optional<SystemConfig> — None if parsing fails.")
        .def("__repr__", [](const slamforge::SystemConfig& s) {
            return "<SystemConfig camera=" + std::to_string(s.camera.width) + "x" +
                   std::to_string(s.camera.height) + ">";
        });

    // =========================================================================
    // System — the recommended entry point
    // =========================================================================

    py::enum_<slamforge::ProcessingMode>(m, "ProcessingMode")
        .value("OFFLINE", slamforge::ProcessingMode::kOffline,
               "Reproducible batch processing: tracking waits for local mapping at\n"
               "every keyframe and loop closure runs once at shutdown.")
        .value("ONLINE", slamforge::ProcessingMode::kOnline,
               "Live processing: mapping and loop detection run concurrently.");

    py::class_<slamforge::StampedPose>(m, "StampedPose", "Pose estimate of one tracked frame.")
        .def_readonly("frame_id", &slamforge::StampedPose::frame_id)
        .def_readonly("timestamp", &slamforge::StampedPose::timestamp, "Seconds.")
        .def_property_readonly(
            "Tcw", [](const slamforge::StampedPose& pose) { return Se3ToMat(pose.Tcw); },
            "World-to-camera pose as a 4x4 numpy array.")
        .def("__repr__", [](const slamforge::StampedPose& pose) {
            return "<StampedPose frame=" + std::to_string(pose.frame_id.id) +
                   " t=" + std::to_string(pose.timestamp) + ">";
        });

    py::class_<slamforge::System>(
        m, "System",
        "Monocular SLAM pipeline: tracking, local mapping and loop closing.\n\n"
        "Example:\n"
        "    cfg = slamforge.SystemConfig.load_from_yaml('config/euroc.yaml')\n"
        "    with slamforge.System(cfg) as slam:\n"
        "        for image, timestamp in frames:\n"
        "            slam.track_monocular(image, timestamp)\n"
        "    slam.save_trajectory('trajectory.txt')")
        .def(py::init<const slamforge::SystemConfig&, slamforge::ProcessingMode>(),
             py::arg("config"), py::arg("mode") = slamforge::ProcessingMode::kOffline)
        .def(
            "track_monocular",
            [](slamforge::System& system, const ImageArray& img,
               double timestamp) -> std::optional<Eigen::Matrix4d> {
                const cv::Mat image = ArrayToMat(img, true);
                std::optional<slamforge::SE3> pose;
                {
                    py::gil_scoped_release release;
                    pose = system.TrackMonocular(image, timestamp);
                }
                if (!pose) {
                    return std::nullopt;
                }
                return pose->matrix();
            },
            py::arg("image"), py::arg("timestamp"),
            "Track one (H x W) grayscale or (H x W x 3) BGR uint8 image.\n\n"
            "Returns the 4x4 world-to-camera pose, or None while initializing or lost.")
        .def("shutdown", &slamforge::System::Shutdown, py::call_guard<py::gil_scoped_release>(),
             "Stop the background workers and apply loop corrections. Idempotent.")
        .def("trajectory", &slamforge::System::Trajectory,
             "Poses of every tracked frame; loop-corrected after shutdown().")
        .def(
            "save_trajectory",
            [](const slamforge::System& system, const std::string& path,
               const std::string& format) {
                const auto parsed = slamforge::io::ParseTrajectoryFormat(format);
                if (!parsed) {
                    throw std::invalid_argument("format must be 'tum', 'kitti' or 'euroc'");
                }
                std::ofstream file(path);
                if (!file || !slamforge::io::WriteTrajectory(file, system.Trajectory(), *parsed)) {
                    throw std::runtime_error("Failed to write trajectory to: " + path);
                }
            },
            py::arg("path"), py::arg("format") = "tum",
            "Write the trajectory as camera-to-world poses ('tum', 'kitti' or 'euroc').")
        .def(
            "save_map",
            [](const slamforge::System& system, const std::string& path) {
                const auto result = slamforge::io::ExportMapAsPly(system.GetMap(), path);
                if (!result) {
                    throw std::runtime_error(result.error);
                }
                return result.point_count;
            },
            py::arg("path"), "Export the sparse map as ASCII PLY. Returns the point count.")
        .def(
            "map_points",
            [](const slamforge::System& system) {
                std::vector<slamforge::Vec3> positions;
                {
                    auto graph_lock = system.GetMap().AcquireGraphLock();
                    for (const auto& map_point : system.GetMap().GetAllMapPoints()) {
                        if (map_point && !map_point->IsBad()) {
                            positions.push_back(map_point->Position());
                        }
                    }
                }
                py::array_t<double> result(
                    {static_cast<py::ssize_t>(positions.size()), static_cast<py::ssize_t>(3)});
                auto view = result.mutable_unchecked<2>();
                for (size_t i = 0; i < positions.size(); ++i) {
                    const auto row = static_cast<py::ssize_t>(i);
                    for (py::ssize_t axis = 0; axis < 3; ++axis) {
                        view(row, axis) = positions[i][axis];
                    }
                }
                return result;
            },
            "World positions of the valid map points as an (N x 3) array.")
        .def_property_readonly("state", &slamforge::System::State)
        .def_property_readonly("num_tracked_points", &slamforge::System::NumTrackedPoints)
        .def_property_readonly("num_keyframes", &slamforge::System::NumKeyFrames)
        .def_property_readonly("num_map_points", &slamforge::System::NumMapPoints)
        .def_property_readonly("num_loops_closed", &slamforge::System::NumLoopsClosed)
        .def(
            "timing",
            [](const slamforge::System& system) {
                py::list stages;
                for (const slamforge::StageTiming& stage : system.Timing()) {
                    py::dict entry;
                    entry["name"] = stage.name;
                    entry["count"] = stage.count;
                    entry["total_ms"] = stage.total_ms;
                    entry["mean_ms"] = stage.MeanMs();
                    entry["max_ms"] = stage.max_ms;
                    stages.append(entry);
                }
                return stages;
            },
            "Wall time per pipeline stage: a list of dicts with name, count, total_ms, "
            "mean_ms and max_ms.")
        .def(
            "__enter__", [](slamforge::System& system) -> slamforge::System& { return system; },
            py::return_value_policy::reference)
        .def("__exit__",
             [](slamforge::System& system, const py::args&) {
                 py::gil_scoped_release release;
                 system.Shutdown();
             })
        .def("__repr__", [](const slamforge::System& system) {
            return "<System kfs=" + std::to_string(system.NumKeyFrames()) +
                   " points=" + std::to_string(system.NumMapPoints()) + ">";
        });

    // =========================================================================
    // Pose
    // =========================================================================

    py::class_<slamforge::Pose>(
        m, "Pose", "Camera pose: position (Vec3) + orientation (Quaternion) in world frame.")
        .def(py::init<>())
        .def_readwrite("position", &slamforge::Pose::position,
                       "3-D world position (numpy float64[3])")
        .def_readwrite("orientation", &slamforge::Pose::orientation,
                       "World-frame orientation quaternion (numpy float64[4]: w,x,y,z)")
        .def(
            "to_se3", [](const slamforge::Pose& p) { return Se3ToMat(p.ToSE3()); },
            "Convert to 4x4 SE(3) transformation matrix.")
        .def_static(
            "from_se3",
            [](const Eigen::Matrix4d& matrix) {
                return slamforge::Pose::FromSE3(MatToSe3(matrix));
            },
            py::arg("matrix"), "Create a Pose from a 4x4 SE(3) matrix.")
        .def("__repr__", [](const slamforge::Pose& p) {
            auto pos = p.position;
            return "Pose(pos=[" + std::to_string(pos.x()) + ", " + std::to_string(pos.y()) + ", " +
                   std::to_string(pos.z()) + "])";
        });

    // =========================================================================
    // SE(3) geometry utilities
    // =========================================================================
    // All functions exchange SE3 as 4x4 numpy arrays (Eigen::Matrix4d).

    m.def(
        "exp_se3",
        [](const slamforge::Vec6& twist) { return Se3ToMat(slamforge::geometry::ExpSE3(twist)); },
        py::arg("twist"),
        "SE(3) exponential map: 6‑D twist -> 4x4 transformation.\n"
        "twist = [vx, vy, vz, wx, wy, wz]  (translation, rotation)");

    m.def(
        "log_se3",
        [](const Eigen::Matrix4d& matrix) { return slamforge::geometry::LogSE3(MatToSe3(matrix)); },
        py::arg("matrix"), "SE(3) logarithm map: 4x4 transformation -> 6‑D twist.");

    m.def(
        "make_se3_r_t",
        [](const slamforge::Mat3& R, const slamforge::Vec3& t) {
            return Se3ToMat(slamforge::geometry::MakeSE3(R, t));
        },
        py::arg("R"), py::arg("t"), "Create SE(3) from rotation matrix + translation vector.");

    m.def(
        "adjoint_se3",
        [](const Eigen::Matrix4d& matrix) {
            return slamforge::geometry::AdjointSE3(MatToSe3(matrix));
        },
        py::arg("matrix"), "Compute the 6x6 adjoint matrix of an SE(3) element.");

    m.def("skew_symmetric", &slamforge::geometry::SkewSymmetric, py::arg("v"),
          "3x3 skew-symmetric matrix of a 3‑D vector.");

    m.def("vee_operator", &slamforge::geometry::VeeOperator, py::arg("m"),
          "Extract 3‑D vector from a skew-symmetric matrix (inverse of skew).");

    // =========================================================================
    // Camera
    // =========================================================================

    py::class_<slamforge::Camera> cam(m, "Camera",
                                      "Pinhole camera model with radial-tangential distortion.");

    cam.def(py::init<>())
        .def(py::init<double, double, double, double, int, int>(), py::arg("fx"), py::arg("fy"),
             py::arg("cx"), py::arg("cy"), py::arg("width"), py::arg("height"),
             "Construct from intrinsic parameters (no distortion).")
        .def(py::init<const slamforge::CameraConfig&>(), py::arg("config"),
             "Construct from a CameraConfig, including its distortion coefficients.")
        .def("set_distortion", &slamforge::Camera::SetDistortion, py::arg("k1"), py::arg("k2"),
             py::arg("p1"), py::arg("p2"), py::arg("k3") = 0.0,
             "Set radial-tangential distortion coefficients.")
        .def("project", &slamforge::Camera::Project, py::arg("p_cam"),
             "Project a 3-D camera-frame point to pixel coordinates.")
        .def(
            "project_world",
            [](const slamforge::Camera& c, const slamforge::Vec3& p_w,
               const Eigen::Matrix4d& T_cw_m) { return c.ProjectWorld(p_w, MatToSe3(T_cw_m)); },
            py::arg("p_w"), py::arg("T_cw"),
            "Project a 3-D world point to pixel coordinates given T_cw (4x4 SE3 matrix).")
        .def("unproject", &slamforge::Camera::Unproject, py::arg("pixel"),
             "Unproject a pixel to a unit-norm 3-D ray in camera frame (undistorted).")
        .def("distort", &slamforge::Camera::Distort, py::arg("normalized"),
             "Apply radial-tangential distortion to normalized coordinates.")
        .def("undistort", &slamforge::Camera::Undistort, py::arg("normalized"),
             "Iteratively remove distortion from normalized coordinates.")
        .def("is_in_image", &slamforge::Camera::IsInImage, py::arg("pixel"), py::arg("border") = 0,
             "Check if a pixel lies within the image bounds.")
        .def(
            "projection_matrix",
            [](const slamforge::Camera& c, const Eigen::Matrix4d& T_cw_m) {
                return c.ProjectionMatrix(MatToSe3(T_cw_m));
            },
            py::arg("T_cw"),
            "Compute the 3x4 projection matrix P = K * [R | t] (T_cw is 4x4 SE3 matrix).")
        .def_property_readonly("K", &slamforge::Camera::K, "3x3 intrinsic matrix.")
        .def_property_readonly("K_inv", &slamforge::Camera::K_inv, "Inverse 3x3 intrinsic matrix.")
        .def_property_readonly("fx", &slamforge::Camera::fx)
        .def_property_readonly("fy", &slamforge::Camera::fy)
        .def_property_readonly("cx", &slamforge::Camera::cx)
        .def_property_readonly("cy", &slamforge::Camera::cy)
        .def_property_readonly("width", &slamforge::Camera::width)
        .def_property_readonly("height", &slamforge::Camera::height)
        .def_property_readonly("has_distortion", &slamforge::Camera::has_distortion)
        .def("__repr__", [](const slamforge::Camera& c) {
            return "<Camera " + std::to_string(c.width()) + "x" + std::to_string(c.height()) +
                   " fx=" + std::to_string(c.fx()) + ">";
        });

    // =========================================================================
    // MapPoint
    // =========================================================================

    py::class_<slamforge::MapPoint, std::shared_ptr<slamforge::MapPoint>>(
        m, "MapPoint", "A 3-D landmark point observed by multiple frames.")
        .def(py::init<const slamforge::Vec3&, slamforge::FrameId>(), py::arg("position"),
             py::arg("reference_frame"))
        .def_property_readonly("id", &slamforge::MapPoint::Id, "Unique MapPoint ID.")
        .def_property("position", &slamforge::MapPoint::Position, &slamforge::MapPoint::SetPosition,
                      "3-D world position (thread-safe access).")
        .def_property_readonly("normal", &slamforge::MapPoint::Normal, "Average viewing direction.")
        .def_property_readonly("reference_frame", &slamforge::MapPoint::ReferenceFrame,
                               "The frame that created this map point.")
        .def_property_readonly("num_observations", &slamforge::MapPoint::Observations,
                               "Count of frames observing this point.")
        .def_property_readonly(
            "descriptor",
            [](const slamforge::MapPoint& mp) -> py::object { return MatToNumpy(mp.Descriptor()); },
            "ORB descriptor as a numpy array, or None if not set.")
        .def("add_observation", &slamforge::MapPoint::AddObservation, py::arg("frame_id"))
        .def_property("is_found", &slamforge::MapPoint::IsFound, &slamforge::MapPoint::SetFound)
        .def_property_readonly("found_count", &slamforge::MapPoint::FoundCount)
        .def("increase_found", &slamforge::MapPoint::IncreaseFound, py::arg("n") = 1)
        .def("reset_found", &slamforge::MapPoint::ResetFound)
        .def_property_readonly("visible_count", &slamforge::MapPoint::VisibleCount)
        .def("increase_visible", &slamforge::MapPoint::IncreaseVisible, py::arg("n") = 1)
        .def("is_bad", &slamforge::MapPoint::IsBad)
        .def("set_bad", &slamforge::MapPoint::SetBad, py::arg("bad") = true)
        .def("get_found_ratio", &slamforge::MapPoint::GetFoundRatio)
        .def("is_erase_ready", &slamforge::MapPoint::IsEraseReady, py::arg("min_observations") = 3)
        .def("replace", &slamforge::MapPoint::Replace, py::arg("other"))
        .def("__repr__", [](const slamforge::MapPoint& mp) {
            auto p = mp.Position();
            return "<MapPoint id=" + std::to_string(mp.Id().id) + " pos=[" + std::to_string(p.x()) +
                   ", " + std::to_string(p.y()) + ", " + std::to_string(p.z()) + "]" +
                   " obs=" + std::to_string(mp.Observations()) + ">";
        });

    // =========================================================================
    // Map
    // =========================================================================

    py::class_<slamforge::Map>(m, "Map", "Thread-safe container for all MapPoints and KeyFrames.")
        .def(py::init<>())
        .def("add_map_point", &slamforge::Map::AddMapPoint, py::arg("position"),
             py::arg("ref_frame"), "Create and add a new MapPoint. Returns shared_ptr to it.")
        .def("insert_map_point", &slamforge::Map::InsertMapPoint, py::arg("mp"),
             "Insert a pre-existing MapPoint.")
        .def("erase_map_point", &slamforge::Map::EraseMapPoint, py::arg("id"))
        .def("get_map_point", &slamforge::Map::GetMapPoint, py::arg("id"),
             "Get a MapPoint by ID, or None if not found.")
        .def("get_all_map_points", &slamforge::Map::GetAllMapPoints,
             "Return a list of all MapPoints.")
        .def("add_key_frame", &slamforge::Map::AddKeyFrame, py::arg("kf"))
        .def("get_key_frame", &slamforge::Map::GetKeyFrame, py::arg("id"),
             "Get a KeyFrame by FrameId, or None if not found.")
        .def("get_all_key_frames", &slamforge::Map::GetAllKeyFrames,
             "Return a list of all KeyFrames.")
        .def("get_recent_key_frames", &slamforge::Map::GetRecentKeyFrames, py::arg("n"),
             "Return the most recent N keyframes.")
        .def_property("reference_key_frame", &slamforge::Map::ReferenceKeyFrame,
                      &slamforge::Map::SetReferenceKeyFrame)
        .def_property_readonly("map_point_count", &slamforge::Map::MapPointCount)
        .def_property_readonly("keyframe_count", &slamforge::Map::KeyFrameCount)
        .def("clear", &slamforge::Map::Clear, "Remove all MapPoints and KeyFrames.")
        .def("__repr__", [](const slamforge::Map& map) {
            return "<Map points=" + std::to_string(map.MapPointCount()) +
                   " kfs=" + std::to_string(map.KeyFrameCount()) + ">";
        });

    // =========================================================================
    // Frame  (base of KeyFrame, returned by Tracker for inspection)
    // =========================================================================

    py::class_<slamforge::Frame, std::shared_ptr<slamforge::Frame>>(
        m, "Frame",
        "A single camera frame with extracted features, pose, and map-point associations.\n\n"
        "Frames are created internally by the Tracker. KeyFrame extends Frame with\n"
        "covisibility-graph capabilities.")
        .def_property_readonly("id", &slamforge::Frame::Id)
        .def_property_readonly("timestamp", &slamforge::Frame::Timestamp)
        .def_property_readonly(
            "pose", [](const slamforge::Frame& f) { return Se3ToMat(f.Pose()); },
            "Camera pose Tcw as a 4x4 numpy array.")
        .def_property_readonly("camera_center", &slamforge::Frame::CameraCenter)
        .def_property_readonly("num_keypoints", &slamforge::Frame::NumKeyPoints)
        .def_property_readonly("num_map_points", &slamforge::Frame::NumMapPoints)
        .def("map_point_id_at", &slamforge::Frame::MapPointIdAt, py::arg("idx"),
             "Get the MapPointId associated with keypoint index idx.")
        .def("get_map_point_indices", &slamforge::Frame::GetMapPointIndices,
             "Return indices of all keypoints with valid MapPoint associations.")
        .def("get_features_in_area", &slamforge::Frame::GetFeaturesInArea, py::arg("x"),
             py::arg("y"), py::arg("radius"), py::arg("min_level") = -1, py::arg("max_level") = -1,
             "Get keypoint indices within a spatial search window (undistorted coords).")
        .def_property_readonly(
            "descriptors",
            [](const slamforge::Frame& f) -> py::object { return MatToNumpy(f.Descriptors()); },
            "ORB descriptors as a numpy array (N x 32, uint8).")
        .def("__repr__", [](const slamforge::Frame& f) {
            return "<Frame id=" + std::to_string(f.Id().id) +
                   " kps=" + std::to_string(f.NumKeyPoints()) +
                   " mps=" + std::to_string(f.NumMapPoints()) + ">";
        });

    // =========================================================================
    // KeyFrame  (extends Frame with covisibility graph)
    // =========================================================================

    py::class_<slamforge::KeyFrame, std::shared_ptr<slamforge::KeyFrame>, slamforge::Frame>(
        m, "KeyFrame",
        "A keyframe in the SLAM map — extends Frame with a covisibility graph,\n"
        "spanning tree, and lifecycle management.")
        .def("add_connection", &slamforge::KeyFrame::AddConnection, py::arg("kf"),
             py::arg("weight"))
        .def("erase_connection", &slamforge::KeyFrame::EraseConnection, py::arg("kf"))
        .def("update_connections", &slamforge::KeyFrame::UpdateConnections, py::arg("all_kfs"))
        .def("get_best_covisibility_keyframes", &slamforge::KeyFrame::GetBestCovisibilityKeyFrames,
             py::arg("N"), py::return_value_policy::reference,
             "Top-N covisible keyframes by shared MapPoint weight.")
        .def("get_covisibles_by_weight", &slamforge::KeyFrame::GetCovisiblesByWeight,
             py::arg("min_weight"), py::return_value_policy::reference,
             "Keyframes sharing at least min_weight MapPoints.")
        .def("get_weight", &slamforge::KeyFrame::GetWeight, py::arg("kf"))
        .def_property_readonly("covisibles", &slamforge::KeyFrame::GetCovisibleKeyFrames,
                               py::return_value_policy::reference,
                               "Raw covisible-keyframes map (KF* -> weight).")
        .def_property("parent", &slamforge::KeyFrame::GetParent, &slamforge::KeyFrame::SetParent,
                      py::return_value_policy::reference)
        .def("add_child", &slamforge::KeyFrame::AddChild, py::arg("child"))
        .def("erase_child", &slamforge::KeyFrame::EraseChild, py::arg("child"))
        .def_property_readonly("children", &slamforge::KeyFrame::GetChildren,
                               py::return_value_policy::reference)
        .def("has_child", &slamforge::KeyFrame::HasChild, py::arg("kf"))
        .def_property("is_bad", &slamforge::KeyFrame::IsBad, &slamforge::KeyFrame::SetBad)
        .def("__repr__", [](const slamforge::KeyFrame& kf) {
            return "<KeyFrame id=" + std::to_string(kf.Id().id) +
                   " kps=" + std::to_string(kf.NumKeyPoints()) + ">";
        });

    // =========================================================================
    // OrbExtractor
    // =========================================================================

    py::class_<slamforge::features::OrbExtractor>(
        m, "OrbExtractor", "Multi-scale ORB extractor with a per-level feature budget.")
        .def(py::init<const slamforge::OrbConfig&>(), py::arg("config") = slamforge::OrbConfig{})
        .def(
            "extract",
            [](const slamforge::features::OrbExtractor& ex, const ImageArray& img) -> py::tuple {
                const cv::Mat gray = ArrayToMat(img, false);
                std::vector<cv::KeyPoint> kps;
                cv::Mat desc;
                int n = ex.Extract(gray, kps, desc);
                // Convert keypoints to list of (x, y, size, angle, octave)
                py::list kp_list;
                for (const auto& kp : kps) {
                    kp_list.append(py::make_tuple(kp.pt.x, kp.pt.y, kp.size, kp.angle, kp.octave,
                                                  kp.response));
                }
                return py::make_tuple(n, kp_list, MatToNumpy(desc));
            },
            py::arg("image"),
            "Extract ORB features. Returns (num_features, keypoints_list, descriptors_array).\n"
            "Each keypoint is a tuple (x, y, size, angle, octave, response).");

    // =========================================================================
    // Tracker
    // =========================================================================

    py::class_<slamforge::tracking::Tracker>(
        m, "Tracker",
        "Monocular visual SLAM tracking frontend.\n\n"
        "Processes frames sequentially, estimating camera pose through\n"
        "initialization, motion-model tracking, and local-map refinement.\n\n"
        "IMPORTANT: Keep the Camera alive for the Tracker's lifetime — it stores\n"
        "a C++ reference, not a copy.")
        .def(py::init<const slamforge::Camera&, const slamforge::TrackingConfig&,
                      const slamforge::OrbConfig&>(),
             py::arg("camera"), py::arg("tracking_config"), py::arg("orb_config"),
             py::keep_alive<1, 2>())  // Tracker keeps Camera alive
        .def(
            "track",
            [](slamforge::tracking::Tracker& t, const ImageArray& img,
               double timestamp) -> std::optional<Eigen::Matrix4d> {
                const cv::Mat image = ArrayToMat(img, true);
                auto result = t.Track(image, timestamp);
                if (result.has_value()) {
                    return result->matrix();
                }
                return std::nullopt;
            },
            py::arg("image"), py::arg("timestamp"),
            "Process a new frame.\n\n"
            "Args:\n"
            "    image: (H x W) grayscale or (H x W x 3) BGR uint8 numpy array.\n"
            "    timestamp: Frame timestamp in seconds.\n\n"
            "Returns:\n"
            "    4x4 camera pose Tcw as a numpy array, or None if tracking lost.")
        .def_property_readonly(
            "state", &slamforge::tracking::Tracker::State,
            "Current tracking state (NOT_INITIALIZED / INITIALIZING / OK / LOST).")
        .def("is_initialized", &slamforge::tracking::Tracker::IsInitialized)
        .def("is_lost", &slamforge::tracking::Tracker::IsLost)
        .def(
            "get_map",
            [](slamforge::tracking::Tracker& t) -> slamforge::Map& { return t.GetMap(); },
            py::return_value_policy::reference, "Get the internal Map (non-const, for inspection).")
        .def(
            "get_const_map",
            [](const slamforge::tracking::Tracker& t) -> const slamforge::Map& {
                return t.GetMap();
            },
            py::return_value_policy::reference, "Get a read-only view of the internal Map.")
        .def_property_readonly("num_tracked_points",
                               &slamforge::tracking::Tracker::NumTrackedPoints)
        .def_property_readonly("num_keyframes", &slamforge::tracking::Tracker::NumKeyFrames)
        .def("reset", &slamforge::tracking::Tracker::Reset, "Reset tracker to initial state.")
        .def("set_local_mapper", &slamforge::tracking::Tracker::SetLocalMapper, py::arg("mapper"),
             "Set the local mapper for asynchronous keyframe processing (or None).")
        .def("__repr__", [](const slamforge::tracking::Tracker& t) {
            const char* state_str = "UNKNOWN";
            switch (t.State()) {
                case slamforge::tracking::TrackingState::NOT_INITIALIZED:
                    state_str = "NOT_INITIALIZED";
                    break;
                case slamforge::tracking::TrackingState::INITIALIZING:
                    state_str = "INITIALIZING";
                    break;
                case slamforge::tracking::TrackingState::OK:
                    state_str = "OK";
                    break;
                case slamforge::tracking::TrackingState::LOST:
                    state_str = "LOST";
                    break;
            }
            return "<Tracker state=" + std::string(state_str) +
                   " tracked=" + std::to_string(t.NumTrackedPoints()) +
                   " kfs=" + std::to_string(t.NumKeyFrames()) + ">";
        });

    // =========================================================================
    // LocalMapper
    // =========================================================================

    py::class_<slamforge::mapping::LocalMapper>(
        m, "LocalMapper",
        "Background thread for map maintenance and optimization.\n\n"
        "For each new keyframe the LocalMapper:\n"
        "  1. Updates the covisibility graph\n"
        "  2. Triangulates new map points with covisible KFs\n"
        "  3. Culls bad map points\n"
        "  4. Runs local bundle adjustment\n\n"
        "IMPORTANT: Keep the Map and Camera alive for the LocalMapper's\n"
        "lifetime — it stores C++ references, not copies.")
        .def(py::init<slamforge::Map&, const slamforge::Camera&, const slamforge::MappingConfig&>(),
             py::arg("map"), py::arg("camera"), py::arg("config"),
             py::keep_alive<1, 2>(),  // LocalMapper keeps Map alive
             py::keep_alive<1, 3>())  // LocalMapper keeps Camera alive
        .def("start", &slamforge::mapping::LocalMapper::Start,
             "Start the mapping background thread.")
        .def("stop", &slamforge::mapping::LocalMapper::Stop, "Stop and join the mapping thread.")
        .def("request_stop", &slamforge::mapping::LocalMapper::RequestStop,
             "Request the thread to stop (non-blocking).")
        .def("is_running", &slamforge::mapping::LocalMapper::IsRunning)
        .def("is_finished", &slamforge::mapping::LocalMapper::IsFinished)
        .def("insert_keyframe", &slamforge::mapping::LocalMapper::InsertKeyFrame, py::arg("kf"),
             "Insert a new keyframe for processing. Thread-safe.")
        .def("queue_size", &slamforge::mapping::LocalMapper::QueueSize,
             "Approximate number of keyframes in queue.")
        .def("__repr__", [](const slamforge::mapping::LocalMapper& lm) {
            return "<LocalMapper running=" + std::to_string(lm.IsRunning()) +
                   " queue=" + std::to_string(lm.QueueSize()) + ">";
        });
}
