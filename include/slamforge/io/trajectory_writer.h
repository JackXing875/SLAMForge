// =============================================================================
// SLAMForge trajectory writer
// =============================================================================

#pragma once

#include <cstdint>
#include <optional>
#include <ostream>
#include <string_view>
#include <vector>

#include "slamforge/core/types.h"

namespace slamforge::io {

/// @brief Trajectory file layouts.  Every layout stores camera-to-world poses.
enum class TrajectoryFormat : std::uint8_t {
    kTum,    ///< `timestamp tx ty tz qx qy qz qw`, timestamps in seconds
    kKitti,  ///< Row-major 3x4 `[R | t]`, no timestamps
    kEuroc,  ///< `timestamp,tx,ty,tz,qw,qx,qy,qz` after a header, timestamps in nanoseconds
};

/// @brief Parse a format name: "tum", "kitti" or "euroc".
[[nodiscard]] std::optional<TrajectoryFormat> ParseTrajectoryFormat(std::string_view name);

/// @brief Write a trajectory to a stream.
///
/// @param stream      Destination, typically an opened std::ofstream.
/// @param trajectory  World-to-camera poses; they are inverted on output.
/// @param format      File layout.
/// @return false when the stream reports a write error.
[[nodiscard]] bool WriteTrajectory(std::ostream& stream, const std::vector<StampedPose>& trajectory,
                                   TrajectoryFormat format);

}  // namespace slamforge::io
