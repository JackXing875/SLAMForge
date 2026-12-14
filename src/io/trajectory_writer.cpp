// =============================================================================
// SLAMForge trajectory writer implementation
// =============================================================================

#include "slamforge/io/trajectory_writer.h"

#include <cmath>
#include <iomanip>

namespace slamforge::io {

std::optional<TrajectoryFormat> ParseTrajectoryFormat(std::string_view name) {
    if (name == "tum") {
        return TrajectoryFormat::kTum;
    }
    if (name == "kitti") {
        return TrajectoryFormat::kKitti;
    }
    if (name == "euroc") {
        return TrajectoryFormat::kEuroc;
    }
    return std::nullopt;
}

bool WriteTrajectory(std::ostream& stream, const std::vector<StampedPose>& trajectory,
                     TrajectoryFormat format) {
    stream << std::fixed << std::setprecision(9);
    if (format == TrajectoryFormat::kEuroc) {
        stream << "#timestamp [ns],p_RS_R_x [m],p_RS_R_y [m],p_RS_R_z [m],"
                  "q_RS_w [],q_RS_x [],q_RS_y [],q_RS_z []\n";
    }

    for (const StampedPose& stamped : trajectory) {
        const SE3 Twc = stamped.Tcw.inverse();
        const Pose pose = Pose::FromSE3(Twc);
        switch (format) {
            case TrajectoryFormat::kTum:
                stream << stamped.timestamp << " " << pose.position.x() << " " << pose.position.y()
                       << " " << pose.position.z() << " " << pose.orientation.x() << " "
                       << pose.orientation.y() << " " << pose.orientation.z() << " "
                       << pose.orientation.w() << "\n";
                break;
            case TrajectoryFormat::kEuroc:
                stream << std::llround(stamped.timestamp * 1e9) << "," << pose.position.x() << ","
                       << pose.position.y() << "," << pose.position.z() << ","
                       << pose.orientation.w() << "," << pose.orientation.x() << ","
                       << pose.orientation.y() << "," << pose.orientation.z() << "\n";
                break;
            case TrajectoryFormat::kKitti: {
                const Mat3 rotation = Twc.rotation();
                const Vec3 translation = Twc.translation();
                for (int row = 0; row < 3; ++row) {
                    stream << rotation(row, 0) << " " << rotation(row, 1) << " " << rotation(row, 2)
                           << " " << translation(row) << (row == 2 ? "\n" : " ");
                }
                break;
            }
        }
    }
    return static_cast<bool>(stream);
}

}  // namespace slamforge::io
