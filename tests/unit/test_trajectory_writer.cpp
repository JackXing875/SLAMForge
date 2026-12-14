// =============================================================================
// Trajectory writer unit tests
// =============================================================================

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "slamforge/io/trajectory_writer.h"

using namespace slamforge;

namespace {

/// Camera at world position (1, 2, 3), rotated 90 degrees about +z.
StampedPose TestPose() {
    SE3 Twc = SE3::Identity();
    Twc.linear() = Eigen::AngleAxisd(std::numbers::pi / 2.0, Vec3::UnitZ()).toRotationMatrix();
    Twc.translation() = Vec3(1.0, 2.0, 3.0);
    return StampedPose{FrameId{7}, 1.5, Twc.inverse()};
}

std::vector<double> Numbers(std::string line) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream stream(line);
    std::vector<double> values;
    double value = 0.0;
    while (stream >> value) {
        values.push_back(value);
    }
    return values;
}

std::string Write(io::TrajectoryFormat format) {
    std::ostringstream stream;
    EXPECT_TRUE(io::WriteTrajectory(stream, {TestPose()}, format));
    return stream.str();
}

const double kHalfSqrt2 = std::sqrt(0.5);

}  // namespace

TEST(TrajectoryWriterTest, ParsesFormatNames) {
    EXPECT_EQ(io::ParseTrajectoryFormat("tum"), io::TrajectoryFormat::kTum);
    EXPECT_EQ(io::ParseTrajectoryFormat("kitti"), io::TrajectoryFormat::kKitti);
    EXPECT_EQ(io::ParseTrajectoryFormat("euroc"), io::TrajectoryFormat::kEuroc);
    EXPECT_FALSE(io::ParseTrajectoryFormat("TUM").has_value());
    EXPECT_FALSE(io::ParseTrajectoryFormat("").has_value());
}

TEST(TrajectoryWriterTest, WritesTumCameraToWorldPoses) {
    const std::vector<double> values = Numbers(Write(io::TrajectoryFormat::kTum));

    ASSERT_EQ(values.size(), 8u);
    EXPECT_DOUBLE_EQ(values[0], 1.5);
    EXPECT_NEAR(values[1], 1.0, 1e-9);
    EXPECT_NEAR(values[2], 2.0, 1e-9);
    EXPECT_NEAR(values[3], 3.0, 1e-9);
    // qx qy qz qw
    EXPECT_NEAR(values[4], 0.0, 1e-9);
    EXPECT_NEAR(values[5], 0.0, 1e-9);
    EXPECT_NEAR(values[6], kHalfSqrt2, 1e-9);
    EXPECT_NEAR(values[7], kHalfSqrt2, 1e-9);
}

TEST(TrajectoryWriterTest, WritesEurocHeaderNanosecondsAndScalarFirstQuaternion) {
    std::istringstream lines(Write(io::TrajectoryFormat::kEuroc));
    std::string header;
    std::string record;
    std::getline(lines, header);
    std::getline(lines, record);

    EXPECT_EQ(header.rfind("#timestamp [ns]", 0), 0u);
    EXPECT_EQ(record.substr(0, record.find(',')), "1500000000");
    const std::vector<double> values = Numbers(record);
    ASSERT_EQ(values.size(), 8u);
    EXPECT_NEAR(values[1], 1.0, 1e-9);
    // qw qx qy qz
    EXPECT_NEAR(values[4], kHalfSqrt2, 1e-9);
    EXPECT_NEAR(values[5], 0.0, 1e-9);
    EXPECT_NEAR(values[6], 0.0, 1e-9);
    EXPECT_NEAR(values[7], kHalfSqrt2, 1e-9);
}

TEST(TrajectoryWriterTest, WritesKittiRowMajorPoseMatrix) {
    const std::vector<double> values = Numbers(Write(io::TrajectoryFormat::kKitti));
    const std::vector<double> expected = {0, -1, 0, 1, 1, 0, 0, 2, 0, 0, 1, 3};

    ASSERT_EQ(values.size(), expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
        EXPECT_NEAR(values[i], expected[i], 1e-9) << "element " << i;
    }
}

TEST(TrajectoryWriterTest, ReportsStreamFailure) {
    std::ostringstream stream;
    stream.setstate(std::ios::badbit);
    EXPECT_FALSE(io::WriteTrajectory(stream, {TestPose()}, io::TrajectoryFormat::kTum));
}
