// =============================================================================
// SLAMForge SE(3) Lie algebra utilities
// =============================================================================
// Provides SE(3) exponential/logarithm maps, pose composition, and
// convenience constructors. Uses Eigen::Isometry3d internally.

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "slamforge/core/types.h"

namespace slamforge::geometry {

// ── Exponential / logarithm maps ─────────────────────────────────────────────

/// @brief Compute the SE(3) exponential map: se(3) -> SE(3).
///
/// Maps a 6D twist vector (omega, upsilon) to a 4x4 transformation matrix.
/// omega = angular velocity (axis-angle), upsilon = linear velocity.
///
/// @param twist 6x1 vector: [vx, vy, vz, wx, wy, wz] where w = rotation, v = translation
/// @return SE(3) transformation matrix
[[nodiscard]] SE3 ExpSE3(const Vec6& twist);

/// @brief Compute the SE(3) logarithm map: SE(3) -> se(3).
///
/// Maps a 4x4 transformation matrix to a 6D twist vector.
///
/// @param T SE(3) transformation
/// @return 6x1 twist vector [vx, vy, vz, wx, wy, wz]
[[nodiscard]] Vec6 LogSE3(const SE3& T);

// ── Convenience constructors ─────────────────────────────────────────────────

/// @brief Create an SE(3) from a rotation matrix and translation vector.
[[nodiscard]] inline SE3 MakeSE3(const Mat3& R, const Vec3& t) {
    SE3 T = SE3::Identity();
    T.linear() = R;
    T.translation() = t;
    return T;
}

// ── Lie algebra adjoints ─────────────────────────────────────────────────────

/// @brief Compute the adjoint matrix of an SE(3) element.
[[nodiscard]] Mat6 AdjointSE3(const SE3& T);

// ── Utility functions ────────────────────────────────────────────────────────

/// @brief Compute the skew-symmetric matrix of a 3D vector.
///         [ 0  -z   y ]
/// v^  =   [ z   0  -x ]
///         [-y   x   0 ]
[[nodiscard]] Mat3 SkewSymmetric(const Vec3& v);

/// @brief Extract a 3D vector from a skew-symmetric matrix (inverse of SkewSymmetric).
[[nodiscard]] Vec3 VeeOperator(const Mat3& m);

}  // namespace slamforge::geometry
