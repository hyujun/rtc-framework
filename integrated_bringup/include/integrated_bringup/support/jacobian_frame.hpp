#pragma once

// ── In-place frame changes of a 6×n Jacobian (RT-safe) ──────────────────────
//
// `J.topRows(3) = R * J.topRows(3)` reads and writes the same block, so Eigen
// evaluates the product into a heap temporary on every call (RT-1). These walk
// the columns with fixed-size temporaries instead; the arithmetic per
// coefficient is the same.

#include <Eigen/Core>

namespace integrated_bringup {

/// @brief Left-multiply the linear and the angular rows of a 6×n Jacobian by R.
/// @note RT-safe: no allocation. `J` must have 6 rows.
inline void RotateJacobianInPlace(const Eigen::Matrix3d& R, Eigen::MatrixXd& J) noexcept {
  for (Eigen::Index c = 0; c < J.cols(); ++c) {
    const Eigen::Vector3d lin = R * J.block<3, 1>(0, c);
    const Eigen::Vector3d ang = R * J.block<3, 1>(3, c);
    J.block<3, 1>(0, c) = lin;
    J.block<3, 1>(3, c) = ang;
  }
}

/// @brief Move the Jacobian's reference point: linear rows -= skew · angular rows.
/// @param skew skew-symmetric matrix of the offset to the new point [m]
/// @note RT-safe: no allocation. `J` must have 6 rows.
inline void ShiftJacobianPointInPlace(const Eigen::Matrix3d& skew, Eigen::MatrixXd& J) noexcept {
  for (Eigen::Index c = 0; c < J.cols(); ++c) {
    const Eigen::Vector3d lever = skew * J.block<3, 1>(3, c);
    J.block<3, 1>(0, c) -= lever;
  }
}

}  // namespace integrated_bringup
