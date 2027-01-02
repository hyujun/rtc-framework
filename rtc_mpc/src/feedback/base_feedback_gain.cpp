#include "rtc_mpc/feedback/base_feedback_gain.hpp"

#include "rtc_mpc/model/robot_model_handler.hpp"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/frames.hpp>
#pragma GCC diagnostic pop

#include <Eigen/LU>

#include <cstddef>

namespace rtc::mpc {

namespace {

using Vec6 = Eigen::Matrix<double, kFreeFlyerNv, 1>;
using Mat6 = Eigen::Matrix<double, kFreeFlyerNv, kFreeFlyerNv>;
using RowMajorGain = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using RowMajorBaseGain = Eigen::Matrix<double, kFreeFlyerNv, Eigen::Dynamic, Eigen::RowMajor>;

}  // namespace

bool BaseFeedbackGain::Init(const RobotModelHandler& handler) {
  data_.reset();
  model_ = nullptr;
  layout_ = WbLayout{};
  if (!handler.Initialised() || !handler.floating_base() ||
      handler.layout().n_contacts != handler.n_contacts()) {
    return false;
  }
  layout_ = handler.layout();
  frame_id_.fill(0);
  for (int c = 0; c < layout_.n_contacts; ++c) {
    const auto cc = static_cast<std::size_t>(c);
    frame_id_[cc] = handler.contact_frames()[cc].frame_id;
  }
  rhs_.setZero(kFreeFlyerNv, layout_.ndx);
  model_ = &handler.model();
  data_ = std::make_unique<pinocchio::Data>(*model_);
  return true;
}

bool BaseFeedbackGain::Compute(const Eigen::Ref<const Eigen::VectorXd>& q, std::uint32_t mode,
                               const double* K, double* K_base,
                               BaseOfJointAcc& base_of_joint_acc) noexcept {
  base_of_joint_acc = BaseOfJointAcc{};
  if (K_base == nullptr) {
    return false;
  }
  Eigen::Map<RowMajorBaseGain> out(K_base, kFreeFlyerNv, layout_.ndx);
  out.setZero();
  if (!Ready() || K == nullptr || q.size() != layout_.nq) {
    return false;
  }
  const Eigen::Map<const RowMajorGain> gain(K, layout_.nu, layout_.ndx);
  pinocchio::computeCentroidalMap(*model_, *data_, q);
  const Eigen::Vector3d com = data_->com[0];

  // S K_λ, one contact at a time.
  rhs_.setZero();
  for (int c = 0; c < layout_.n_contacts; ++c) {
    if (((mode >> c) & 1U) == 0U) {
      continue;
    }
    const auto cc = static_cast<std::size_t>(c);
    const int row = layout_.contact_u_offset[cc];
    const Eigen::Vector3d arm =
        pinocchio::updateFramePlacement(*model_, *data_,
                                        static_cast<pinocchio::FrameIndex>(frame_id_[cc]))
            .translation() -
        com;
    const bool has_torque = layout_.contact_dim[cc] == kFreeFlyerNv;
    for (int j = 0; j < layout_.ndx; ++j) {
      const Eigen::Vector3d f(gain(row, j), gain(row + 1, j), gain(row + 2, j));
      rhs_.col(j).head<3>() += f;
      rhs_.col(j).tail<3>() += arm.cross(f);
      if (has_torque) {
        rhs_.col(j).tail<3>() +=
            Eigen::Vector3d(gain(row + 3, j), gain(row + 4, j), gain(row + 5, j));
      }
    }
  }
  // − A_j K_a. Coefficient-wise: the blocked product would take heap blocks.
  rhs_.noalias() -= data_->Ag.rightCols(layout_.n_acc)
                        .lazyProduct(gain.middleRows(layout_.acc_u_offset, layout_.n_acc));

  const Mat6 a_base = data_->Ag.leftCols<kFreeFlyerNv>();
  const Eigen::PartialPivLU<Mat6> lu(a_base);
  for (int j = 0; j < layout_.ndx; ++j) {
    const Vec6 b = rhs_.col(j);
    const Vec6 x = lu.solve(b);
    out.col(j) = x;
  }
  bool finite = out.allFinite();
  for (int j = 0; j < layout_.n_acc; ++j) {
    const Vec6 b = -data_->Ag.col(kFreeFlyerNv + j);
    const Vec6 x = lu.solve(b);
    Eigen::Map<Vec6>(base_of_joint_acc[static_cast<std::size_t>(j)].data()) = x;
    finite = finite && x.allFinite();
  }
  if (!finite) {
    out.setZero();
    base_of_joint_acc = BaseOfJointAcc{};
  }
  return finite;
}

}  // namespace rtc::mpc
