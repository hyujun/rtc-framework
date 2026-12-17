#include "integrated_bringup/controllers/locomotion/residual_contact_observer.hpp"

#include "rtc_controller_interface/device_readability.hpp"
#include "rtc_urdf_bridge/pinocchio_cache.hpp"

#include <pinocchio/algorithm/rnea.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>

namespace integrated_bringup::locomotion {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr int kBaseRows = 6;  ///< the free-flyer's velocity rows
constexpr int kWrench = 6;    ///< unknowns of a surface contact
/// A fresh estimate is trusted after 3 time constants of the observer (≈ 95 %).
constexpr double kWarmupTimeConstants = 3.0;

void Require(bool ok, const std::string& what) {
  if (!ok) {
    throw std::invalid_argument("residual contact observer: " + what);
  }
}

bool Positive(double x) {
  return std::isfinite(x) && x > 0.0;
}

}  // namespace

ResidualContactObserver::ResidualContactObserver(
    std::shared_ptr<const pinocchio::Model> model,
    const std::vector<pinocchio::FrameIndex>& contact_frames, const Config& config)
    : model_(std::move(model)), cfg_(config) {
  Require(model_ != nullptr, "no model");
  const pinocchio::Model& m = *model_;
  Require(m.njoints >= 2 && m.joints[1].nv() == kBaseRows && m.joints[1].idx_v() == 0 &&
              m.nq == m.nv + 1,
          "the model's root is not a free-flyer");
  nv_ = m.nv;
  Require(static_cast<std::size_t>(nv_ - kBaseRows) == cfg_.joint_channel.size(),
          "joint_channel has " + std::to_string(cfg_.joint_channel.size()) + " entries for " +
              std::to_string(nv_ - kBaseRows) + " body joints");
  Require(nv_ <= rtc::estimation::kMaxObserverDof,
          "the model has " + std::to_string(nv_) + " velocity rows, more than " +
              std::to_string(rtc::estimation::kMaxObserverDof));
  for (std::size_t j = 0; j < cfg_.joint_channel.size(); ++j) {
    Require(cfg_.body_channels <= rtc::kMaxDeviceChannels && cfg_.joint_channel[j] >= 0 &&
                cfg_.joint_channel[j] < cfg_.body_channels,
            "body joint " + std::to_string(j) + " has no channel on the body device");
  }
  contacts_ = contact_frames.size();
  Require(contacts_ >= 1 && contacts_ <= kMaxGateContacts,
          "takes 1 to " + std::to_string(kMaxGateContacts) + " contacts, got " +
              std::to_string(contacts_));
  Require(Positive(cfg_.dt), "dt must be > 0");
  Require(Positive(cfg_.observer_gain), "observer_gain must be > 0");
  Require(Positive(cfg_.base_row_weight), "base_row_weight must be > 0");
  Require(Positive(cfg_.damping), "damping must be > 0");
  Require(Positive(cfg_.threshold_n), "load_threshold_n must be > 0");
  Require(cfg_.confirm_ticks >= 1, "confirm_ticks must be >= 1");
  Require(
      Positive(cfg_.kin_speed_mps) && Positive(cfg_.kin_descent_mps) && Positive(cfg_.kin_rise_mps),
      "kin_speed_mps / kin_descent_mps / kin_rise_mps must be > 0");
  Require(cfg_.kin_window_ticks >= 1 && cfg_.kin_window_ticks <= kMaxKinTicks &&
              cfg_.kin_hold_ticks >= 1 && cfg_.kin_hold_ticks <= kMaxKinTicks,
          "kin_window / kin_hold must be 1 to " + std::to_string(kMaxKinTicks) + " ticks");
  const Eigen::Vector3d g = m.gravity.linear();
  Require(g.allFinite() && g.norm() > 0.0, "the model has no gravity");
  up_ = -g / g.norm();

  // The solve's rows: the base, then every joint on a contact frame's support
  // path (the root excluded), each once, in velocity order.
  std::vector<bool> on_path(static_cast<std::size_t>(nv_), false);
  for (int i = 0; i < kBaseRows; ++i) {
    on_path[static_cast<std::size_t>(i)] = true;
  }
  for (const pinocchio::FrameIndex f : contact_frames) {
    Require(f < m.frames.size(), "a contact frame is not in the model");
    const pinocchio::JointIndex parent = m.frames[f].parentJoint;
    for (const pinocchio::JointIndex j : m.supports[parent]) {
      if (j <= 1) {
        continue;  // the universe and the root
      }
      for (int k = 0; k < m.joints[j].nv(); ++k) {
        on_path[static_cast<std::size_t>(m.joints[j].idx_v()) + static_cast<std::size_t>(k)] = true;
      }
    }
  }
  for (int i = 0; i < nv_; ++i) {
    if (on_path[static_cast<std::size_t>(i)]) {
      rows_.push_back(i);
      row_weight_.push_back(i < kBaseRows ? cfg_.base_row_weight : 1.0);
    }
  }
  Require(static_cast<int>(rows_.size()) <= kMaxRows, "the solve has too many rows");
  // Fewer rows than unknowns: the damping alone would pick the wrenches.
  Require(rows_.size() >= static_cast<std::size_t>(kWrench) * contacts_,
          "the contacts' support paths hold " + std::to_string(rows_.size()) + " rows for " +
              std::to_string(kWrench * static_cast<int>(contacts_)) + " unknowns");

  std::array<double, rtc::estimation::kMaxObserverDof> gains{};
  gains.fill(cfg_.observer_gain);
  momentum_.Init(nv_, std::span<const double>(gains.data(), static_cast<std::size_t>(nv_)));
  // ceil of the warm-up in ticks; the tolerance keeps an exact multiple exact.
  constexpr double kExact = 1e-9;
  constexpr double kMaxWarmupTicks = 1e6;
  const double warmup = std::ceil(kWarmupTimeConstants / (cfg_.observer_gain * cfg_.dt) - kExact);
  Require(warmup <= kMaxWarmupTicks,
          "observer_gain · dt is too small (a warm-up of " + std::to_string(warmup) + " ticks)");
  warmup_ticks_ = std::max(1, static_cast<int>(warmup));

  data_ = pinocchio::Data(m);
  p_ = Eigen::VectorXd::Zero(nv_);
  ctv_ = Eigen::VectorXd::Zero(nv_);
  tau_ = Eigen::VectorXd::Zero(nv_);
  const auto n = static_cast<Eigen::Index>(kWrench * static_cast<int>(contacts_));
  a_.resize(static_cast<Eigen::Index>(rows_.size()), n);
  h_.resize(n, n);
  rhs_.resize(n);
  x_.resize(n);
  fz_.fill(kNaN);
  speed_.fill(kNaN);
  uz_now_.fill(kNaN);
}

void ResidualContactObserver::ClearHistory() noexcept {
  uz_count_.fill(0);
  decel_left_.fill(0);
  run_.fill(0);
  loaded_ = 0;
}

void ResidualContactObserver::Reset() noexcept {
  // The debounce and the touch history only: the estimate runs on the state
  // stream (header).
  ClearHistory();
  fz_.fill(kNaN);
  last_ = ContactObservation{};
}

std::uint32_t ResidualContactObserver::Blind() noexcept {
  if (blind_ticks_ < std::numeric_limits<std::uint32_t>::max()) {
    ++blind_ticks_;
  }
  const std::uint32_t all = (1U << static_cast<std::uint32_t>(contacts_)) - 1U;
  return blind_ticks_ <= static_cast<std::uint32_t>(warmup_ticks_) ? all : 0U;
}

ContactObservation ResidualContactObserver::Drop() noexcept {
  momentum_.Hold();
  ClearHistory();
  fz_.fill(kNaN);
  speed_.fill(kNaN);
  uz_now_.fill(kNaN);
  have_sequence_ = false;
  last_ = ContactObservation{};
  last_.touch = 0;
  last_.warming = Blind();
  return last_;
}

std::uint32_t ResidualContactObserver::Touch(const rtc_urdf_bridge::PinocchioCache& m) noexcept {
  const int window = cfg_.kin_window_ticks;
  std::uint32_t touch = 0;
  for (std::size_t c = 0; c < contacts_; ++c) {
    Eigen::Vector3d u;
    u.noalias() = m.contact_frames[c].J.topRows<3>() * m.v;
    const double speed = u.norm();
    const double uz = up_.dot(u);
    speed_[c] = speed;
    uz_now_[c] = uz;
    auto& ring = uz_[c];
    ring[static_cast<std::size_t>(uz_head_)] = uz;
    uz_count_[c] = std::min(uz_count_[c] + 1, window);
    bool decel = false;
    if (uz_count_[c] == window) {
      double lowest = uz;
      for (int k = 0; k < window; ++k) {
        lowest = std::min(lowest, ring[static_cast<std::size_t>(k)]);
      }
      decel = lowest < -cfg_.kin_descent_mps && uz - lowest > cfg_.kin_rise_mps;
    }
    decel_left_[c] = decel ? cfg_.kin_hold_ticks : std::max(decel_left_[c] - 1, 0);
    if (speed < cfg_.kin_speed_mps || decel_left_[c] > 0) {
      touch |= 1U << static_cast<std::uint32_t>(c);
    }
  }
  // One head for every contact: a contact's history is read only once
  // uz_count_ has seen `window` writes since it was cleared, by which time
  // every slot holds one of them.
  uz_head_ = (uz_head_ + 1) % window;
  return touch;
}

bool ResidualContactObserver::Solve(const rtc_urdf_bridge::PinocchioCache& m) noexcept {
  const std::span<const double> r = momentum_.residual();
  const auto nr = static_cast<Eigen::Index>(rows_.size());
  const auto n = static_cast<Eigen::Index>(kWrench * static_cast<int>(contacts_));
  // W A, one scalar at a time (no expression temporaries on this path).
  for (std::size_t c = 0; c < contacts_; ++c) {
    const Eigen::MatrixXd& j = m.contact_frames[c].J;
    for (Eigen::Index i = 0; i < nr; ++i) {
      const auto col = static_cast<Eigen::Index>(rows_[static_cast<std::size_t>(i)]);
      const double w = row_weight_[static_cast<std::size_t>(i)];
      for (Eigen::Index k = 0; k < kWrench; ++k) {
        a_(i, static_cast<Eigen::Index>(kWrench * static_cast<int>(c)) + k) = w * j(k, col);
      }
    }
  }
  for (Eigen::Index a = 0; a < n; ++a) {
    double b = 0.0;
    for (Eigen::Index i = 0; i < nr; ++i) {
      const auto row = static_cast<std::size_t>(rows_[static_cast<std::size_t>(i)]);
      b += a_(i, a) * row_weight_[static_cast<std::size_t>(i)] * r[row];
    }
    rhs_(a) = b;
    for (Eigen::Index bcol = a; bcol < n; ++bcol) {
      double s = 0.0;
      for (Eigen::Index i = 0; i < nr; ++i) {
        s += a_(i, a) * a_(i, bcol);
      }
      h_(a, bcol) = s;
      h_(bcol, a) = s;
    }
    h_(a, a) += cfg_.damping * cfg_.damping;
  }
  llt_.compute(h_);
  // A NaN pivot still reports Success: the solution's finiteness is the test.
  if (llt_.info() != Eigen::Success) {
    return false;
  }
  x_ = llt_.solve(rhs_);
  if (!x_.allFinite()) {
    return false;
  }
  for (std::size_t c = 0; c < contacts_; ++c) {
    const auto o = static_cast<Eigen::Index>(kWrench * static_cast<int>(c));
    const Eigen::Vector3d f(x_(o), x_(o + 1), x_(o + 2));
    fz_[c] = m.contact_frames[c].oMf.rotation().col(2).dot(f);
    if (!std::isfinite(fz_[c])) {
      return false;  // a placement the solution was not checked against
    }
  }
  return true;
}

ContactObservation ResidualContactObserver::Update(const ContactObserverInput& in) noexcept {
  if (in.model == nullptr || in.body == nullptr || !in.estimator_ready) {
    return Drop();
  }
  const rtc_urdf_bridge::PinocchioCache& m = *in.model;
  // A new epoch of the state source is a jump in the state: the estimate
  // starts anew on it (this tick is still read).
  if (have_epoch_ && in.state_epoch != epoch_) {
    momentum_.ResetRtState();
    ClearHistory();
    have_sequence_ = false;
  }
  epoch_ = in.state_epoch;
  have_epoch_ = true;
  std::uint64_t steps = 1;
  // Sequence 0 = the source reports none: every tick is a new sample.
  if (have_sequence_ && in.sequence != 0) {
    if (in.sequence == sequence_) {
      return last_;  // the same sample again: not stepped
    }
    if (in.sequence < sequence_ || in.sequence - sequence_ > kMaxSequenceGap) {
      momentum_.ResetRtState();
      ClearHistory();  // the touch window would span the jump
    } else {
      steps = in.sequence - sequence_;
    }
  }
  if (!rtc::IsLaneReadable(*in.body, rtc::StateLane::kEffort, cfg_.body_channels)) {
    return Drop();
  }
  if (m.v.size() != nv_ || m.q.size() != nv_ + 1 || m.M.rows() != nv_ || m.g.size() != nv_ ||
      m.contact_frames.size() < contacts_) {
    return Drop();
  }
  for (Eigen::Index i = 0; i < kBaseRows; ++i) {
    tau_(i) = 0.0;  // no actuator on the base
  }
  for (std::size_t j = 0; j < cfg_.joint_channel.size(); ++j) {
    tau_(kBaseRows + static_cast<Eigen::Index>(j)) =
        in.body->efforts[static_cast<std::size_t>(cfg_.joint_channel[j])];
  }
  p_.noalias() = m.M * m.v;
  pinocchio::computeCoriolisMatrix(*model_, data_, m.q, m.v);
  ctv_.noalias() = data_.C.transpose() * m.v;
  if (!(p_.allFinite() && ctv_.allFinite() && m.g.allFinite() && tau_.allFinite())) {
    return Drop();
  }
  const auto un = static_cast<std::size_t>(nv_);
  momentum_.Update(std::span<const double>(p_.data(), un), std::span<const double>(ctv_.data(), un),
                   std::span<const double>(m.g.data(), un),
                   std::span<const double>(tau_.data(), un), cfg_.dt * static_cast<double>(steps));
  if (!momentum_.valid()) {
    return Drop();
  }
  sequence_ = in.sequence;
  have_sequence_ = in.sequence != 0;
  for (std::size_t c = 0; c < contacts_; ++c) {
    if (!m.contact_frames[c].J.allFinite()) {
      return Drop();
    }
  }
  ContactObservation out;
  out.touch = Touch(m);
  const std::uint32_t all = (1U << static_cast<std::uint32_t>(contacts_)) - 1U;
  if (momentum_.ticks_since_seed() <= static_cast<std::uint32_t>(warmup_ticks_)) {
    // Still rising from zero: no verdict, and the debounce waits with it.
    run_.fill(0);
    loaded_ = 0;
    fz_.fill(kNaN);
    out.warming = all;
    blind_ticks_ = 0;
    last_ = out;
    return out;
  }
  if (!Solve(m)) {
    // No verdict on this tick only: the estimate is the state stream's and
    // stays; the debounce starts over with the next verdict.
    run_.fill(0);
    loaded_ = 0;
    fz_.fill(kNaN);
    out.warming = Blind();
    last_ = out;
    return out;
  }
  blind_ticks_ = 0;
  for (std::size_t c = 0; c < contacts_; ++c) {
    const std::uint32_t bit = 1U << static_cast<std::uint32_t>(c);
    const bool above = fz_[c] > cfg_.threshold_n;
    const bool was = (loaded_ & bit) != 0;
    run_[c] = above == was ? 0 : run_[c] + 1;
    if (run_[c] >= cfg_.confirm_ticks) {
      loaded_ ^= bit;
      run_[c] = 0;
    }
  }
  out.valid = all;
  out.loaded = loaded_;
  last_ = out;
  return out;
}

double ResidualContactObserver::NormalForce(std::size_t c) const noexcept {
  return c < contacts_ ? fz_[c] : kNaN;
}

double ResidualContactObserver::Speed(std::size_t c) const noexcept {
  return c < contacts_ ? speed_[c] : kNaN;
}

double ResidualContactObserver::UpwardSpeed(std::size_t c) const noexcept {
  return c < contacts_ ? uz_now_[c] : kNaN;
}

std::int32_t ResidualContactObserver::SeedTicks() const noexcept {
  if (!momentum_.valid()) {
    return -1;
  }
  return static_cast<std::int32_t>(std::min<std::uint32_t>(
      momentum_.ticks_since_seed(),
      static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max())));
}

}  // namespace integrated_bringup::locomotion
