#include "rtc_mpc/manager/mpc_solution_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace rtc::mpc {

namespace {

// Single-writer counter: a plain load + store, visible to readers on any thread.
void Bump(std::atomic<uint64_t>& c) noexcept {
  c.store(c.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
}

/// Every gain node the plan ships is finite (checked once per plan).
bool GainsFinite(const MPCSolution& s) noexcept {
  const Eigen::Index n = static_cast<Eigen::Index>(s.nu) * s.ndx;
  for (int g = 0; g < s.gain_nodes; ++g) {
    if (!Eigen::Map<const Eigen::VectorXd>(s.K_riccati[static_cast<std::size_t>(g)].data(), n)
             .allFinite()) {
      return false;
    }
    if (s.base_gain &&
        !Eigen::Map<const Eigen::VectorXd>(s.K_base[static_cast<std::size_t>(g)].data(),
                                           Eigen::Index{kFreeFlyerNv} * s.ndx)
             .allFinite()) {
      return false;
    }
    if (s.base_gain) {
      for (const auto& joint : s.base_of_joint_acc[static_cast<std::size_t>(g)]) {
        for (const double a : joint) {
          if (!std::isfinite(a)) {
            return false;
          }
        }
      }
    }
  }
  return true;
}

/// The leading-node residual max and the node of the largest residual; a
/// NaN residual is reported, not skipped (the head is NaN, the node the
/// first NaN one).
void NodeResidualSummary(const MPCSolution& s, double& head, int& node) noexcept {
  head = 0.0;
  node = -1;
  double worst = -1.0;
  bool nan_seen = false;
  const int last = std::min(s.horizon_length, kMaxHorizon);
  for (int k = 0; k <= last; ++k) {
    const double r = s.node_prim_inf[static_cast<std::size_t>(k)];
    if (k < kWbcReferenceHeadNodes) {
      head = std::isnan(r) || std::isnan(head) ? r + head : std::max(head, r);
    }
    if (nan_seen) {
      continue;
    }
    if (std::isnan(r)) {
      nan_seen = true;
      node = k;
    } else if (r > worst) {
      worst = r;
      node = k;
    }
  }
}

}  // namespace

void MPCSolutionManager::Init(const YAML::Node& cfg, const WbLayout& layout,
                              const pinocchio::Model* model) {
  layout_ = layout;
  model_ = model;
  config_valid_ = true;
  const int nq = layout.nq;
  const int nv = layout.nv;
  const int n_contact_vars = layout.n_contact_vars;

  // A layout the factory refused has no dimensions: nothing downstream can
  // be sized, so the manager stays off regardless of the YAML switch.
  enabled_.store(layout.valid() && cfg["enabled"] && cfg["enabled"].as<bool>(),
                 std::memory_order_relaxed);
  if (cfg["max_stale_solutions"]) {
    max_stale_solutions_ = cfg["max_stale_solutions"].as<int>();
    if (max_stale_solutions_ < 1) {
      max_stale_solutions_ = 1;
    }
  }

  for (HeldPlan& h : held_) {
    h.plan.Init(nq, nv, n_contact_vars);
    h.receive_stamp_ns = 0;
    h.gain_installed = false;
  }
  active_ = 0;

  // Riccati block
  const YAML::Node r = cfg["riccati"];
  riccati_enabled_ = !r || !r["enabled"] || r["enabled"].as<bool>();

  // Workspace sized by the layout: the gain has `nu` rows (more than nv on a
  // kinodynamic input) and `ndx` columns. A plan whose dimensions disagree
  // with the layout is refused at acceptance rather than silently dropped.
  riccati_.Init(nv, std::max(layout.nu, 1), std::max(layout.ndx, 1));
  (void)riccati_.SetAccelRows(layout.acc_u_offset, layout.n_acc);

  if (r && r["gain_scale"]) {
    riccati_.SetGainScale(r["gain_scale"].as<double>());
  }
  // The joint rows alone contradict a floating-base plan (BaseFeedbackGain).
  const bool accel_only =
      (r && r["accel_only"]) ? r["accel_only"].as<bool>() : !layout.floating_base();
  if (accel_only && layout.floating_base()) {
    config_valid_ = false;
  }
  riccati_.SetAccelOnly(accel_only);

  if (r && r["max_delta_x_norm"]) {
    riccati_.SetMaxDeltaXNorm(r["max_delta_x_norm"].as<double>());
  }

  // Per-block Δx caps: every block on a floating base, the joint blocks on a
  // fixed one when asked for.
  // (A default-constructed YAML::Node is a defined Null node: test the key.)
  const bool have_blocks = r && r["max_delta_blocks"];
  const YAML::Node blocks = have_blocks ? r["max_delta_blocks"] : YAML::Node{};
  if (have_blocks && !blocks.IsMap()) {
    config_valid_ = false;
  } else if (layout.valid() && (layout.floating_base() || have_blocks)) {
    RiccatiBlockCaps caps{};
    caps.fill(riccati_.MaxDeltaXNorm());
    if (have_blocks) {
      for (const auto& kv : blocks) {
        const std::string name = kv.first.as<std::string>();
        const auto* it = std::find_if(kRiccatiBlockNames.begin(), kRiccatiBlockNames.end(),
                                      [&name](const char* n) { return name == n; });
        const double cap = kv.second.as<double>();
        const auto b = static_cast<std::size_t>(it - kRiccatiBlockNames.begin());
        if (it == kRiccatiBlockNames.end() || !(cap > 0.0) || !std::isfinite(cap) ||
            (IsBaseBlock(static_cast<RiccatiBlock>(b)) && !layout.floating_base())) {
          config_valid_ = false;
        } else {
          caps[b] = cap;
        }
      }
    }
    if (config_valid_ && !riccati_.SetBlockCaps(caps, nv, layout.floating_base())) {
      config_valid_ = false;
    }
  }

  max_policy_age_ns_ = 0;
  if (cfg["max_policy_age_s"]) {
    const double age = cfg["max_policy_age_s"].as<double>();
    if (!(age >= 0.0) || !std::isfinite(age)) {
      config_valid_ = false;
    } else {
      max_policy_age_ns_ = static_cast<int64_t>(std::llround(age * 1e9));
    }
  }
  if (!config_valid_) {
    enabled_.store(false, std::memory_order_relaxed);
  }

  dx_.setZero(std::max(layout.ndx, 1));
  u_fb_.setZero(std::max({layout.nu, nv, 1}));
  fb_base_.setZero();
  sample_ = WbcReference{};
  stale_count_ = 0;
  has_ever_received_solution_ = false;
  state_sequence_ = 0;
  plan_counter_ = 0;
  epoch_rejections_.store(0, std::memory_order_relaxed);
  state_epoch_rejections_.store(0, std::memory_order_relaxed);
  policy_age_rejections_.store(0, std::memory_order_relaxed);
  dimension_rejections_.store(0, std::memory_order_relaxed);
  gain_node_clamps_.store(0, std::memory_order_relaxed);
  feedback_skips_.store(0, std::memory_order_relaxed);
  superseded_pending_.store(0, std::memory_order_relaxed);
  pending_ = nullptr;
  seen_enable_generation_ = enable_generation_.load(std::memory_order_acquire);
  written_enable_generation_ = seen_enable_generation_;
  first_sequence_after_enable_ = 0;
  first_sequence_of_stand_ = 0;
}

std::uint64_t MPCSolutionManager::PublishSolution(const MPCSolution& sol) noexcept {
  MPCSolution& slot = solution_buffer_.StartWrite();
  std::memcpy(&slot, &sol, sizeof(MPCSolution));
  const std::uint64_t plan_id = ++plan_counter_;
  slot.plan_id = plan_id;
  solution_buffer_.FinishWrite();

  // Timing probe — record the just-published solve_duration into the
  // bounded ring. Lock-free: only this (MPC) thread writes the working copy,
  // and the SeqLock store never waits on the non-RT GetSolveStats reader.
  SolveStatsRing& w = solve_stats_work_;
  w.ring[w.next] = sol.solve_duration_ns;
  w.next = static_cast<std::uint32_t>((w.next + 1) % kSolveStatsWindow);
  if (w.filled < kSolveStatsWindow) {
    ++w.filled;
  }
  ++w.total;
  w.last = sol.solve_duration_ns;
  solve_stats_lock_.Store(w);

  // Per-tick raw-sample stream is owned by MPCThread (producer thread).
  // It pushes one rtc::RtTickTimingPayload per main-loop iteration with
  // t_state_us / t_compute_us / t_publish_us / t_total_us / jitter_us
  // captured around this PublishSolution call.
  return plan_id;
}

MPCSolutionManager::SolveTimingStats MPCSolutionManager::GetSolveStats() const noexcept {
  SolveTimingStats s{};

  // Snapshot through the SeqLock, compute on the copy.
  const SolveStatsRing loaded = solve_stats_lock_.Load();
  s.count = loaded.total;
  s.last_ns = loaded.last;
  const std::uint32_t window = loaded.filled;
  std::array<std::uint64_t, kSolveStatsWindow> snap = loaded.ring;

  s.window = window;
  if (window == 0) {
    return s;
  }

  std::sort(snap.begin(), snap.begin() + window);
  s.min_ns = snap.front();
  s.max_ns = snap[window - 1];

  // Sum for mean. Overflow unlikely (256 samples × ~1e9 ns = ~2.56e11 fits
  // well inside uint64).
  std::uint64_t sum = 0;
  for (std::size_t i = 0; i < window; ++i) {
    sum += snap[i];
  }
  s.mean_ns = static_cast<double>(sum) / static_cast<double>(window);

  // Rank-based percentile. For small windows p99 may coincide with max;
  // callers should read `window` to judge sample adequacy.
  const auto rank_for = [window](double q) -> std::size_t {
    const double r = q * static_cast<double>(window - 1);
    const std::size_t idx = static_cast<std::size_t>(r + 0.5);
    return idx < window ? idx : window - 1;
  };
  s.p50_ns = snap[rank_for(0.50)];
  s.p99_ns = snap[rank_for(0.99)];
  return s;
}

void MPCSolutionManager::ResetSolveStats() noexcept {
  solve_stats_work_ = SolveStatsRing{};
  solve_stats_lock_.Store(solve_stats_work_);
}

MPCStateSnapshot MPCSolutionManager::ReadState() const noexcept {
  return state_lock_.Load();
}

void MPCSolutionManager::WriteState(const Eigen::Ref<const Eigen::VectorXd>& q,
                                    const Eigen::Ref<const Eigen::VectorXd>& v,
                                    uint64_t timestamp_ns, uint64_t source_sequence) noexcept {
  MPCStateSnapshot snap{};
  const int nq = std::min(static_cast<int>(q.size()), static_cast<int>(kMaxNq));
  const int nv = std::min(static_cast<int>(v.size()), static_cast<int>(kMaxNv));
  for (int i = 0; i < nq; ++i) {
    snap.q[static_cast<std::size_t>(i)] = q(i);
  }
  for (int i = 0; i < nv; ++i) {
    snap.v[static_cast<std::size_t>(i)] = v(i);
  }
  snap.nq = nq;
  snap.nv = nv;
  snap.timestamp_ns = timestamp_ns;
  snap.sequence = ++state_sequence_;
  // The first state written after a re-enable fences off the plans of the
  // states before it.
  const uint64_t generation = enable_generation_.load(std::memory_order_acquire);
  if (generation != written_enable_generation_) {
    written_enable_generation_ = generation;
    first_sequence_after_enable_ = snap.sequence;
  }
  snap.source_sequence = source_sequence;
  snap.model_epoch = model_epoch_.load(std::memory_order_acquire);
  snap.state_epoch = state_epoch_.load(std::memory_order_acquire);
  snap.contact_mask = contact_mask_;
  snap.contacts = contact_facts_;
  snap.valid = true;
  state_lock_.Store(snap);
}

bool MPCSolutionManager::Tick(const Eigen::Ref<const Eigen::VectorXd>& q_curr,
                              const Eigen::Ref<const Eigen::VectorXd>& v_curr, uint64_t now_ns,
                              bool count_stale, WbcReference& out) noexcept {
  out = WbcReference{};
  fb_cap_scale_ = std::numeric_limits<double>::quiet_NaN();
  fb_cap_block_ = -1;
  if (!enabled_.load(std::memory_order_acquire)) {
    return false;
  }
  // Re-enabled since the last call: the held plan predates it (the plans
  // still to come from older states are fenced at acceptance).
  const uint64_t generation = enable_generation_.load(std::memory_order_acquire);
  if (generation != seen_enable_generation_) {
    seen_enable_generation_ = generation;
    DropActivePlan();
  }

  // Try to pick up a newly published solution. One acceptance decision: the
  // plan must be consumable (IsValid), computed against the model and from
  // the state stream the RT side runs now, and laid out like this manager's
  // layout; only an accepted plan touches the interpolator, the gain, the
  // stale counter and the provenance. The plan it replaces is kept as the
  // earlier one (RejectActivePlan).
  const uint32_t model_epoch = model_epoch_.load(std::memory_order_acquire);
  const uint32_t state_epoch = state_epoch_.load(std::memory_order_acquire);
  const MPCSolution* fresh = TakeDuePlan(now_ns);
  bool accepted = false;
  if (fresh != nullptr) {
    if (fresh->model_epoch != model_epoch) {
      Bump(epoch_rejections_);
    } else if (fresh->state_epoch != state_epoch ||
               fresh->observation_sequence < first_sequence_after_enable_ ||
               fresh->observation_sequence < first_sequence_of_stand_) {
      Bump(state_epoch_rejections_);
    } else if (fresh->nq != layout_.nq || fresh->nv != layout_.nv || fresh->ndx != layout_.ndx ||
               fresh->nu != layout_.nu || fresh->gain_nodes < 0 ||
               fresh->gain_nodes > kMaxGainNodes || fresh->nu > kMaxNu || fresh->ndx > kMaxNdx) {
      Bump(dimension_rejections_);
    } else {
      // Node 0 sits at the observation, moved back onto the node grid.
      const int64_t origin = static_cast<int64_t>(fresh->observation_stamp_ns) -
                             static_cast<int64_t>(fresh->horizon_offset_ns);
      const std::size_t next = 1 - active_;
      accepted = held_[next].plan.SetSolutionWithOrigin(*fresh, origin);
      if (accepted) {
        active_ = next;
      }
    }
  }
  if (accepted) {
    HeldPlan& h = held_[active_];
    h.receive_stamp_ns = now_ns;
    // The gains are read in place from the held copy; checked once here.
    const MPCSolution& held = *h.plan.Solution();
    const bool finite = held.gain_nodes > 0 && GainsFinite(held);
    h.base_rows = finite && held.base_gain && layout_.floating_base();
    h.gain_installed = riccati_enabled_ && finite && (h.base_rows || !layout_.floating_base());
    NodeResidualSummary(held, h.prim_inf_head, h.prim_inf_node);
    stale_count_ = 0;
    has_ever_received_solution_ = true;
  } else if (has_ever_received_solution_ && stale_count_ < max_stale_solutions_) {
    ++stale_count_;  // saturates at the threshold
  }

  EvictIfExpired(now_ns, model_epoch, state_epoch);
  if (count_stale && stale_count_ >= max_stale_solutions_) {
    return false;
  }
  return SampleActive(q_curr, v_curr, now_ns, out);
}

namespace {

/// `WbcReference::touch_down_in_s`: one pass over the nodes after the sampled
/// one (at most the horizon), whose mode is `out.contact_mask`. None beyond the
/// horizon.
void FillTouchDowns(const MPCSolution& s, const SampleSpot& spot, WbcReference& out) noexcept {
  out.touch_down_in_s.fill(0.0);
  if (spot.beyond_horizon) {
    return;
  }
  uint32_t seen = out.contact_mask;  // held now, or its touch-down already found
  for (int k = spot.node + 1; k <= s.horizon_length; ++k) {
    const uint32_t down = s.node_mode[static_cast<std::size_t>(k)] & ~seen;
    if (down == 0U) {
      continue;
    }
    const double in_s = static_cast<double>(int64_t{k} * spot.dt_ns - spot.tau_ns) * 1e-9;
    for (std::size_t c = 0; c < out.touch_down_in_s.size(); ++c) {
      if (((down >> c) & 1U) != 0U) {
        out.touch_down_in_s[c] = in_s;
      }
    }
    seen |= down;
  }
}

}  // namespace

bool MPCSolutionManager::SampleActive(const Eigen::Ref<const Eigen::VectorXd>& q_curr,
                                      const Eigen::Ref<const Eigen::VectorXd>& v_curr,
                                      uint64_t now_ns, WbcReference& out) noexcept {
  const HeldPlan& h = ActiveSlot();
  if (!h.plan.HasSolution()) {
    return false;
  }
  const SampleSpot spot =
      h.plan.Sample(static_cast<int64_t>(now_ns), layout_, out.q_ref.data(), out.v_ref.data(),
                    out.a_ref.data(), out.wrench_ref.data(), out.contact_mask);
  // The producer ships finite plans; a non-finite sample still never leaves.
  using ConstMap = Eigen::Map<const Eigen::VectorXd>;
  if (!spot.valid || !ConstMap(out.q_ref.data(), layout_.nq).allFinite() ||
      !ConstMap(out.v_ref.data(), layout_.nv).allFinite() ||
      !ConstMap(out.a_ref.data(), layout_.nv).allFinite() ||
      !ConstMap(out.wrench_ref.data(), layout_.n_contact_vars).allFinite()) {
    out = WbcReference{};
    return false;
  }
  const MPCSolution& s = *h.plan.Solution();
  out.nq = layout_.nq;
  out.nv = layout_.nv;
  out.n_contact_vars = std::min(layout_.n_contact_vars, s.n_contact_vars);
  out.observation_stamp_ns = s.observation_stamp_ns;
  out.observation_sequence = s.observation_sequence;
  out.observation_source_sequence = s.observation_source_sequence;
  out.receive_stamp_ns = h.receive_stamp_ns;
  out.plan_id = s.plan_id;
  out.model_epoch = s.model_epoch;
  out.state_epoch = s.state_epoch;
  out.schedule_id = s.schedule_id;
  out.schedule_epoch = s.schedule_epoch;
  out.schedule_revision = s.schedule_revision;
  out.landing_support_s = s.landing_support_s;
  out.solve_duration_ns = s.solve_duration_ns;
  out.converged = s.converged;
  out.iterations = s.iterations;
  out.prim_inf = s.residuals.prim_inf;
  out.dual_inf = s.residuals.dual_inf;
  out.prim_inf_head = h.prim_inf_head;
  out.prim_inf_node = h.prim_inf_node;
  out.progress = spot.progress;
  out.beyond_horizon = spot.beyond_horizon;
  FillTouchDowns(s, spot, out);

  // Riccati feedback: the gain of the interval the sample reads (K_k maps
  // the node-k state error to the input u_k held over [t_k, t_{k+1}), the
  // interval the feedforward, wrench and mask come from), read in place. On a
  // floating base all of it or none (WbcReference::wrench_fb).
  u_fb_.setZero();
  fb_base_.setZero();
  if (h.base_rows) {  // with the feedback off too: the plan's own joint rows have a share
    out.base_of_joint_acc =
        s.base_of_joint_acc[static_cast<std::size_t>(std::min(spot.node, s.gain_nodes - 1))];
  }
  if (h.gain_installed) {
    // gain_nodes ≤ kMaxGainNodes was checked at acceptance.
    const int last = s.gain_nodes - 1;
    if (spot.node > last) {
      Bump(gain_node_clamps_);
    }
    const int g = std::min(spot.node, last);
    riccati_.UseGain(s.K_riccati[static_cast<std::size_t>(g)].data(), s.nu, s.ndx);
    const Eigen::Map<const Eigen::VectorXd> q_ref(out.q_ref.data(), layout_.nq);
    const Eigen::Map<const Eigen::VectorXd> v_ref(out.v_ref.data(), layout_.nv);
    bool fed_back = false;
    if (!layout_.floating_base()) {
      fed_back = q_curr.allFinite() && v_curr.allFinite();
      riccati_.Compute(q_curr, v_curr, q_ref, v_ref, u_fb_);
    } else if (model_ != nullptr && s.node_mode[static_cast<std::size_t>(g)] == out.contact_mask &&
               layout_.StateDifference(*model_, q_ref, v_ref, q_curr, v_curr, dx_)) {
      fed_back = riccati_.ComputeFromDelta(dx_, u_fb_);
      if (fed_back) {
        using BaseGainMap =
            Eigen::Map<const Eigen::Matrix<double, kFreeFlyerNv, Eigen::Dynamic, Eigen::RowMajor>>;
        const BaseGainMap K_b(s.K_base[static_cast<std::size_t>(g)].data(), kFreeFlyerNv, s.ndx);
        fb_base_.noalias() = K_b * dx_;
        fb_base_ *= riccati_.LastScale();
      }
    }
    if (!fed_back) {
      Bump(feedback_skips_);
    } else if (riccati_.HasGain()) {
      fb_cap_scale_ = riccati_.LastCapScale();
      fb_cap_block_ = riccati_.LastCapBlock();
    }
  } else if (riccati_enabled_ && layout_.floating_base() && s.gain_nodes > 0 && !s.base_gain) {
    Bump(feedback_skips_);
  }
  out.valid = true;
  return true;
}

bool MPCSolutionManager::SampleReference(const Eigen::Ref<const Eigen::VectorXd>& q_curr,
                                         const Eigen::Ref<const Eigen::VectorXd>& v_curr,
                                         uint64_t now_ns, WbcReference& out) noexcept {
  if (!Tick(q_curr, v_curr, now_ns, false, out)) {
    return false;
  }
  FillFeedbackRows(out);
  return true;
}

void MPCSolutionManager::FillFeedbackRows(WbcReference& out) const noexcept {
  // The acceleration rows of the feedback, at their tangent entries.
  const int row0 = riccati_.AccelOnly() ? 0 : layout_.acc_u_offset;
  const int n = std::min(layout_.n_acc, layout_.nv - layout_.n_base_v);
  for (int i = 0; i < n; ++i) {
    out.u_fb_acc[static_cast<std::size_t>(layout_.n_base_v + i)] = u_fb_[row0 + i];
  }
  if (!layout_.floating_base()) {
    return;
  }
  for (int i = 0; i < kFreeFlyerNv; ++i) {
    out.u_fb_acc[static_cast<std::size_t>(i)] = fb_base_[i];
  }
  // The wrench rows of the contacts the plan holds: K_base left the others out.
  const int nw = std::min(layout_.n_wrench_u, kMaxContactVars);
  for (int i = 0; i < nw; ++i) {
    out.wrench_fb[static_cast<std::size_t>(i)] = u_fb_[i];
  }
  for (int c = 0; c < layout_.n_contacts; ++c) {
    if (((out.contact_mask >> c) & 1U) != 0U) {
      continue;
    }
    const auto cc = static_cast<std::size_t>(c);
    const int first = layout_.contact_u_offset[cc];
    for (int i = first; i < std::min(nw, first + layout_.contact_dim[cc]); ++i) {
      out.wrench_fb[static_cast<std::size_t>(i)] = 0.0;
    }
  }
}

bool MPCSolutionManager::RejectActivePlan(const Eigen::Ref<const Eigen::VectorXd>& q_curr,
                                          const Eigen::Ref<const Eigen::VectorXd>& v_curr,
                                          uint64_t now_ns, WbcReference& out) noexcept {
  out = WbcReference{};
  if (!enabled_.load(std::memory_order_acquire)) {
    return false;
  }
  const std::size_t earlier = 1 - active_;
  if (!held_[earlier].plan.HasSolution()) {
    return false;
  }
  // The refused plan is forgotten: a second refusal finds no earlier plan.
  held_[active_].plan.Clear();
  held_[active_].receive_stamp_ns = 0;
  active_ = earlier;
  EvictIfExpired(now_ns, model_epoch_.load(std::memory_order_acquire),
                 state_epoch_.load(std::memory_order_acquire));
  if (!SampleActive(q_curr, v_curr, now_ns, out)) {
    return false;
  }
  FillFeedbackRows(out);
  return true;
}

bool MPCSolutionManager::ComputeReference(const Eigen::Ref<const Eigen::VectorXd>& q_curr,
                                          const Eigen::Ref<const Eigen::VectorXd>& v_curr,
                                          uint64_t now_ns, Eigen::Ref<Eigen::VectorXd> q_ref,
                                          Eigen::Ref<Eigen::VectorXd> v_ref,
                                          Eigen::Ref<Eigen::VectorXd> a_ff,
                                          Eigen::Ref<Eigen::VectorXd> lambda_ref,
                                          Eigen::Ref<Eigen::VectorXd> u_fb,
                                          InterpMeta& meta_out) noexcept {
  meta_out.valid = false;
  meta_out.beyond_horizon = false;
  meta_out.progress = 0.0;
  u_fb.setZero();
  if (!Tick(q_curr, v_curr, now_ns, true, sample_)) {
    return false;
  }
  const auto copy = [](const double* src, Eigen::Ref<Eigen::VectorXd> dst, int n) {
    const int m = std::min(n, static_cast<int>(dst.size()));
    dst.head(m) = Eigen::Map<const Eigen::VectorXd>(src, m);
  };
  copy(sample_.q_ref.data(), q_ref, sample_.nq);
  copy(sample_.v_ref.data(), v_ref, sample_.nv);
  copy(sample_.a_ref.data(), a_ff, sample_.nv);
  copy(sample_.wrench_ref.data(), lambda_ref, sample_.n_contact_vars);
  if (layout_.floating_base()) {
    FillFeedbackRows(sample_);
    copy(sample_.u_fb_acc.data(), u_fb, sample_.nv);
    const int nl = std::min(sample_.n_contact_vars, static_cast<int>(lambda_ref.size()));
    lambda_ref.head(nl) += Eigen::Map<const Eigen::VectorXd>(sample_.wrench_fb.data(), nl);
  } else {
    const int n_fb = std::min(static_cast<int>(u_fb.size()), static_cast<int>(u_fb_.size()));
    u_fb.head(n_fb) = u_fb_.head(n_fb);
  }
  meta_out.valid = true;
  meta_out.beyond_horizon = sample_.beyond_horizon;
  meta_out.progress = sample_.progress;
  return true;
}

void MPCSolutionManager::DropActivePlan() noexcept {
  for (HeldPlan& h : held_) {
    h.plan.Clear();
    h.receive_stamp_ns = 0;
  }
  pending_ = nullptr;
}

const MPCSolution* MPCSolutionManager::TakeDuePlan(uint64_t now_ns) noexcept {
  // Due: the consumer's clock has reached observation + delay. A stamp ahead
  // of the clock (a negative age) is due at once — the age rules judge it.
  const auto due = [this, now_ns](const MPCSolution& s) {
    const int64_t age_ns =
        static_cast<int64_t>(now_ns) - static_cast<int64_t>(s.observation_stamp_ns);
    return age_ns < 0 || age_ns >= delivery_delay_ns_;
  };
  if (pending_ != nullptr) {
    if (!due(*pending_)) {
      return nullptr;
    }
    if (solution_buffer_.HasNewData()) {
      Bump(superseded_pending_);  // the producer ran ahead of the delivery
    }
    const MPCSolution* ready = pending_;
    pending_ = nullptr;
    return ready;
  }
  const MPCSolution* fresh = solution_buffer_.TryAcquireLatest();
  if (fresh != nullptr && delivery_delay_ns_ > 0 && !due(*fresh)) {
    pending_ = fresh;  // the reading slot stays ours until the next acquire
    return nullptr;
  }
  return fresh;
}

void MPCSolutionManager::EvictIfExpired(uint64_t now_ns, uint32_t model_epoch,
                                        uint32_t state_epoch) noexcept {
  const MPCSolution* s = ActiveSolution();
  if (s == nullptr) {
    return;
  }
  if (s->model_epoch != model_epoch) {
    Bump(epoch_rejections_);
    DropActivePlan();
    return;
  }
  if (s->state_epoch != state_epoch || s->observation_sequence < first_sequence_of_stand_) {
    Bump(state_epoch_rejections_);
    DropActivePlan();
    return;
  }
  // Integer age: the two stamps are in one clock, so a stamp ahead of `now`
  // by more than the cap means that clock went back.
  const int64_t age_ns =
      static_cast<int64_t>(now_ns) - static_cast<int64_t>(s->observation_stamp_ns);
  const double cap_ns = static_cast<double>(s->horizon_length + 1) * s->dt_node * 1e9;
  if (std::abs(static_cast<double>(age_ns)) > cap_ns ||
      (max_policy_age_ns_ > 0 && age_ns > max_policy_age_ns_)) {
    Bump(policy_age_rejections_);
    DropActivePlan();
  }
}

}  // namespace rtc::mpc
