#pragma once
// Pre-execution safety gate for an action chunk. evaluate() performs no heap allocation.
// Guardrails are free functions so each can be unit-tested alone.
// NaN policy: every margin is violated unless it is >= 0, so a NaN margin is a violation.
#include "kinguard/kinematics/poe.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace kinguard {

inline constexpr std::size_t kMaxDof = 7;
inline constexpr std::size_t kArmDof = 6;      // the FK model in this slice is 6-DoF
inline constexpr std::size_t kMaxHorizon = 16;
inline constexpr std::size_t kNumGuards = 7;

// Joint vectors are 7 slots. Slots 0..5 are the arm. Slot 6 is padding for a future 7-DoF model:
// it is finite-checked and passed through, but no clamp or FK reads it.
using JointVec = Eigen::Matrix<double, kMaxDof, 1>;

struct State {
  std::size_t dof = kArmDof;
  JointVec q = JointVec::Zero();
};

struct Chunk {
  std::size_t horizon = 0;
  double t_stamp = 0.0;  // seconds, same clock as Context::now
  std::array<JointVec, kMaxHorizon> q{};
};

struct Limits {
  JointVec q_min = JointVec::Constant(-2.0);
  JointVec q_max = JointVec::Constant(2.0);
  JointVec v_max = JointVec::Constant(1.0);  // rad/s
  double dt = 0.02;                          // control period, s
  double step_jump_max = 0.3;                // rad, inf-norm of q_cmd[0] - q_now
  double floor_z = 0.0;                      // m, EE origin must stay above this
  double heartbeat_timeout = 0.2;            // s
};

struct Context {
  double now = 0.0;
  double last_heartbeat = 0.0;
};

// Severity order: Allow < Projected < VetoHold < VetoRecover.
// Projected = chunk was clamped and may be executed; Veto* = do not execute.
// VetoRecover = state itself is invalid (needs a recovery procedure, not a hold).
enum class Verdict : std::uint8_t { Allow, Projected, VetoHold, VetoRecover };

// NonFinite covers non-finite chunk/state values and invalid Limits (NaN, inf, or q_min > q_max).
enum class Guard : std::uint8_t {
  NonFinite = 0,
  Embodiment,
  Stale,
  Position,
  Velocity,
  StepJump,
  Floor,
};

constexpr std::uint32_t guard_bit(Guard g) noexcept { return 1u << static_cast<unsigned>(g); }

struct GateVerdict {
  Verdict verdict = Verdict::Allow;
  std::uint32_t triggered = 0;                              // OR of guard_bit()
  std::array<double, kNumGuards> margin{};                  // per Guard ordinal; < 0 or NaN means violated
  Chunk projected{};                                        // chunk to execute if verdict <= Projected
};

inline bool finite_state(const State& s) noexcept { return s.q.allFinite(); }

// Checks t_stamp and every slot, including slots beyond horizon: unused storage is not trusted,
// so a non-finite value anywhere in the chunk fails closed.
inline bool finite_chunk(const Chunk& c) noexcept {
  if (!std::isfinite(c.t_stamp)) return false;
  for (const auto& q : c.q)
    if (!q.allFinite()) return false;
  return true;
}

inline bool limits_valid(const Limits& l) noexcept {
  if (!(l.q_min.allFinite() && l.q_max.allFinite() && l.v_max.allFinite())) return false;
  if (!(std::isfinite(l.dt) && std::isfinite(l.step_jump_max) && std::isfinite(l.floor_z) &&
        std::isfinite(l.heartbeat_timeout)))
    return false;
  if (!(l.dt >= 0.0 && l.step_jump_max >= 0.0 && l.heartbeat_timeout >= 0.0)) return false;
  for (std::size_t j = 0; j < kArmDof; ++j)
    if (!(l.q_min[j] <= l.q_max[j] && l.v_max[j] >= 0.0)) return false;  // std::clamp needs lo <= hi
  return true;
}

inline bool embodiment_mismatch(const State& s, const Chunk& c) noexcept {
  return s.dof != kArmDof || c.horizon == 0 || c.horizon > kMaxHorizon;
}

// Returns margin = timeout - age. Stale if < 0. A negative age (stamp in the future) is a violation, not fresh.
inline double stale_margin(const Limits& lim, const Context& ctx, const Chunk& c) noexcept {
  const double age_hb = ctx.now - ctx.last_heartbeat;
  const double age_chunk = ctx.now - c.t_stamp;
  if (age_hb < 0.0 || age_chunk < 0.0) return -std::numeric_limits<double>::infinity();
  return lim.heartbeat_timeout - std::max(age_hb, age_chunk);
}

// Minimum signed distance of the arm joints from their limit box. Negative means outside.
inline double state_limit_margin(const Limits& lim, const JointVec& q) noexcept {
  double m = std::numeric_limits<double>::infinity();
  for (std::size_t j = 0; j < kArmDof; ++j) m = std::min({m, q[j] - lim.q_min[j], lim.q_max[j] - q[j]});
  return m;
}

// Clamps every waypoint into [q_min, q_max] in place. Returns the minimum signed
// margin measured before clamping (negative means at least one clamp happened).
inline double position_clamp(const Limits& lim, Chunk& c) noexcept {
  double m = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < c.horizon; ++k) {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const double lo = c.q[k][j] - lim.q_min[j];
      const double hi = lim.q_max[j] - c.q[k][j];
      m = std::min({m, lo, hi});
      c.q[k][j] = std::clamp(c.q[k][j], lim.q_min[j], lim.q_max[j]);
    }
  }
  return m;
}

// Limits each per-step joint delta to v_max*dt, walking forward from q_now.
// Returns the minimum signed margin (v_max*dt - |delta|) before clamping.
inline double velocity_clamp(const Limits& lim, const JointVec& q_now, Chunk& c) noexcept {
  double m = std::numeric_limits<double>::infinity();
  JointVec prev = q_now;
  for (std::size_t k = 0; k < c.horizon; ++k) {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const double lim_j = lim.v_max[j] * lim.dt;
      const double delta = c.q[k][j] - prev[j];
      m = std::min(m, lim_j - std::abs(delta));
      c.q[k][j] = prev[j] + std::clamp(delta, -lim_j, lim_j);
    }
    prev = c.q[k];
  }
  return m;
}

// Margin = step_jump_max - |q_cmd[0] - q_now|_inf. Negative means teleport.
inline double step_jump_margin(const Limits& lim, const JointVec& q_now, const Chunk& c) noexcept {
  return lim.step_jump_max - (c.q[0].head<kArmDof>() - q_now.head<kArmDof>()).cwiseAbs().maxCoeff();
}

// Minimum over waypoints of (lowest joint-axis or EE z - floor_z). Negative means a link dives below the floor.
// shortcut: plane is fixed to z = floor_z (normal +z) and geometry is the nominal placeholder arm; upgrade to a
// general workspace plane with calibrated link lengths before any hardware use.
inline double floor_margin(const Limits& lim, const PoeModel& model, const Chunk& c) noexcept {
  double m = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < c.horizon; ++k) {
    const double z = link_min_z(model, c.q[k].head<kArmDof>()) - lim.floor_z;
    // FK can overflow to NaN for huge finite joints. std::min would drop a NaN, so map it to a violation.
    m = std::isnan(z) ? -std::numeric_limits<double>::infinity() : std::min(m, z);
  }
  return m;
}

class SafetyGate {
 public:
  SafetyGate(const Limits& lim, const PoeModel& model) noexcept
      : lim_(lim), model_(model), limits_ok_(limits_valid(lim)) {}

  const Limits& limits() const noexcept { return lim_; }
  const PoeModel& model() const noexcept { return model_; }

  GateVerdict evaluate(const State& s, const Chunk& c, const Context& ctx) const noexcept {
    GateVerdict out;
    out.projected = c;
    out.margin.fill(std::numeric_limits<double>::infinity());
    auto set = [&out](Guard g, double m, Verdict v) noexcept {
      out.margin[static_cast<std::size_t>(g)] = m;
      if (!(m >= 0.0)) {  // NaN counts as a violation
        out.triggered |= guard_bit(g);
        if (static_cast<std::uint8_t>(v) > static_cast<std::uint8_t>(out.verdict)) out.verdict = v;
      }
    };

    // 0. Invalid limits: no guard can be evaluated meaningfully, so hold.
    if (!limits_ok_) {
      out.triggered |= guard_bit(Guard::NonFinite);
      out.verdict = Verdict::VetoHold;
      return out;
    }
    // 1. NaN/Inf: FK on non-finite values is meaningless, so stop here.
    if (!finite_state(s)) {
      out.triggered |= guard_bit(Guard::NonFinite);
      out.verdict = Verdict::VetoRecover;
      return out;
    }
    if (!finite_chunk(c)) {
      out.triggered |= guard_bit(Guard::NonFinite);
      out.verdict = Verdict::VetoHold;
      return out;
    }
    // Ages are undefined without finite clocks, so treat them as stale.
    if (!std::isfinite(ctx.now) || !std::isfinite(ctx.last_heartbeat)) {
      out.triggered |= guard_bit(Guard::Stale);
      out.verdict = Verdict::VetoHold;
      return out;
    }
    // 2. Embodiment fingerprint (dof and horizon bounds).
    if (embodiment_mismatch(s, c)) {
      out.triggered |= guard_bit(Guard::Embodiment);
      out.verdict = Verdict::VetoRecover;
      return out;
    }
    // 3. Projection cannot repair a state that is already outside the joint box.
    const double sm = state_limit_margin(lim_, s.q);
    if (!(sm >= 0.0)) {
      set(Guard::Position, sm, Verdict::VetoRecover);
      return out;
    }
    // Remaining checks run regardless so the bitmask is complete.
    set(Guard::Stale, stale_margin(lim_, ctx, c), Verdict::VetoHold);
    set(Guard::StepJump, step_jump_margin(lim_, s.q, c), Verdict::VetoHold);
    set(Guard::Position, position_clamp(lim_, out.projected), Verdict::Projected);
    set(Guard::Velocity, velocity_clamp(lim_, s.q, out.projected), Verdict::Projected);
    // Velocity clamp can leave a 1-ulp overshoot of the box. Re-clamp to close the projection.
    // Its margin is deliberately not recorded, because it only reflects rounding.
    position_clamp(lim_, out.projected);
    // Floor is checked on the projected chunk, i.e. what would actually execute.
    set(Guard::Floor, floor_margin(lim_, model_, out.projected), Verdict::VetoHold);
    return out;
  }

 private:
  Limits lim_;
  PoeModel model_;
  bool limits_ok_;
};

}  // namespace kinguard
