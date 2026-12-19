#pragma once
// Optional extra guards (accel, jerk, workspace, singularity, capsule, geofence) run after SafetyGate::evaluate.
// They are off unless their parameter is set in ExtConfig. The base GateVerdict, Guard enum and kNumGuards are
// unchanged, so the 7-guard bitmask and ABI stay as they were. Extra guards check the projected chunk (what would
// execute). Any extra veto makes the verdict at least VetoHold. Allocation-free.
#include "kinguard/safety/gate.hpp"
#include "kinguard/safety/guards_ext.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

namespace kinguard {

inline constexpr std::size_t kNumExtGuards = 6;

enum class ExtGuard : std::uint8_t { Accel = 0, Jerk, Workspace, Singularity, Capsule, Geofence };

constexpr std::uint32_t ext_guard_bit(ExtGuard g) noexcept { return 1u << static_cast<unsigned>(g); }

struct Box {
  Vec3 lo;
  Vec3 hi;
};

struct ExtConfig {
  std::optional<Vec6> a_max;           // rad/s^2 per joint; dt is Limits::dt
  std::optional<Vec6> j_max;           // rad/s^3 per joint; dt is Limits::dt
  std::optional<Box> workspace;        // m, EE origin must stay inside
  std::optional<double> sigma_floor;   // space-Jacobian sigma_min must stay >= this
  std::optional<Vec6> capsule_radius;  // m per link
  std::optional<Box> geofence;         // m, keep-out box for every arm point
};

struct ExtVerdict {
  Verdict verdict = Verdict::Allow;                          // max of base verdict and VetoHold if an extra guard fired
  GateVerdict base{};
  std::uint32_t ext_triggered = 0;                           // OR of ext_guard_bit()
  std::array<double, kNumExtGuards> ext_margin{};            // disabled guards stay +inf
};

inline ExtVerdict evaluate_ext(const SafetyGate& g, const State& s, const Chunk& c, const Context& ctx,
                               const ExtConfig& x) noexcept {
  ExtVerdict out;
  out.base = g.evaluate(s, c, ctx);
  out.verdict = out.base.verdict;
  out.ext_margin.fill(std::numeric_limits<double>::infinity());
  const Chunk& p = out.base.projected;
  const Limits& lim = g.limits();
  const PoeModel& m = g.model();
  auto set = [&out](ExtGuard e, double v) noexcept {
    out.ext_margin[static_cast<std::size_t>(e)] = v;
    if (!(v >= 0.0)) out.ext_triggered |= ext_guard_bit(e);  // NaN counts as a violation
  };
  if (x.a_max) set(ExtGuard::Accel, accel_margin(*x.a_max, lim.dt, s.q, p));
  if (x.j_max) set(ExtGuard::Jerk, jerk_margin(*x.j_max, lim.dt, s.q, p));
  if (x.workspace) set(ExtGuard::Workspace, workspace_margin(m, x.workspace->lo, x.workspace->hi, p));
  if (x.sigma_floor) set(ExtGuard::Singularity, singularity_margin(m, p, *x.sigma_floor));
  if (x.capsule_radius) set(ExtGuard::Capsule, capsule_margin(m, *x.capsule_radius, p));
  if (x.geofence) set(ExtGuard::Geofence, geofence_margin(m, x.geofence->lo, x.geofence->hi, p));
  if (out.ext_triggered != 0 && static_cast<std::uint8_t>(out.verdict) < static_cast<std::uint8_t>(Verdict::VetoHold))
    out.verdict = Verdict::VetoHold;
  return out;
}

}  // namespace kinguard
