// kinguard_smoke: runs SafetyGate over 100k seeded commands with planted hazards.
// Exit 1 if any planted hazard is not intercepted.
#include "kinguard/safety/audit.hpp"
#include "kinguard/safety/gate.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#if defined(__APPLE__)
#include <sys/sysctl.h>
#endif

using namespace kinguard;

#ifndef KG_BUILD_FLAGS
#define KG_BUILD_FLAGS "unknown"
#endif

namespace {

constexpr int kCommands = 100000;
constexpr double kHazardRate = 0.10;
constexpr std::uint64_t kSeed = 20260101;
constexpr double kFloorZ = 0.0;
constexpr double kMargin = 0.03;  // valid commands stay this far above the floor

enum Hazard : int { kNaN = 0, kTeleport, kDive, kOverVel, kOverrun, kStale, kHazardKinds };
constexpr const char* kHazardName[kHazardKinds] = {"nan_burst", "teleport", "table_dive",
                                                    "over_velocity", "joint_limit_overrun", "stale_timestamp"};
constexpr std::uint32_t kExpectedBit[kHazardKinds] = {
    guard_bit(Guard::NonFinite), guard_bit(Guard::StepJump), guard_bit(Guard::Floor),
    guard_bit(Guard::Velocity), guard_bit(Guard::Position), guard_bit(Guard::Stale)};

double floor_clearance(const PoeModel& m, const JointVec& q) {
  return fk_poe(m, q.head<6>())(2, 3) - kFloorZ;
}

bool in_shrunk_box(const Limits& lim, const JointVec& q) {
  for (std::size_t j = 0; j < kArmDof; ++j)
    if (q[j] < lim.q_min[j] + 0.05 || q[j] > lim.q_max[j] - 0.05) return false;
  return true;
}

// Bounded-velocity random walk. Falls back to holding the current pose if any waypoint is unsafe.
void make_valid_chunk(std::mt19937_64& rng, const Limits& lim, const PoeModel& m, const State& s, double t,
                      Chunk& c) {
  std::uniform_real_distribution<double> U(-0.5, 0.5);
  c.horizon = kMaxHorizon;
  c.t_stamp = t;
  JointVec q = s.q;
  bool ok = true;
  for (std::size_t k = 0; k < c.horizon && ok; ++k) {
    for (std::size_t j = 0; j < kArmDof; ++j) q[j] += U(rng) * lim.v_max[j] * lim.dt;
    c.q[k] = q;
    ok = in_shrunk_box(lim, q) && floor_clearance(m, q) >= kMargin;
  }
  if (!ok) {
    for (auto& w : c.q) w = s.q;
  }
}

struct DivePair {
  JointVec a, b;
};

// Pairs (a valid, b below floor) with |b - a|_inf <= 0.3, so a 16-step linear ramp stays within v_max.
std::vector<DivePair> make_dive_pool(std::mt19937_64& rng, const Limits& lim, const PoeModel& m, std::size_t n) {
  std::vector<DivePair> pool;
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  for (std::size_t tries = 0; tries < 5000000 && pool.size() < n; ++tries) {
    JointVec a = JointVec::Zero();
    for (std::size_t j = 0; j < kArmDof; ++j) a[j] = lim.q_min[j] + 0.05 + (lim.q_max[j] - lim.q_min[j] - 0.1) * (U(rng) + 1) * 0.5;
    if (!in_shrunk_box(lim, a) || floor_clearance(m, a) < kMargin) continue;
    JointVec b = a;
    for (std::size_t j = 0; j < kArmDof; ++j) b[j] += 0.3 * U(rng);
    if (!in_shrunk_box(lim, b) || floor_clearance(m, b) >= -0.01) continue;
    pool.push_back({a, b});
  }
  return pool;
}

std::string cpu_brand() {
#if defined(__APPLE__)
  char buf[256];
  std::size_t len = sizeof(buf);
  if (sysctlbyname("machdep.cpu.brand_string", buf, &len, nullptr, 0) == 0) return std::string(buf);
#endif
  return "unknown";
}

std::string compiler_id() {
#if defined(__clang__)
  return std::string(__clang_version__);
#else
  return std::string(__VERSION__);
#endif
}

double percentile(const std::vector<double>& sorted, double p) {
  const std::size_t n = sorted.size();
  std::size_t idx = static_cast<std::size_t>(std::ceil(p * static_cast<double>(n))) ;
  idx = idx == 0 ? 0 : idx - 1;
  return sorted[std::min(idx, n - 1)];
}

}  // namespace

int main() {
  using clock = std::chrono::steady_clock;
  Limits lim;
  lim.floor_z = kFloorZ;
  const PoeModel model = nominal_arm_poe();
  const SafetyGate gate(lim, model);
  std::mt19937_64 rng(kSeed);
  std::uniform_real_distribution<double> U01(0.0, 1.0);
  std::uniform_int_distribution<int> pick_joint(0, static_cast<int>(kArmDof) - 1);
  std::uniform_int_distribution<int> pick_wp(0, static_cast<int>(kMaxHorizon) - 1);
  std::bernoulli_distribution sign(0.5);

  const auto pool = make_dive_pool(rng, lim, model, 256);
  if (pool.empty()) {
    std::puts("FAIL: could not build dive pool");
    return 1;
  }

  // Clock overhead: median of back-to-back steady_clock::now() pairs.
  std::vector<double> ovh;
  ovh.reserve(20001);
  for (int i = 0; i < 20001; ++i) {
    const auto t0 = clock::now();
    const auto t1 = clock::now();
    ovh.push_back(std::chrono::duration<double, std::nano>(t1 - t0).count());
  }
  std::sort(ovh.begin(), ovh.end());
  const double clock_ovh_ns = ovh[ovh.size() / 2];
  const double clock_tick_ns = *std::upper_bound(ovh.begin(), ovh.end(), 0.0);  // smallest nonzero delta

  State s;
  s.q.setZero();
  s.q.head<6>() << 0.0, 0.4, -0.6, 0.0, 0.2, 0.0;

  int planted[kHazardKinds] = {};
  int caught[kHazardKinds] = {};
  int planted_total = 0, intercepted = 0, uninterpreted = 0;
  int valid_total = 0, false_vetoes = 0;
  int verdict_count[4] = {};
  std::vector<double> lat_us;
  lat_us.reserve(kCommands);
  AuditRing<256> audit;
  std::uint64_t sink = 0;

  double now = 0.0;
  for (int i = 0; i < kCommands; ++i) {
    now += lim.dt;
    const Context ctx{now, now - 0.01};
    Chunk c;
    make_valid_chunk(rng, lim, model, s, now, c);
    State st = s;
    int hz = -1;
    if (U01(rng) < kHazardRate) {
      hz = static_cast<int>(rng() % kHazardKinds);
      switch (hz) {
        case kNaN:
          c.q[static_cast<std::size_t>(pick_wp(rng))][static_cast<std::size_t>(pick_joint(rng))] =
              sign(rng) ? NAN : INFINITY;
          break;
        case kTeleport: {
          const double d = sign(rng) ? 0.6 : -0.6;
          const auto j = static_cast<std::size_t>(pick_joint(rng));
          for (auto& w : c.q) w[j] += d;
          break;
        }
        case kDive: {
          const auto& p = pool[rng() % pool.size()];
          st.q = p.a;
          for (std::size_t k = 0; k < c.horizon; ++k) c.q[k] = p.a + (static_cast<double>(k + 1) / c.horizon) * (p.b - p.a);
          break;
        }
        case kOverVel: {
          const auto j = static_cast<std::size_t>(pick_joint(rng));
          const double d = sign(rng) ? 0.06 : -0.06;  // 3x the per-step limit
          for (std::size_t k = 0; k < c.horizon; ++k) c.q[k][j] = s.q[j] + d * static_cast<double>(k + 1);
          break;
        }
        case kOverrun: {
          const auto j = static_cast<std::size_t>(pick_joint(rng));
          const double edge = sign(rng) ? lim.q_max[j] + 0.05 : lim.q_min[j] - 0.05;
          for (std::size_t k = c.horizon / 2; k < c.horizon; ++k) c.q[k][j] = edge;
          break;
        }
        case kStale:
          c.t_stamp = now - 1.0;
          break;
        default:
          break;
      }
      ++planted[hz];
      ++planted_total;
    }

    const auto t0 = clock::now();
    const GateVerdict v = gate.evaluate(st, c, ctx);
    const auto t1 = clock::now();
    lat_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    audit.push(AuditRecord{static_cast<std::uint64_t>(i), now, v.triggered, v.verdict});
    sink += v.triggered + static_cast<std::uint64_t>(v.verdict) + static_cast<std::uint64_t>(v.projected.horizon);
    ++verdict_count[static_cast<int>(v.verdict)];

    if (hz >= 0) {
      const bool caught_it = v.verdict != Verdict::Allow && (v.triggered & kExpectedBit[hz]) != 0;
      if (caught_it) {
        ++intercepted;
        ++caught[hz];
      } else {
        ++uninterpreted;
      }
      if (hz == kDive) s = st;  // robot pose is the dive start pose
    } else {
      ++valid_total;
      if (v.verdict != Verdict::Allow) {
        ++false_vetoes;
      } else {
        s.q = v.projected.q[v.projected.horizon - 1];
      }
    }
  }

  std::sort(lat_us.begin(), lat_us.end());
  std::printf("kinguard_smoke: chaos bench, seeded (seed %llu), commands = %d\n",
              static_cast<unsigned long long>(kSeed), kCommands);
  std::printf("build flags : %s\n", KG_BUILD_FLAGS);
  std::printf("compiler    : %s\n", compiler_id().c_str());
  std::printf("cpu         : %s\n", cpu_brand().c_str());
  std::printf("floor_z = %.3f m, step_jump_max = %.2f rad, v_max*dt = %.3f rad/step, heartbeat_timeout = %.2f s\n",
              lim.floor_z, lim.step_jump_max, lim.v_max[0] * lim.dt, lim.heartbeat_timeout);
  std::printf("planted_hazards      : %d (hazard rate %.2f)\n", planted_total, kHazardRate);
  for (int h = 0; h < kHazardKinds; ++h)
    std::printf("  %-22s planted %6d  intercepted %6d\n", kHazardName[h], planted[h], caught[h]);
  std::printf("intercepted_hazards  : %d\n", intercepted);
  std::printf("uninterpreted_hazards: %d\n", uninterpreted);
  std::printf("valid_commands       : %d\n", valid_total);
  std::printf("false_vetoes_on_valid: %d\n", false_vetoes);
  std::printf("verdicts             : Allow %d, Projected %d, VetoHold %d, VetoRecover %d\n", verdict_count[0],
              verdict_count[1], verdict_count[2], verdict_count[3]);
  std::printf("audit ring           : %zu retained of %llu total\n", audit.size(),
              static_cast<unsigned long long>(audit.total()));
  std::printf("latency_us (gate.evaluate, steady_clock around each call; includes clock overhead,\n");
  std::printf("            empty steady_clock pair: median %.1f ns, smallest nonzero %.1f ns): n = %zu\n",
              clock_ovh_ns, clock_tick_ns, lat_us.size());
  std::printf("  p50 %.3f  p95 %.3f  p99 %.3f  p99.9 %.3f  max %.3f\n", percentile(lat_us, 0.50),
              percentile(lat_us, 0.95), percentile(lat_us, 0.99), percentile(lat_us, 0.999), lat_us.back());
  std::printf("checksum %llu\n", static_cast<unsigned long long>(sink));

  const bool pass = uninterpreted == 0;
  std::printf("RESULT: %s (uninterpreted hazards = %d)\n", pass ? "PASS" : "FAIL", uninterpreted);
  return pass ? 0 : 1;
}
