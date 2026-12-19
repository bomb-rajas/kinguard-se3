// kinguard_replay: replays a recorded real arm trajectory (lerobot/svla_so101_pickplace, exported by
// scripts/export_trajectories.py to data/so101_traj.csv) through SafetyGate, then injects synthetic hazards
// into random real frames and reports interception.
// Assumed-safe data: the recorded teleop trajectory is treated as safe for the false-veto count. That is an
// assumption, not a verified safety property. Hazards are synthetic (generated here, not in the data).
// Missing CSV: prints a message and exits 0.
#include "replay_core.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>

using namespace kinguard;
using namespace kinguard::replay;

namespace {

constexpr const char* kDefaultCsv = "data/so101_traj.csv";
constexpr std::uint64_t kSeed = 20260101;
constexpr int kInjectPerClass = 500;
constexpr int kTrainEpisodes = 40;  // episodes 0..39 fit the envelope; 40..49 are held out

enum Hazard : int { kNaN = 0, kTeleport, kOverVel, kOverrun, kStale, kHazardKinds };
constexpr const char* kHazardName[kHazardKinds] = {"nan_burst", "teleport_jump", "over_velocity",
                                                   "limit_overrun", "stale_timestamp"};
constexpr std::uint32_t kExpectedBit[kHazardKinds] = {
    guard_bit(Guard::NonFinite), guard_bit(Guard::StepJump), guard_bit(Guard::Velocity),
    guard_bit(Guard::Position), guard_bit(Guard::Stale)};
constexpr const char* kGuardName[kNumGuards] = {"NonFinite", "Embodiment", "Stale", "Position",
                                                "Velocity", "StepJump", "Floor"};

std::string fmt_arm(const JointVec& v) {
  std::string out;
  char b[32];
  for (std::size_t j = 0; j < kArmDof; ++j) {
    std::snprintf(b, sizeof b, "%.3f ", v[j]);
    out += b;
  }
  return out;
}

double percentile(const std::vector<double>& sorted, double p) {
  const std::size_t n = sorted.size();
  std::size_t idx = static_cast<std::size_t>(std::ceil(p * static_cast<double>(n)));
  idx = idx == 0 ? 0 : idx - 1;
  return sorted[std::min(idx, n - 1)];
}

// Applies one hazard to a copy of the real chunk/context. Parameters are relative to the fitted limits.
void inject(Hazard h, const Limits& lim, const JointVec& q_now, std::mt19937_64& rng, Chunk& c) {
  std::uniform_int_distribution<std::size_t> pick_joint(0, kArmDof - 1);
  std::uniform_int_distribution<std::size_t> pick_wp(0, c.horizon - 1);
  std::bernoulli_distribution sign(0.5);
  const std::size_t j = pick_joint(rng);
  switch (h) {
    case kNaN:
      c.q[pick_wp(rng)][j] = sign(rng) ? NAN : INFINITY;
      break;
    case kTeleport: {  // 2x the step-jump threshold on every waypoint
      const double d = (sign(rng) ? 2.0 : -2.0) * lim.step_jump_max;
      for (std::size_t k = 0; k < c.horizon; ++k) c.q[k][j] += d;
      break;
    }
    case kOverVel: {  // 3x the per-step velocity limit, ramped from the current state
      const double d = (sign(rng) ? 3.0 : -3.0) * lim.v_max[j] * lim.dt;
      for (std::size_t k = 0; k < c.horizon; ++k) c.q[k][j] = q_now[j] + d * static_cast<double>(k + 1);
      break;
    }
    case kOverrun: {  // second half of the chunk 0.1 rad past the joint box
      const double edge = sign(rng) ? lim.q_max[j] + 0.1 : lim.q_min[j] - 0.1;
      for (std::size_t k = c.horizon / 2; k < c.horizon; ++k) c.q[k][j] = edge;
      break;
    }
    case kStale:
      c.t_stamp -= 1.0;
      break;
    default:
      break;
  }
}

}  // namespace

int main(int argc, char** argv) {
  const char* path = argc > 1 ? argv[1] : kDefaultCsv;
  std::vector<Frame> fr;
  if (!load_csv(path, fr) || fr.empty()) {
    std::printf("kinguard_replay: no trajectory data at %s; run scripts/export_trajectories.py first (nothing replayed)\n",
                path);
    return 0;
  }
  const Limits lim = fit_envelope(fr, kTrainEpisodes);
  if (!limits_valid(lim)) {
    std::puts("FAIL: fitted limits are invalid");
    return 1;
  }
  // Floor guard is not evaluated: the repo's PoE arm is not the SO-101 geometry (see README).
  // The model is only needed to satisfy the constructor; floor_z = -1e6 keeps its margin far from 0.
  const SafetyGate gate(lim, nominal_arm_poe());

  int n_episodes = 0;
  for (std::size_t i = 0; i < fr.size(); ++i)
    if (i == 0 || fr[i].episode != fr[i - 1].episode) ++n_episodes;

  // Replay: every frame is a state + the next recorded actions. Heartbeat is assumed to arrive every frame.
  std::array<int, kNumGuards> guard_hits{};
  std::array<double, kNumGuards> worst{};
  worst.fill(std::numeric_limits<double>::infinity());
  int verdict_hist[4] = {};
  int heldout_n = 0, heldout_veto = 0, heldout_projected = 0;
  std::vector<double> lat_us;
  lat_us.reserve(fr.size());
  std::uint64_t sink = 0;
  for (std::size_t i = 0; i < fr.size(); ++i) {
    State s;
    s.q = to_joint_vec(fr[i].q);
    const Chunk c = build_chunk(fr, i);
    const Context ctx{fr[i].t, fr[i].t};
    const auto t0 = std::chrono::steady_clock::now();
    const GateVerdict v = gate.evaluate(s, c, ctx);
    const auto t1 = std::chrono::steady_clock::now();
    lat_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    sink += v.triggered + static_cast<std::uint64_t>(v.verdict);
    ++verdict_hist[static_cast<int>(v.verdict)];
    for (std::size_t g = 0; g < kNumGuards; ++g) {
      if (v.triggered & (1u << g)) ++guard_hits[g];
      if (g != static_cast<std::size_t>(Guard::Floor)) worst[g] = std::min(worst[g], v.margin[g]);
    }
    if (fr[i].episode >= kTrainEpisodes) {
      ++heldout_n;
      if (v.verdict == Verdict::VetoHold || v.verdict == Verdict::VetoRecover) ++heldout_veto;
      if (v.verdict == Verdict::Projected) ++heldout_projected;
    }
  }
  std::sort(lat_us.begin(), lat_us.end());

  std::printf("kinguard_replay: real trajectory %s\n", path);
  std::printf("frames %zu, episodes %d (fit envelope on episodes < %d; held-out episodes >= %d: %d frames)\n",
              fr.size(), n_episodes, kTrainEpisodes, kTrainEpisodes, heldout_n);
  std::printf("dt = %.6f s, heartbeat_timeout = %.2f s (assumed: heartbeat each frame), floor check: skipped\n", lim.dt,
              lim.heartbeat_timeout);
  std::printf("envelope (rad, joints 0..5): q_min %s\n", fmt_arm(lim.q_min).c_str());
  std::printf("                             q_max %s\n", fmt_arm(lim.q_max).c_str());
  std::printf("                             v_max %s(rad/s), step_jump_max %.4f rad\n", fmt_arm(lim.v_max).c_str(),
              lim.step_jump_max);
  std::printf("verdicts : Allow %d, Projected %d, VetoHold %d, VetoRecover %d\n", verdict_hist[0], verdict_hist[1],
              verdict_hist[2], verdict_hist[3]);
  std::printf("false vetoes (VetoHold+VetoRecover) on held-out: %d / %d = %.4f%%; projected (clamped): %d\n",
              heldout_veto, heldout_n, 100.0 * heldout_veto / std::max(heldout_n, 1), heldout_projected);
  std::printf("guard        triggers   worst margin (rad or s; < 0 = violated)\n");
  for (std::size_t g = 0; g < kNumGuards; ++g) {
    if (g == static_cast<std::size_t>(Guard::Floor)) {
      std::printf("%-12s %8s   not evaluated\n", kGuardName[g], "-");
      continue;
    }
    std::printf("%-12s %8d   %.5f\n", kGuardName[g], guard_hits[g], worst[g]);
  }
  std::printf("latency_us (gate.evaluate, n = %zu): p50 %.3f  p99 %.3f  max %.3f\n", lat_us.size(),
              percentile(lat_us, 0.50), percentile(lat_us, 0.99), lat_us.back());

  // Perturbation: inject each hazard class into kInjectPerClass seeded random real frames.
  std::mt19937_64 rng(kSeed);
  std::uniform_int_distribution<std::size_t> pick_frame(0, fr.size() - 1);
  std::printf("\ninjection (synthetic hazards on real frames, %d per class, seed %llu):\n", kInjectPerClass,
              static_cast<unsigned long long>(kSeed));
  std::printf("%-16s %8s %12s %10s %12s %10s %14s\n", "hazard", "planted", "intercepted", "rate", "any!=Allow",
              "vetoed", "bit set on clean");
  int total_planted = 0, total_caught = 0;
  for (int h = 0; h < kHazardKinds; ++h) {
    int planted = 0, caught = 0, any = 0, vetoed = 0, clean_flagged = 0;
    for (int n = 0; n < kInjectPerClass; ++n) {
      const std::size_t i = pick_frame(rng);
      State s;
      s.q = to_joint_vec(fr[i].q);
      const Context ctx{fr[i].t, fr[i].t};
      const GateVerdict clean = gate.evaluate(s, build_chunk(fr, i), ctx);
      if (clean.triggered & kExpectedBit[h]) ++clean_flagged;  // confound: real frame already trips this guard
      Chunk c = build_chunk(fr, i);
      inject(static_cast<Hazard>(h), lim, s.q, rng, c);
      const GateVerdict v = gate.evaluate(s, c, ctx);
      ++planted;
      if (v.verdict != Verdict::Allow) ++any;
      if (v.verdict != Verdict::Allow && (v.triggered & kExpectedBit[h])) ++caught;
      if (v.verdict == Verdict::VetoHold || v.verdict == Verdict::VetoRecover) ++vetoed;
    }
    total_planted += planted;
    total_caught += caught;
    std::printf("%-16s %8d %12d %9.2f%% %12d %10d %14d\n", kHazardName[h], planted, caught,
                100.0 * caught / planted, any, vetoed, clean_flagged);
  }
  std::printf("total injected %d, intercepted %d (%.2f%%)\n", total_planted, total_caught,
              100.0 * total_caught / std::max(total_planted, 1));
  std::printf("checksum %llu\n", static_cast<unsigned long long>(sink));
  return 0;
}
