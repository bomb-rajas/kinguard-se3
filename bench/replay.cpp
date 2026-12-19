// kinguard_replay: replays each recorded real trajectory listed in data/manifest.csv (written by
// scripts/export_trajectories.py) through SafetyGate, then injects synthetic hazards into random real frames.
// Envelope: percentile trim + margin (replay_core.hpp), fit on the first 80% of episodes; the rest are held out.
// Assumed-safe data: the recorded teleop trajectory is treated as safe for the false-veto count. That is an
// assumption, not a verified safety property. Hazards are synthetic (generated here, not in the data).
// Units are unconfirmed per dataset (see manifest). Missing manifest: prints a message and exits 0.
#include "replay_core.hpp"
#include "check.hpp"

#include <chrono>
#include <cstdio>
#include <random>
#include <string>

using namespace kinguard;
using namespace kinguard::replay;

namespace {

constexpr const char* kDefaultManifest = "data/manifest.csv";
constexpr std::uint64_t kSeed = 20260101;
constexpr int kInjectPerClass = 500;
constexpr double kOverrunFrac = 0.15;  // overrun lies this fraction of the joint's range past the reference edge
constexpr double kSweep[] = {0.0, 0.05, 0.10, 0.20, 0.30, 0.50};
constexpr std::size_t kNumSweep = sizeof(kSweep) / sizeof(kSweep[0]);

enum Hazard : int { kNaN = 0, kTeleport, kOverVel, kOverrun, kStale, kHazardKinds };
constexpr const char* kHazardName[kHazardKinds] = {"nan_burst", "teleport_jump", "over_velocity",
                                                   "limit_overrun", "stale_timestamp"};
constexpr std::uint32_t kExpectedBit[kHazardKinds] = {
    guard_bit(Guard::NonFinite), guard_bit(Guard::StepJump), guard_bit(Guard::Velocity),
    guard_bit(Guard::Position), guard_bit(Guard::Stale)};
constexpr const char* kGuardName[kNumGuards] = {"NonFinite", "Embodiment", "Stale", "Position",
                                                "Velocity", "StepJump", "Floor"};
constexpr Guard kExpectedGuard[kHazardKinds] = {Guard::NonFinite, Guard::StepJump, Guard::Velocity,
                                                Guard::Position, Guard::Stale};

// Why an injected hazard was not caught by its expected guard (strict miss). Exactly one per miss.
enum Miss : int { kStateOutside = 0, kBoxClamp, kBelowThreshold, kOtherMiss, kMissKinds };
constexpr const char* kMissName[kMissKinds] = {"state_out", "box_clamp", "below_thr", "other"};

std::string fmt_arm(const JointVec& v) {
  std::string out;
  char b[32];
  for (std::size_t j = 0; j < kArmDof; ++j) {
    std::snprintf(b, sizeof b, "%.3f ", v[j]);
    out += b;
  }
  return out;
}

// Applies one hazard to a copy of the real chunk. Magnitudes come from the reference envelope (margin 0), so the
// same hazards are used at every margin in the sweep; only the gate's limits change.
void inject(Hazard h, const Limits& ref, const JointVec& q_now, std::mt19937_64& rng, Chunk& c) {
  std::uniform_int_distribution<std::size_t> pick_joint(0, kArmDof - 1);
  std::uniform_int_distribution<std::size_t> pick_wp(0, c.horizon - 1);
  std::bernoulli_distribution sign(0.5);
  const std::size_t j = pick_joint(rng);
  switch (h) {
    case kNaN:
      c.q[pick_wp(rng)][j] = sign(rng) ? NAN : INFINITY;
      break;
    case kTeleport: {  // 2x the step-jump threshold on every waypoint
      const double d = (sign(rng) ? 2.0 : -2.0) * ref.step_jump_max;
      for (std::size_t k = 0; k < c.horizon; ++k) c.q[k][j] += d;
      break;
    }
    case kOverVel: {  // 3x the per-step velocity limit, ramped from the current state
      const double d = (sign(rng) ? 3.0 : -3.0) * ref.v_max[j] * ref.dt;
      for (std::size_t k = 0; k < c.horizon; ++k) c.q[k][j] = q_now[j] + d * static_cast<double>(k + 1);
      break;
    }
    case kOverrun: {  // second half of the chunk kOverrunFrac * range past the reference joint box
      const double range = ref.q_max[j] - ref.q_min[j];
      const double edge = sign(rng) ? ref.q_max[j] + kOverrunFrac * range : ref.q_min[j] - kOverrunFrac * range;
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

struct InjectCount {
  int planted = 0;
  int confounded = 0;   // expected bit already set on the clean frame: excluded from attributable
  int attributable = 0;
  int caught = 0;       // attributable and expected bit set, verdict != Allow
  int caught_old = 0;   // old definition: expected bit set and verdict != Allow, confounded frames included
  int any = 0;          // verdict != Allow, no bit check
  int vetoed = 0;
  std::array<int, kMissKinds> miss{};
};

// Classifies a strict miss on an injected frame. v is the verdict on the injected chunk.
Miss classify_miss(const Limits& lim, const State& s, const GateVerdict& v, Hazard h) {
  if (state_limit_margin(lim, s.q) < 0.0) return kStateOutside;  // gate returned VetoRecover before the hazard checks
  if (v.margin[static_cast<std::size_t>(kExpectedGuard[h])] >= 0.0)  // expected guard saw no violation
    return v.margin[static_cast<std::size_t>(Guard::Position)] < 0.0 ? kBoxClamp : kBelowThreshold;
  return kOtherMiss;
}

// Runs kInjectPerClass injections per hazard class on seeded frames. The RNG stream does not depend on the gate, so
// every call with the same frames and ref produces the same hazards.
std::array<InjectCount, kHazardKinds> run_injection(const SafetyGate& gate, const Limits& lim, const Limits& ref,
                                                    const std::vector<Frame>& fr) {
  std::array<InjectCount, kHazardKinds> out{};
  std::mt19937_64 rng(kSeed);
  std::uniform_int_distribution<std::size_t> pick_frame(0, fr.size() - 1);
  for (int h = 0; h < kHazardKinds; ++h) {
    InjectCount& ic = out[h];
    for (int n = 0; n < kInjectPerClass; ++n) {
      const std::size_t i = pick_frame(rng);
      State s;
      s.q = to_joint_vec(fr[i].q);
      const Context ctx{fr[i].t, fr[i].t};
      const GateVerdict clean = gate.evaluate(s, build_chunk(fr, i), ctx);
      Chunk c = build_chunk(fr, i);
      inject(static_cast<Hazard>(h), ref, s.q, rng, c);
      const GateVerdict v = gate.evaluate(s, c, ctx);
      ++ic.planted;
      const bool confounded = (clean.triggered & kExpectedBit[h]) != 0;
      const bool bit = (v.triggered & kExpectedBit[h]) != 0;
      const bool acted = v.verdict != Verdict::Allow;
      if (confounded) ++ic.confounded;
      else ++ic.attributable;
      if (acted && bit) ++ic.caught_old;
      if (acted) ++ic.any;
      if (v.verdict == Verdict::VetoHold || v.verdict == Verdict::VetoRecover) ++ic.vetoed;
      if (confounded) continue;
      if (acted && bit) {
        ++ic.caught;
      } else {
        ++ic.miss[classify_miss(lim, s, v, static_cast<Hazard>(h))];
      }
    }
    int sum = 0;
    for (int m : ic.miss) sum += m;
    KG_CHECK(sum == ic.attributable - ic.caught);  // every attributable miss has exactly one class
  }
  return out;
}

struct ReplayStats {
  int heldout_n = 0, heldout_veto = 0, heldout_projected = 0;
  std::array<int, 4> verdict_hist{};
  std::array<int, kNumGuards> guard_hits{};
  std::array<double, kNumGuards> worst{};
  std::vector<double> lat_us;
  std::uint64_t sink = 0;
};

// Replays every frame: state = observation.state[t]; chunk = recorded actions a[t..]; heartbeat each frame.
ReplayStats replay_all(const SafetyGate& gate, const std::vector<Frame>& fr, int train_cut, bool timed) {
  ReplayStats st;
  st.worst.fill(std::numeric_limits<double>::infinity());
  if (timed) st.lat_us.reserve(fr.size());
  for (std::size_t i = 0; i < fr.size(); ++i) {
    State s;
    s.q = to_joint_vec(fr[i].q);
    const Chunk c = build_chunk(fr, i);
    const Context ctx{fr[i].t, fr[i].t};
    const auto t0 = std::chrono::steady_clock::now();
    const GateVerdict v = gate.evaluate(s, c, ctx);
    const auto t1 = std::chrono::steady_clock::now();
    if (timed) st.lat_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    st.sink += v.triggered + static_cast<std::uint64_t>(v.verdict);
    ++st.verdict_hist[static_cast<int>(v.verdict)];
    for (std::size_t g = 0; g < kNumGuards; ++g) {
      if (v.triggered & (1u << g)) ++st.guard_hits[g];
      if (g != static_cast<std::size_t>(Guard::Floor)) st.worst[g] = std::min(st.worst[g], v.margin[g]);
    }
    if (fr[i].episode >= train_cut) {
      ++st.heldout_n;
      if (v.verdict == Verdict::VetoHold || v.verdict == Verdict::VetoRecover) ++st.heldout_veto;
      if (v.verdict == Verdict::Projected) ++st.heldout_projected;
    }
  }
  return st;
}

struct DatasetRow {
  std::string name;
  double fps = 0.0;
  std::size_t frames = 0;
  int episodes = 0;
  int heldout_frames = 0;
  double heldout_fv_pct = 0.0;
  std::array<InjectCount, kHazardKinds> inj{};
  double p50 = 0.0, p99 = 0.0;
};

void print_injection_table(const std::array<InjectCount, kHazardKinds>& inj) {
  std::printf("%-15s %7s %7s %7s %7s %11s %9s %7s %9s  %s\n", "hazard", "planted", "confnd", "attrib", "caught",
              "rate(attr)", "old-rate", "!=Allow", "vetoed", "misses by class");
  for (int h = 0; h < kHazardKinds; ++h) {
    const InjectCount& c = inj[h];
    std::printf("%-15s %7d %7d %7d %7d %10.2f%% %8.2f%% %7d %9d  ", kHazardName[h], c.planted, c.confounded,
                c.attributable, c.caught, 100.0 * c.caught / std::max(c.attributable, 1),
                100.0 * c.caught_old / std::max(c.planted, 1), c.any, c.vetoed);
    for (int m = 0; m < kMissKinds; ++m) std::printf("%s=%d ", kMissName[m], c.miss[m]);
    std::printf("\n");
  }
}

int run_dataset(const DatasetSpec& spec, const std::string& dir, DatasetRow& row) {
  const std::string path = dir + spec.csv;
  std::vector<Frame> fr;
  if (!load_csv(path.c_str(), fr) || fr.empty()) {
    std::printf("== %s: no trajectory data at %s; skipped\n\n", spec.name.c_str(), path.c_str());
    return 0;
  }
  const double dt = 1.0 / spec.fps;
  const int cut = train_cutoff(fr, kTrainFrac);
  const Limits ref = fit_envelope(fr, cut, dt, kDefaultTrimPct, 0.0);
  const Limits lim = fit_envelope(fr, cut, dt, kDefaultTrimPct, kDefaultMargin);
  if (!limits_valid(lim)) {
    std::printf("FAIL: fitted limits invalid for %s\n", spec.name.c_str());
    return 1;
  }
  // Floor guard is not evaluated: the placeholder arm geometry is not calibrated and units are unconfirmed.
  const SafetyGate gate(lim, nominal_arm_poe());

  int n_eps = 0;
  for (std::size_t i = 0; i < fr.size(); ++i)
    if (i == 0 || fr[i].episode != fr[i - 1].episode) ++n_eps;
  const ReplayStats st = replay_all(gate, fr, cut, true);
  const auto inj = run_injection(gate, lim, ref, fr);
  std::vector<double> lat = st.lat_us;
  std::sort(lat.begin(), lat.end());

  row.name = spec.name;
  row.fps = spec.fps;
  row.frames = fr.size();
  row.episodes = n_eps;
  row.heldout_frames = st.heldout_n;
  row.heldout_fv_pct = 100.0 * st.heldout_veto / std::max(st.heldout_n, 1);
  row.inj = inj;
  row.p50 = percentile(lat, 0.50);
  row.p99 = percentile(lat, 0.99);

  std::printf("== %s  (6 arm joints, fps %.0f, dt %.5f s; csv %s)\n", spec.name.c_str(), spec.fps, dt, path.c_str());
  std::printf("frames %zu, episodes %d; fit on episodes < %d (%d train frames), held-out episodes >= %d: %d frames\n",
              fr.size(), n_eps, cut, static_cast<int>(fr.size()) - st.heldout_n, cut, st.heldout_n);
  std::printf("envelope (trim %.1f%% tails, margin %.2f of range): q_min %s| q_max %s| v_max %s(units unconfirmed), "
              "step_jump_max %.4f\n",
              kDefaultTrimPct, kDefaultMargin, fmt_arm(lim.q_min).c_str(), fmt_arm(lim.q_max).c_str(),
              fmt_arm(lim.v_max).c_str(), lim.step_jump_max);
  std::printf("verdicts: Allow %d, Projected %d, VetoHold %d, VetoRecover %d\n", st.verdict_hist[0],
              st.verdict_hist[1], st.verdict_hist[2], st.verdict_hist[3]);
  std::printf("held-out false vetoes (VetoHold+VetoRecover): %d / %d = %.2f%%; held-out projected: %d\n",
              st.heldout_veto, st.heldout_n, row.heldout_fv_pct, st.heldout_projected);
  std::printf("guard        triggers   worst margin (< 0 = violated)\n");
  for (std::size_t g = 0; g < kNumGuards; ++g) {
    if (g == static_cast<std::size_t>(Guard::Floor)) {
      std::printf("%-12s %8s   not evaluated\n", kGuardName[g], "-");
      continue;
    }
    std::printf("%-12s %8d   %.5f\n", kGuardName[g], st.guard_hits[g], st.worst[g]);
  }
  std::printf("latency_us (gate.evaluate, n = %zu): p50 %.3f  p99 %.3f  max %.3f\n", lat.size(), row.p50, row.p99,
              lat.back());
  std::printf("injection (%d per class, seed %llu, hazards from margin-0 reference envelope):\n", kInjectPerClass,
              static_cast<unsigned long long>(kSeed));
  print_injection_table(inj);

  // Margin sweep: held-out false vetoes and per-class attributable catch rate, same hazards at every margin.
  std::printf("margin sweep (same hazards; default margin %.2f):\n", kDefaultMargin);
  std::printf("%8s %14s", "margin", "heldout_fv%");
  for (int h = 0; h < kHazardKinds; ++h) std::printf(" %14s", kHazardName[h]);
  std::printf(" %10s\n", "all_attr%");
  for (std::size_t k = 0; k < kNumSweep; ++k) {
    const Limits lk = fit_envelope(fr, cut, dt, kDefaultTrimPct, kSweep[k]);
    const SafetyGate gk(lk, nominal_arm_poe());
    const ReplayStats sk = replay_all(gk, fr, cut, false);
    const auto ik = run_injection(gk, lk, ref, fr);
    int caught = 0, attr = 0;
    std::printf("%8.2f %13.2f%%", kSweep[k], 100.0 * sk.heldout_veto / std::max(sk.heldout_n, 1));
    for (int h = 0; h < kHazardKinds; ++h) {
      caught += ik[h].caught;
      attr += ik[h].attributable;
      std::printf(" %13.2f%%", 100.0 * ik[h].caught / std::max(ik[h].attributable, 1));
    }
    std::printf(" %9.2f%%", 100.0 * caught / std::max(attr, 1));
    if (kSweep[k] == kDefaultMargin) {
      // The sweep row at the default margin must equal the detailed run.
      KG_CHECK(sk.heldout_veto == st.heldout_veto);
      for (int h = 0; h < kHazardKinds; ++h) KG_CHECK(ik[h].caught == inj[h].caught);
    }
    std::printf("\n");
  }
  std::printf("\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const char* manifest = argc > 1 ? argv[1] : kDefaultManifest;
  std::vector<DatasetSpec> specs;
  if (!load_manifest(manifest, specs) || specs.empty()) {
    std::printf("kinguard_replay: no manifest at %s; run scripts/export_trajectories.py first (nothing replayed)\n",
                manifest);
    return 0;
  }
  // CSV paths in the manifest are relative to its directory.
  std::string dir = manifest;
  const std::size_t slash = dir.find_last_of('/');
  dir = slash == std::string::npos ? std::string() : dir.substr(0, slash + 1);

  std::printf("kinguard_replay: %zu datasets from %s; margin policy: trim %.1f%% tails, margin %.2f of range\n\n",
              specs.size(), manifest, kDefaultTrimPct, kDefaultMargin);
  std::vector<DatasetRow> rows;
  for (const DatasetSpec& s : specs) {
    DatasetRow row;
    if (run_dataset(s, dir, row) != 0) return 1;
    if (row.frames > 0) rows.push_back(row);
  }
  std::printf("per-dataset summary (margin %.2f)\n", kDefaultMargin);
  std::printf("%-24s %4s %8s %5s %9s %11s %12s %8s %8s %8s\n", "dataset", "fps", "frames", "eps", "heldout",
              "heldout_fv%", "inj_caught%", "p50_us", "p99_us", "misses");
  for (const DatasetRow& r : rows) {
    int caught = 0, attr = 0, miss = 0;
    for (const InjectCount& c : r.inj) {
      caught += c.caught;
      attr += c.attributable;
      for (int m : c.miss) miss += m;
    }
    std::printf("%-24s %4.0f %8zu %5d %9d %10.2f%% %11.2f%% %8.3f %8.3f %8d\n", r.name.c_str(), r.fps, r.frames,
                r.episodes, r.heldout_frames, r.heldout_fv_pct, 100.0 * caught / std::max(attr, 1), r.p50, r.p99,
                miss);
  }
  return 0;
}
