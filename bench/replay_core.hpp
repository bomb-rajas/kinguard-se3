#pragma once
// Pure helpers for the real-trajectory replay: CSV and manifest parsing, chunk construction from recorded
// actions, and a percentile + margin limit envelope. Header-only; used by bench/replay.cpp and tests/test_replay.cpp.
#include "kinguard/safety/gate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace kinguard::replay {

inline constexpr double kRateMargin = 1.2;     // multiplier on observed max per-step command change and lag
inline constexpr double kTrainFrac = 0.8;      // first 80% of episodes (by id) fit the envelope; the rest are held out
inline constexpr double kDefaultTrimPct = 0.5; // percentile trimmed from each tail: envelope = [P0.5, P99.5] of train values
inline constexpr double kDefaultMargin = 0.10; // fraction of each joint's [P_lo, P_hi] range added on each side

struct Frame {
  int episode = 0;
  double t = 0.0;                    // s, dataset timestamp
  std::array<double, kArmDof> q{};   // observation.state, units as exported (see data/manifest.csv)
  std::array<double, kArmDof> a{};   // action
};

// Parses "episode,t,q0..q5,a0..a5". Returns false on any malformed or short line.
inline bool parse_line(const char* line, Frame& f) {
  double v[2 + 2 * kArmDof];
  const char* p = line;
  for (std::size_t i = 0; i < 2 + 2 * kArmDof; ++i) {
    char* end = nullptr;
    v[i] = std::strtod(p, &end);
    if (end == p) return false;
    p = end;
    if (i + 1 < 2 + 2 * kArmDof) {
      if (*p != ',') return false;
      ++p;
    }
  }
  f.episode = static_cast<int>(v[0]);
  f.t = v[1];
  for (std::size_t j = 0; j < kArmDof; ++j) {
    f.q[j] = v[2 + j];
    f.a[j] = v[2 + kArmDof + j];
  }
  return true;
}

// Reads a CSV with a header line. Skips the header and blank lines. Returns false if the file cannot be opened.
inline bool load_csv(const char* path, std::vector<Frame>& out) {
  std::FILE* fp = std::fopen(path, "r");
  if (!fp) return false;
  char buf[1024];
  bool first = true;
  while (std::fgets(buf, sizeof buf, fp)) {
    if (first) {
      first = false;
      continue;
    }
    Frame f;
    if (std::strlen(buf) > 1 && parse_line(buf, f)) out.push_back(f);
  }
  std::fclose(fp);
  return true;
}

// One manifest row: name, csv (relative to the manifest directory), fps. Other columns are for humans.
struct DatasetSpec {
  std::string name;
  std::string csv;
  double fps = 0.0;
};

// Parses data/manifest.csv (header line, then name,csv,fps,...). Returns false if the file cannot be opened.
inline bool load_manifest(const char* path, std::vector<DatasetSpec>& out) {
  std::FILE* fp = std::fopen(path, "r");
  if (!fp) return false;
  char buf[1024];
  bool first = true;
  while (std::fgets(buf, sizeof buf, fp)) {
    if (first) {
      first = false;
      continue;
    }
    DatasetSpec s;
    char name[256], csv[256], rest[512];
    double fps = 0.0;
    if (std::sscanf(buf, "%255[^,],%255[^,],%lf,%511[^\n]", name, csv, &fps, rest) == 4 && fps > 0.0) {
      s.name = name;
      s.csv = csv;
      s.fps = fps;
      out.push_back(s);
    }
  }
  std::fclose(fp);
  return true;
}

inline JointVec to_joint_vec(const std::array<double, kArmDof>& x) {
  JointVec v = JointVec::Zero();
  for (std::size_t j = 0; j < kArmDof; ++j) v[j] = x[j];
  return v;
}

// Chunk for frame i: the recorded actions a[i..i+h-1] within the same episode, h <= kMaxHorizon.
// Waypoint k is the action k frames ahead, so spacing is 1/fps (matches Limits::dt).
inline Chunk build_chunk(const std::vector<Frame>& fr, std::size_t i) {
  Chunk c;
  c.t_stamp = fr[i].t;
  while (c.horizon < kMaxHorizon && i + c.horizon < fr.size() &&
         fr[i + c.horizon].episode == fr[i].episode) {
    c.q[c.horizon] = to_joint_vec(fr[i + c.horizon].a);
    ++c.horizon;
  }
  return c;
}

// Nearest-rank percentile, p in [0, 1]. Takes a copy because it sorts.
inline double percentile(std::vector<double> v, double p) {
  const std::size_t n = v.size();
  std::sort(v.begin(), v.end());
  std::size_t idx = static_cast<std::size_t>(std::ceil(p * static_cast<double>(n)));
  idx = idx == 0 ? 0 : idx - 1;
  return v[std::min(idx, n - 1)];
}

// Episodes with id < cutoff are training episodes. Cutoff is the id of the first held-out episode:
// the first floor(frac * n) distinct ids (sorted) are training. With fewer than 2 episodes everything trains.
inline int train_cutoff(const std::vector<Frame>& fr, double frac) {
  std::vector<int> ids;
  for (const Frame& f : fr) ids.push_back(f.episode);
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  const std::size_t n = ids.size();
  if (n < 2) return std::numeric_limits<int>::max();
  const std::size_t k = std::clamp<std::size_t>(static_cast<std::size_t>(frac * static_cast<double>(n)), 1, n - 1);
  return ids[k];
}

// Envelope fitted on frames with episode < train_cut. Per joint, the box is [P_lo, P_hi] of the observed state
// and action values (P_lo = percentile trim_pct/100, P_hi = 1 - trim_pct/100), widened on each side by
// margin * (P_hi - P_lo). Percentiles ignore outliers; the margin is what lets held-out episodes stay inside.
// Velocity: kRateMargin * max per-frame action change. Step jump: kRateMargin * max |action - state|, i.e. the
// command-to-measured lag. Floor is disabled (see replay.cpp).
inline Limits fit_envelope(const std::vector<Frame>& fr, int train_cut, double dt, double trim_pct,
                           double margin) {
  Limits lim;
  std::array<std::vector<double>, kArmDof> vals;
  JointVec vmax = JointVec::Zero();
  double lag_max = 0.0;
  for (std::size_t i = 0; i < fr.size(); ++i) {
    if (fr[i].episode >= train_cut) continue;
    const JointVec q = to_joint_vec(fr[i].q), a = to_joint_vec(fr[i].a);
    for (std::size_t j = 0; j < kArmDof; ++j) {
      vals[j].push_back(fr[i].q[j]);
      vals[j].push_back(fr[i].a[j]);
    }
    lag_max = std::max(lag_max, (a - q).head<kArmDof>().cwiseAbs().maxCoeff());
    if (i + 1 < fr.size() && fr[i + 1].episode == fr[i].episode && fr[i + 1].episode < train_cut)
      vmax = vmax.cwiseMax((to_joint_vec(fr[i + 1].a) - a).cwiseAbs());
  }
  for (std::size_t j = 0; j < kArmDof; ++j) {
    const double lo = percentile(vals[j], trim_pct / 100.0);
    const double hi = percentile(vals[j], 1.0 - trim_pct / 100.0);
    const double w = margin * (hi - lo);
    lim.q_min[j] = lo - w;
    lim.q_max[j] = hi + w;
    lim.v_max[j] = kRateMargin * vmax[j] / dt;
  }
  lim.dt = dt;
  lim.step_jump_max = kRateMargin * lag_max;
  lim.floor_z = -1e6;
  lim.heartbeat_timeout = 0.2;
  return lim;
}

}  // namespace kinguard::replay
