#pragma once
// Pure helpers for the real-trajectory replay: CSV parsing, chunk construction from recorded
// actions, and a data-derived limit envelope. Header-only; used by bench/replay.cpp and tests/test_replay.cpp.
#include "kinguard/safety/gate.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace kinguard::replay {

inline constexpr double kFps = 30.0;   // dataset frame rate (info.json)
inline constexpr double kDt = 1.0 / kFps;
inline constexpr double kPosMargin = 0.05;   // rad, added beyond the observed joint extremes
inline constexpr double kRateMargin = 1.2;   // multiplier on observed max per-step command change and lag

struct Frame {
  int episode = 0;
  double t = 0.0;                    // s, dataset timestamp
  std::array<double, kArmDof> q{};   // observation.state, rad
  std::array<double, kArmDof> a{};   // action, rad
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

inline JointVec to_joint_vec(const std::array<double, kArmDof>& x) {
  JointVec v = JointVec::Zero();
  for (std::size_t j = 0; j < kArmDof; ++j) v[j] = x[j];
  return v;
}

// Chunk for frame i: the recorded actions a[i..i+h-1] within the same episode, h <= kMaxHorizon.
// Waypoint k is the action k frames ahead, so spacing is kDt (matches Limits::dt).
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

// Envelope fitted on frames of episodes < train_episodes. Positions: observed min/max of state and
// action, plus kPosMargin. Velocity: kRateMargin * max per-frame action change. Step jump: kRateMargin *
// max |action[t] - state[t]|_inf, i.e. the command-to-measured lag. Floor is disabled (see replay.cpp).
inline Limits fit_envelope(const std::vector<Frame>& fr, int train_episodes) {
  Limits lim;
  JointVec lo = JointVec::Constant(1e300), hi = JointVec::Constant(-1e300);
  JointVec vmax = JointVec::Zero();
  double lag_max = 0.0;
  for (std::size_t i = 0; i < fr.size(); ++i) {
    if (fr[i].episode >= train_episodes) continue;
    const JointVec q = to_joint_vec(fr[i].q), a = to_joint_vec(fr[i].a);
    lo = lo.cwiseMin(q).cwiseMin(a);
    hi = hi.cwiseMax(q).cwiseMax(a);
    lag_max = std::max(lag_max, (a - q).head<kArmDof>().cwiseAbs().maxCoeff());
    if (i + 1 < fr.size() && fr[i + 1].episode == fr[i].episode)
      vmax = vmax.cwiseMax((to_joint_vec(fr[i + 1].a) - a).cwiseAbs());
  }
  for (std::size_t j = 0; j < kArmDof; ++j) {
    lim.q_min[j] = lo[j] - kPosMargin;
    lim.q_max[j] = hi[j] + kPosMargin;
    lim.v_max[j] = kRateMargin * vmax[j] / kDt;
  }
  lim.dt = kDt;
  lim.step_jump_max = kRateMargin * lag_max;
  lim.floor_z = -1e6;
  lim.heartbeat_timeout = 0.2;
  return lim;
}

}  // namespace kinguard::replay
