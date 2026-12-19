#pragma once
// RRT-Connect in the 6-DoF joint space with a caller-supplied validity predicate. arm_validity() builds one from the
// PoE model (joint box + lowest joint-axis/EE z above a floor plane), the same checks the floor and limit guards use.
// Deterministic for a given seed. Allocates (vectors, std::function): planner only, not the 1 kHz gate path.
#include "kinguard/kinematics/poe.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <random>
#include <utility>
#include <vector>

namespace kinguard {

using ValidFn = std::function<bool(const Vec6&)>;
using Path = std::vector<Vec6>;

struct RrtOptions {
  Vec6 q_min = Vec6::Constant(-2.0);  // rad, sampling box (should match the validity predicate's limits)
  Vec6 q_max = Vec6::Constant(2.0);
  double step = 0.1;                  // rad, max inf-norm extension per RRT step
  double resolution = 0.01;           // rad, inf-norm spacing of collision checks along every edge
  std::size_t max_iters = 5000;       // budget over all extend() calls, both trees and connect loops
  std::size_t shortcut_iters = 200;   // random shortcut attempts on the found path
  std::uint64_t seed = 1;
};

// Joint box and floor: lowest joint-axis/EE z (link_min_z) must be >= floor_z. NaN fails both checks.
inline ValidFn arm_validity(const PoeModel& m, double floor_z, const Vec6& q_min, const Vec6& q_max) {
  return [m, floor_z, q_min, q_max](const Vec6& q) {
    if (!((q.array() >= q_min.array()).all() && (q.array() <= q_max.array()).all())) return false;
    return link_min_z(m, q) >= floor_z;
  };
}

// Checks the edge a->b at inf-norm spacing <= res, endpoint b included (a is assumed valid).
inline bool edge_valid(const ValidFn& ok, const Vec6& a, const Vec6& b, double res) {
  const double n = std::ceil((b - a).cwiseAbs().maxCoeff() / res);
  const std::size_t steps = n >= 1.0 ? static_cast<std::size_t>(n) : 1;  // NaN falls to 1 and fails in ok()
  for (std::size_t i = 1; i <= steps; ++i)
    if (!ok(a + (b - a) * (static_cast<double>(i) / static_cast<double>(steps)))) return false;
  return true;
}

// Random pair shortcutting: replaces p[i..j] by the straight edge whenever that edge is valid.
inline void shortcut_path(const ValidFn& ok, Path& p, const RrtOptions& o, std::mt19937_64& rng) {
  for (std::size_t it = 0; it < o.shortcut_iters && p.size() > 2; ++it) {
    std::uniform_int_distribution<std::size_t> pick(0, p.size() - 1);
    std::size_t i = pick(rng), j = pick(rng);
    if (i > j) std::swap(i, j);
    if (j - i < 2) continue;
    if (edge_valid(ok, p[i], p[j], o.resolution)) p.erase(p.begin() + static_cast<std::ptrdiff_t>(i) + 1,
                                                          p.begin() + static_cast<std::ptrdiff_t>(j));
  }
}

// Returns a valid joint-space path start..goal, or nullopt if start/goal are invalid or the budget runs out.
inline std::optional<Path> rrt_connect(const Vec6& start, const Vec6& goal, const ValidFn& ok, const RrtOptions& o) {
  if (!(std::isfinite(o.step) && o.step > 0.0 && std::isfinite(o.resolution) && o.resolution > 0.0)) return std::nullopt;
  if (!start.allFinite() || !goal.allFinite() || !ok(start) || !ok(goal)) return std::nullopt;

  constexpr std::size_t kNone = static_cast<std::size_t>(-1);
  struct Node {
    Vec6 q;
    std::size_t parent;
  };
  using Tree = std::vector<Node>;
  enum class Ext : std::uint8_t { Trapped, Advanced, Reached };

  // Moves t toward target by at most o.step (inf-norm) from its nearest node. Adds the node on success.
  auto extend = [&](Tree& t, const Vec6& target, std::size_t& added) {
    std::size_t near = 0;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < t.size(); ++i) {
      const double d = (t[i].q - target).squaredNorm();
      if (d < best) {
        best = d;
        near = i;
      }
    }
    const Vec6 d = target - t[near].q;
    const double dist = d.cwiseAbs().maxCoeff();
    const Vec6 qn = dist <= o.step ? target : t[near].q + d * (o.step / dist);
    if (!edge_valid(ok, t[near].q, qn, o.resolution)) return Ext::Trapped;
    t.push_back({qn, near});
    added = t.size() - 1;
    return dist <= o.step ? Ext::Reached : Ext::Advanced;
  };
  // Repeats extend() toward target until it reaches or is trapped. Each call spends one unit of budget.
  auto connect = [&](Tree& t, const Vec6& target, std::size_t& added, std::size_t& budget) {
    Ext s;
    do {
      if (budget == 0) return Ext::Trapped;
      --budget;
      s = extend(t, target, added);
    } while (s == Ext::Advanced);
    return s;
  };
  auto chain = [](const Tree& t, std::size_t i) {  // root-first list of q from the root to node i
    Path p;
    for (; i != kNone; i = t[i].parent) p.push_back(t[i].q);
    std::reverse(p.begin(), p.end());
    return p;
  };

  std::mt19937_64 rng(o.seed);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  Tree a{{start, kNone}}, b{{goal, kNone}};
  bool a_is_start = true;
  std::size_t budget = o.max_iters;
  while (budget > 0) {
    Vec6 qr;
    for (Eigen::Index j = 0; j < Vec6::RowsAtCompileTime; ++j) qr[j] = o.q_min[j] + unit(rng) * (o.q_max[j] - o.q_min[j]);
    --budget;
    std::size_t ia = 0, ib = 0;
    if (extend(a, qr, ia) != Ext::Trapped && connect(b, a[ia].q, ib, budget) == Ext::Reached) {
      // b[ib].q == a[ia].q exactly (Reached adds the target itself). Join the two chains at that node.
      const Tree& s = a_is_start ? a : b;
      const Tree& g = a_is_start ? b : a;
      const std::size_t si = a_is_start ? ia : ib, gi = a_is_start ? ib : ia;
      Path path = chain(s, si);
      const Path tail = chain(g, gi);  // goal..meet
      path.insert(path.end(), tail.rbegin() + 1, tail.rend());
      shortcut_path(ok, path, o, rng);
      return path;
    }
    std::swap(a, b);
    a_is_start = !a_is_start;
  }
  return std::nullopt;
}

}  // namespace kinguard
