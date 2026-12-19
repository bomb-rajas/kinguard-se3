// RRT-Connect in joint space: free-space connect, floor obstacle, unreachable goal, determinism, edge validation.
#include "kinguard/planning/rrt_connect.hpp"
#include "check.hpp"

#include <chrono>
#include <cstdio>
#include <random>

using namespace kinguard;

namespace {

const PoeModel kModel = nominal_arm_poe();
const Vec6 kQmin = Vec6::Constant(-2.0);
const Vec6 kQmax = Vec6::Constant(2.0);
constexpr double kFloor = 0.05;      // m; obstacle plane for the floor scenarios
constexpr double kFineRes = 1e-3;    // rad; independent check resolution, finer than the planner's 0.01

Vec6 random_q(std::mt19937_64& rng) {
  std::uniform_real_distribution<double> d(-2.0, 2.0);
  Vec6 q;
  for (int j = 0; j < 6; ++j) q[j] = d(rng);
  return q;
}

// Every edge of the path must be valid when re-checked at a resolution finer than the planner used.
void check_path(const Path& p, const ValidFn& ok, const Vec6& start, const Vec6& goal) {
  KG_CHECK(p.size() >= 2);
  KG_CHECK(p.front() == start && p.back() == goal);
  for (std::size_t i = 0; i + 1 < p.size(); ++i) KG_CHECK(edge_valid(ok, p[i], p[i + 1], kFineRes));
}

double path_length(const Path& p) {
  double L = 0.0;
  for (std::size_t i = 0; i + 1 < p.size(); ++i) L += (p[i + 1] - p[i]).norm();
  return L;
}

}  // namespace

int main() {
  std::puts("test_rrt");
  const ValidFn free_space = [](const Vec6&) { return true; };
  const ValidFn floor_ok = arm_validity(kModel, kFloor, kQmin, kQmax);
  RrtOptions base;
  base.q_min = kQmin;
  base.q_max = kQmax;

  // 1. Free-space connect.
  {
    std::mt19937_64 rng(7);
    int found = 0;
    for (int k = 0; k < 20; ++k) {
      const Vec6 s = random_q(rng), g = random_q(rng);
      RrtOptions o = base;
      o.seed = 100 + static_cast<std::uint64_t>(k);
      const auto p = rrt_connect(s, g, free_space, o);
      if (!p) continue;
      ++found;
      check_path(*p, free_space, s, g);
    }
    KG_CHECK(found == 20);
    std::printf("  free space: %d of 20 random pairs connected, paths edge-checked at %.0e rad: ok\n", found, kFineRes);
  }

  // 2. Floor-plane obstacle: pick a pair of floor-valid configs whose straight segment dips below the floor.
  Vec6 s, g;
  {
    std::mt19937_64 rng(11);
    bool got = false;
    for (int k = 0; k < 200000 && !got; ++k) {
      const Vec6 a = random_q(rng), b = random_q(rng);
      if (!floor_ok(a) || !floor_ok(b)) continue;
      if (!edge_valid(floor_ok, a, b, kFineRes)) {
        s = a;
        g = b;
        got = true;
      }
    }
    KG_CHECK(got);
    RrtOptions o = base;
    o.seed = 5;
    o.max_iters = 20000;
    const auto p = rrt_connect(s, g, floor_ok, o);
    KG_CHECK(p.has_value());
    check_path(*p, floor_ok, s, g);
    std::printf("  floor obstacle: direct segment blocked, path of %zu waypoints found, edge-checked: ok\n", p->size());
  }

  // 3. Unreachable goal: valid set is two slabs (q0 <= -0.5 or q0 >= 1.5) with no valid connection between them.
  {
    const ValidFn slabs = [](const Vec6& q) { return (q[0] <= -0.5 || q[0] >= 1.5) && q[0] >= -2.0 && q[0] <= 2.0; };
    RrtOptions o = base;
    o.max_iters = 3000;
    const Vec6 s = (Vec6() << -1.0, 0.0, 0.0, 0.0, 0.0, 0.0).finished();
    const Vec6 g = (Vec6() << 1.8, 0.0, 0.0, 0.0, 0.0, 0.0).finished();
    KG_CHECK(!rrt_connect(s, g, slabs, o).has_value());
    std::puts("  unreachable goal: nullopt within max_iters=3000: ok");
  }

  // 4. Determinism: same seed and inputs give the identical path; invalid endpoints give nullopt.
  {
    RrtOptions o = base;
    o.seed = 42;
    const auto p1 = rrt_connect(s, g, floor_ok, o);
    const auto p2 = rrt_connect(s, g, floor_ok, o);
    KG_CHECK(p1.has_value() && p2.has_value());
    KG_CHECK(p1->size() == p2->size());
    for (std::size_t i = 0; i < p1->size(); ++i) KG_CHECK((*p1)[i] == (*p2)[i]);
    std::puts("  determinism: same seed, identical path: ok");

    Vec6 bad = g;
    bad[0] = std::nan("");
    KG_CHECK(!rrt_connect(s, bad, floor_ok, o).has_value());
    KG_CHECK(!rrt_connect(s, g, [](const Vec6&) { return false; }, o).has_value());
    std::puts("  invalid start/goal or NaN goal: nullopt: ok");
  }

  // 5. Success rate and planning time over random pairs with the floor obstacle (printed, not thresholded).
  {
    constexpr int kPairs = 50;
    std::mt19937_64 rng(2026);
    int ok_pairs = 0, tried = 0, blocked = 0;
    double total_ms = 0.0, worst_ms = 0.0;
    while (tried < kPairs) {
      const Vec6 a = random_q(rng), b = random_q(rng);
      if (!floor_ok(a) || !floor_ok(b)) continue;
      ++tried;
      if (!edge_valid(floor_ok, a, b, kFineRes)) ++blocked;
      RrtOptions o = base;
      o.seed = static_cast<std::uint64_t>(tried);
      const auto t0 = std::chrono::steady_clock::now();
      const auto p = rrt_connect(a, b, floor_ok, o);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      total_ms += ms;
      if (ms > worst_ms) worst_ms = ms;
      if (p) {
        check_path(*p, floor_ok, a, b);
        ++ok_pairs;
      }
    }
    std::printf("  random floor-valid pairs: %d of %d solved (max_iters=%zu, floor_z=%.2f m, rng seed 2026)\n", ok_pairs,
                tried, base.max_iters, kFloor);
    std::printf("  direct segment blocked by floor for %d of %d pairs\n", blocked, tried);
    std::printf("  planning time (Release build, this host): mean %.2f ms, worst %.2f ms over %d pairs\n",
                total_ms / kPairs, worst_ms, kPairs);
  }

  // 6. Shortcut smoothing never lengthens a path and keeps every edge valid.
  {
    const Vec6 a = (Vec6() << -1.5, 0.0, 0.0, 0.0, 0.0, 0.0).finished();
    const Vec6 b = (Vec6() << 1.5, 0.3, -0.2, 0.1, 0.0, 0.0).finished();
    Path p{a, (a + b) * 0.5, b};
    const double before = path_length(p);
    std::mt19937_64 rng(3);
    RrtOptions o = base;
    shortcut_path(free_space, p, o, rng);
    KG_CHECK(p.size() == 2 && path_length(p) <= before + 1e-12);
    std::puts("  shortcut smoothing: collinear midpoint removed, length not increased: ok");
  }

  std::puts("test_rrt: all checks passed");
  return 0;
}
