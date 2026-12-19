// Tests for the extra guards in guards_ext.hpp. Each guard: accept, reject, near-threshold boundary, NaN => veto.
// Also counts heap allocations on the guard hot path. Global operator new is replaced in this executable only
// (same pattern as test_noalloc.cpp, which is not edited).
#include "kinguard/safety/guards_ext.hpp"
#include "check.hpp"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <new>
#include <random>

namespace {
std::atomic<bool> g_armed{false};
std::atomic<std::size_t> g_allocs{0};
void* volatile g_sink = nullptr;

void* counted(std::size_t n) {
  if (g_armed.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  void* p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc{};
  return p;
}
void* counted_nothrow(std::size_t n) noexcept {
  if (g_armed.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  return std::malloc(n ? n : 1);
}
void* counted_aligned(std::size_t n, std::align_val_t al) {
  if (g_armed.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  void* p = nullptr;
  if (posix_memalign(&p, static_cast<std::size_t>(al), n ? n : 1) != 0) throw std::bad_alloc{};
  return p;
}
}  // namespace

void* operator new(std::size_t n) { return counted(n); }
void* operator new[](std::size_t n) { return counted(n); }
void* operator new(std::size_t n, const std::nothrow_t&) noexcept { return counted_nothrow(n); }
void* operator new[](std::size_t n, const std::nothrow_t&) noexcept { return counted_nothrow(n); }
void* operator new(std::size_t n, std::align_val_t al) { return counted_aligned(n, al); }
void* operator new[](std::size_t n, std::align_val_t al) { return counted_aligned(n, al); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { std::free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { std::free(p); }

using namespace kinguard;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Gate convention: a margin passes only if it is >= 0. NaN fails this test, so NaN is a veto.
bool passes(double m) noexcept { return m >= 0.0; }

// Chunk whose joint 0 follows xs; all other joints zero.
Chunk chunk0(std::initializer_list<double> xs) {
  Chunk c;
  c.horizon = xs.size();
  std::size_t k = 0;
  for (double x : xs) {
    c.q[k].setZero();
    c.q[k][0] = x;
    ++k;
  }
  return c;
}

Chunk chunk_const(const JointVec& q, std::size_t h) {
  Chunk c;
  c.horizon = h;
  for (std::size_t k = 0; k < h; ++k) c.q[k] = q;
  return c;
}

const Vec6 kQTest = (Vec6() << 0.0, 0.4, -0.6, 0.0, 0.2, 0.0).finished();

JointVec jv(const Vec6& q6) {
  JointVec q = JointVec::Zero();
  q.head<kArmDof>() = q6;
  return q;
}

void test_accel() {
  const Vec6 amax = Vec6::Constant(2.0);  // rad/s^2
  const double dt = 0.1;
  const JointVec z = JointVec::Zero();

  // Accept: constant velocity has zero acceleration, margin is the full limit.
  KG_CHECK(passes(accel_margin(amax, dt, z, chunk0({0.05, 0.10, 0.15}))));
  // Reject: step 0 -> 0 -> 0.0201 gives accel 0.0201/0.01 = 2.01 > 2.
  KG_CHECK(!passes(accel_margin(amax, dt, z, chunk0({0.0, 0.0201}))));
  // Boundary: 0.0199 gives accel 1.99 (accept), 0.0201 gives 2.01 (reject), both within 0.01 of the limit.
  KG_CHECK(passes(accel_margin(amax, dt, z, chunk0({0.0, 0.0199}))));
  // q_now is the sample before the chunk: q_now = 0.0201 then chunk {0, 0} gives second difference 0.0201 at step 0.
  JointVec qjump = z;
  qjump[0] = 0.0201;
  KG_CHECK(!passes(accel_margin(amax, dt, qjump, chunk0({0.0, 0.0}))));
  // NaN and invalid input veto.
  JointVec qn = z;
  qn[2] = kNaN;
  KG_CHECK(!passes(accel_margin(amax, dt, qn, chunk0({0.0, 0.0}))));
  Chunk nanc = chunk0({0.0, 0.0, 0.0});
  nanc.q[2][1] = kNaN;
  KG_CHECK(!passes(accel_margin(amax, dt, z, nanc)));
  KG_CHECK(!passes(accel_margin(amax, kNaN, z, chunk0({0.0, 0.0}))));
  KG_CHECK(!passes(accel_margin(amax, 0.0, z, chunk0({0.0, 0.0}))));
  Chunk big = chunk0({0.0, 0.0});
  big.horizon = kMaxHorizon + 1;
  KG_CHECK(!passes(accel_margin(amax, dt, z, big)));
  std::puts("  accel: accept, reject, boundary, NaN/horizon/dt veto: ok");
}

void test_jerk() {
  const Vec6 jmax = Vec6::Constant(100.0);  // rad/s^3
  const double dt = 0.1;
  const JointVec z = JointVec::Zero();

  // Accept: constant acceleration (quadratic positions 0.01*(k+1)^2) has zero jerk.
  KG_CHECK(passes(jerk_margin(jmax, dt, z, chunk0({0.01, 0.04, 0.09}))));
  // Reject: third difference 0.1001 / 0.001 = 100.1 > 100.
  KG_CHECK(!passes(jerk_margin(jmax, dt, z, chunk0({0.0, 0.0, 0.1001}))));
  // Boundary: 0.0999 gives 99.9 (accept), 0.1001 gives 100.1 (reject).
  KG_CHECK(passes(jerk_margin(jmax, dt, z, chunk0({0.0, 0.0, 0.0999}))));
  KG_CHECK(!passes(jerk_margin(jmax, dt, z, chunk0({0.0, 0.0, 0.1001}))));
  // NaN and invalid input veto.
  Chunk nanc = chunk0({0.0, 0.0, 0.0, 0.0});
  nanc.q[3][0] = kInf;
  KG_CHECK(!passes(jerk_margin(jmax, dt, z, nanc)));
  JointVec qn = z;
  qn[0] = kNaN;
  KG_CHECK(!passes(jerk_margin(jmax, dt, qn, chunk0({0.0, 0.0, 0.0}))));
  KG_CHECK(!passes(jerk_margin(jmax, -0.1, z, chunk0({0.0, 0.0, 0.0}))));
  std::puts("  jerk: accept (constant accel), reject, boundary, NaN/inf veto: ok");
}

void test_workspace() {
  const PoeModel model = nominal_arm_poe();
  const Chunk c = chunk_const(jv(kQTest), 1);
  const Vec3 ee = fk_poe(model, kQTest).topRightCorner<3, 1>();

  // Accept: 5 cm box around the EE.
  KG_CHECK(passes(workspace_margin(model, ee - Vec3::Constant(0.05), ee + Vec3::Constant(0.05), c)));
  // Reject: EE is 1 mm past the +x wall.
  Vec3 hi = ee + Vec3::Constant(0.05);
  hi.x() = ee.x() - 1e-3;
  KG_CHECK(!passes(workspace_margin(model, ee - Vec3::Constant(0.05), hi, c)));
  // Boundary: EE exactly 1e-9 inside (accept) and 1e-9 outside (reject) the +x wall.
  hi.x() = ee.x() + 1e-9;
  KG_CHECK(passes(workspace_margin(model, ee - Vec3::Constant(0.05), hi, c)));
  hi.x() = ee.x() - 1e-9;
  KG_CHECK(!passes(workspace_margin(model, ee - Vec3::Constant(0.05), hi, c)));
  // NaN and invalid input veto.
  const Vec3 box_lo = ee - Vec3::Constant(0.05), box_hi = ee + Vec3::Constant(0.05);
  Vec3 nanbox = box_lo;
  nanbox.y() = kNaN;
  KG_CHECK(!passes(workspace_margin(model, nanbox, box_hi, c)));
  KG_CHECK(!passes(workspace_margin(model, box_hi, box_lo, c)));  // lo > hi
  JointVec qn = jv(kQTest);
  qn[1] = kNaN;
  KG_CHECK(!passes(workspace_margin(model, box_lo, box_hi, chunk_const(qn, 1))));
  std::puts("  workspace: accept, reject, 1e-9 boundary, NaN/inf/lo>hi veto: ok");
}

void test_singularity() {
  const PoeModel model = nominal_arm_poe();
  const Chunk c = chunk_const(jv(kQTest), 1);
  // Independent sigma_min for this configuration.
  const Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(jacobian_space(model, kQTest));
  const double sigma = svd.singularValues()(5);
  KG_CHECK(sigma > 1e-3);

  // Accept: floor 1e-6 below sigma. Reject: floor 1e-6 above sigma.
  KG_CHECK(passes(singularity_margin(model, c, sigma - 1e-6)));
  KG_CHECK(!passes(singularity_margin(model, c, sigma + 1e-6)));

  // Rank-1 arm (every joint about the same z axis through the origin): sigma_min is 0, so any positive floor rejects.
  PoeModel rank1;
  for (auto& s : rank1.screws) s << 0.0, 0.0, 1.0, 0.0, 0.0, 0.0;
  rank1.M = Mat4::Identity();
  KG_CHECK(!passes(singularity_margin(rank1, chunk_const(jv(kQTest), 1), 1e-6)));

  // NaN and invalid input veto.
  KG_CHECK(!passes(singularity_margin(model, c, kNaN)));
  KG_CHECK(!passes(singularity_margin(model, c, kInf)));
  JointVec qn = jv(kQTest);
  qn[4] = kNaN;
  KG_CHECK(!passes(singularity_margin(model, chunk_const(qn, 1), 1e-6)));
  Chunk infc = c;
  infc.q[0][3] = kInf;
  KG_CHECK(!passes(singularity_margin(model, infc, 1e-6)));
  std::puts("  singularity: accept, reject, 1e-6 boundary, rank-1 reject, NaN/inf veto: ok");
}

void test_segment_distance() {
  const Vec3 O = Vec3::Zero();
  // Parallel, separated by 1.
  KG_CHECK(std::abs(segment_distance(O, Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(1, 1, 0)) - 1.0) < 1e-12);
  // End to end on a line, gap 1.
  KG_CHECK(std::abs(segment_distance(O, Vec3(1, 0, 0), Vec3(2, 0, 0), Vec3(3, 0, 0)) - 1.0) < 1e-12);
  // Skew lines, closest approach 2 at the midpoint.
  KG_CHECK(std::abs(segment_distance(O, Vec3(1, 0, 0), Vec3(0.5, -1, 2), Vec3(0.5, 1, 2)) - 2.0) < 1e-12);
  // Crossing segments.
  KG_CHECK(segment_distance(Vec3(-1, 0, 0), Vec3(1, 0, 0), Vec3(0, -1, 0), Vec3(0, 1, 0)) < 1e-12);
  // Point to segment, and point to point (both degenerate).
  KG_CHECK(std::abs(segment_distance(Vec3(0.5, 1, 0), Vec3(0.5, 1, 0), O, Vec3(1, 0, 0)) - 1.0) < 1e-12);
  KG_CHECK(std::abs(segment_distance(O, O, Vec3(0, 3, 4), Vec3(0, 3, 4)) - 5.0) < 1e-12);
  // NaN veto.
  KG_CHECK(!passes(segment_distance(Vec3(kNaN, 0, 0), Vec3(1, 0, 0), O, Vec3(1, 1, 0))));

  // Randomized check against dense sampling. Sampling can only overestimate the minimum.
  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  auto rv = [&]() { return Vec3(U(rng), U(rng), U(rng)); };
  for (int trial = 0; trial < 200; ++trial) {
    const Vec3 a0 = rv(), a1 = rv(), b0 = rv(), b1 = rv();
    const double exact = segment_distance(a0, a1, b0, b1);
    double brute = kInf;
    constexpr int N = 200;
    for (int i = 0; i <= N; ++i)
      for (int j = 0; j <= N; ++j) {
        const double s = static_cast<double>(i) / N, t = static_cast<double>(j) / N;
        brute = std::min(brute, (a0 + s * (a1 - a0) - (b0 + t * (b1 - b0))).norm());
      }
    KG_CHECK(exact <= brute + 1e-12);
    KG_CHECK(brute - exact < 0.05);
  }
  std::puts("  segment_distance: fixed cases, 200 random pairs vs dense sampling, NaN veto: ok");
}

void test_capsule_points() {
  // Link 0 and link 2 are 1 apart at (0,0,1)-(1,0,1). All other non-adjacent links are >= 19 apart.
  ChainPts X;
  X[0] = Vec3(0, 0, 0);
  X[1] = Vec3(0, 0, 1);
  X[2] = Vec3(1, 0, 1);
  X[3] = Vec3(1, 0, 20);
  X[4] = Vec3(1, 0, 40);
  X[5] = Vec3(1, 0, 60);
  X[6] = Vec3(1, 0, 80);
  Vec6 r = Vec6::Constant(0.1);
  r[0] = 0.4;
  r[2] = 0.4;
  // Accept: 1 - (0.4 + 0.4) = 0.2.
  KG_CHECK(passes(capsule_points_margin(X, r)));
  KG_CHECK(std::abs(capsule_points_margin(X, r) - 0.2) < 1e-12);
  // Boundary: radii sum exactly 1 (accept), 1 + 2e-6 (reject).
  r[0] = 0.5;
  r[2] = 0.5;
  KG_CHECK(passes(capsule_points_margin(X, r)));
  r[2] = 0.5 + 1e-6;
  KG_CHECK(!passes(capsule_points_margin(X, r)));
  // Reject: overlapping radii.
  r = Vec6::Constant(1.0);
  KG_CHECK(!passes(capsule_points_margin(X, r)));
  // NaN, inf, and negative radius veto.
  X[3][0] = kNaN;
  KG_CHECK(!passes(capsule_points_margin(X, Vec6::Constant(0.01))));
  X[3][0] = 1.0;
  Vec6 neg = Vec6::Constant(0.01);
  neg[4] = -0.01;
  KG_CHECK(!passes(capsule_points_margin(X, neg)));
  Vec6 infr = Vec6::Constant(0.01);
  infr[1] = kInf;
  KG_CHECK(!passes(capsule_points_margin(X, infr)));
  std::puts("  capsule pairs: accept 0.2, reject overlap, 1+/-1e-6 boundary, NaN/neg/inf veto: ok");
}

void test_capsule_model() {
  const PoeModel model = nominal_arm_poe();
  // Home pose (all zeros). Links 2 and 4 share the wrist point X3 == X5, so that pair is skipped. The nearest
  // remaining pair is link 0 (origin to (0,0,0.1)) and link 2 (from (0.116,0,0.1)): distance 0.116 m exactly.
  const Chunk home = chunk_const(JointVec::Zero(), 1);
  KG_CHECK(std::abs(capsule_margin(model, Vec6::Constant(0.01), home) - (0.116 - 0.02)) < 1e-9);
  KG_CHECK(passes(capsule_margin(model, Vec6::Constant(0.01), home)));
  KG_CHECK(!passes(capsule_margin(model, Vec6::Constant(0.06), home)));  // 2 * 0.06 > 0.116
  // A pose that is not the home pose: no longer vetoed at every radius (the coincident-point bug gave -2r).
  const Chunk c = chunk_const(jv(kQTest), 1);
  KG_CHECK(passes(capsule_margin(model, Vec6::Constant(0.01), c)));
  KG_CHECK(!passes(capsule_margin(model, Vec6::Constant(1.0), c)));  // 1 m capsules always overlap
  JointVec qn = jv(kQTest);
  qn[0] = kNaN;
  KG_CHECK(!passes(capsule_margin(model, Vec6::Zero(), chunk_const(qn, 1))));
  KG_CHECK(!passes(capsule_margin(model, Vec6::Constant(kNaN), c)));
  std::puts("  capsule model: home pose margin 0.116 - 2r exact, kQTest passes at 1 cm, 1 m vetoes, NaN veto: ok");
}

void test_geofence() {
  const PoeModel model = nominal_arm_poe();
  const Chunk c = chunk_const(jv(kQTest), 1);
  const Vec3 ee = fk_poe(model, kQTest).topRightCorner<3, 1>();

  // Accept: keep-out box far away.
  KG_CHECK(passes(geofence_margin(model, Vec3::Constant(5), Vec3::Constant(6), c)));
  // Reject: keep-out box contains the EE.
  KG_CHECK(!passes(geofence_margin(model, ee - Vec3::Constant(0.05), ee + Vec3::Constant(0.05), c)));
  // Point-level boundary: on the face is 0 (accept), 1e-9 outside accepts, 1e-9 inside rejects.
  const Vec3 lo(0, 0, 0), hi(1, 1, 1);
  KG_CHECK(passes(point_box_sdf(Vec3(1.0, 0.5, 0.5), lo, hi)) && point_box_sdf(Vec3(1.0, 0.5, 0.5), lo, hi) == 0.0);
  KG_CHECK(passes(point_box_sdf(Vec3(1.0 + 1e-9, 0.5, 0.5), lo, hi)));
  KG_CHECK(!passes(point_box_sdf(Vec3(1.0 - 1e-9, 0.5, 0.5), lo, hi)));
  KG_CHECK(std::abs(point_box_sdf(Vec3(2.0, 0.5, 0.5), lo, hi) - 1.0) < 1e-12);  // distance outside
  KG_CHECK(std::abs(point_box_sdf(Vec3(0.5, 0.5, 0.5), lo, hi) + 0.5) < 1e-12);  // depth inside
  // NaN and invalid box veto.
  JointVec qn = jv(kQTest);
  qn[2] = kNaN;
  KG_CHECK(!passes(geofence_margin(model, Vec3::Constant(5), Vec3::Constant(6), chunk_const(qn, 1))));
  KG_CHECK(!passes(geofence_margin(model, Vec3(kNaN, 0, 0), Vec3::Constant(6), c)));
  KG_CHECK(!passes(geofence_margin(model, Vec3::Constant(6), Vec3::Constant(5), c)));
  std::puts("  geofence: accept far box, reject box on EE, point boundary 1e-9, NaN/lo>hi veto: ok");
}

// Zero-allocation check: every new guard runs in a hot loop with inputs prepared before arming.
void test_noalloc() {
  // Positive control: the counter must see an allocation, otherwise the zero below means nothing.
  g_armed = true;
  g_sink = ::operator new(16);
  ::operator delete(g_sink);
  g_armed = false;
  KG_CHECK(g_allocs.load() == 1);
  std::puts("  positive control: explicit ::operator new counted (1): ok");

  const PoeModel model = nominal_arm_poe();
  const Chunk valid = chunk_const(jv(kQTest), kMaxHorizon);
  Chunk moving = valid;
  for (std::size_t k = 0; k < kMaxHorizon; ++k) moving.q[k][0] = 0.02 * static_cast<double>(k * k);
  Chunk nanc = valid;
  nanc.q[5][2] = kNaN;
  const Chunk* inputs[3] = {&valid, &moving, &nanc};
  const Vec3 lo = Vec3::Constant(-1.0), hi = Vec3::Constant(1.0);
  const Vec6 amax = Vec6::Constant(2.0), jmax = Vec6::Constant(100.0), rad = Vec6::Constant(0.01);

  constexpr int kIters = 10000;
  double sink = 0.0;
  g_allocs = 0;
  g_armed = true;
  for (int i = 0; i < kIters; ++i) {
    const Chunk& c = *inputs[i % 3];
    sink += accel_margin(amax, 0.02, jv(kQTest), c);
    sink += jerk_margin(jmax, 0.02, jv(kQTest), c);
    sink += workspace_margin(model, lo, hi, c);
    sink += geofence_margin(model, Vec3::Constant(5), Vec3::Constant(6), c);
    sink += singularity_margin(model, c, 1e-4);
    sink += capsule_margin(model, rad, c);
  }
  g_armed = false;
  const std::size_t allocs = g_allocs.load();
  std::printf("  6 guards x %d chunks: heap allocations = %zu (sink=%g)\n", kIters, allocs, sink);
  KG_CHECK(allocs == 0);
  std::puts("test_noalloc (guards_ext): all passed");
}

}  // namespace

int main() {
  std::puts("test_guards_ext");
  test_accel();
  test_jerk();
  test_workspace();
  test_singularity();
  test_segment_distance();
  test_capsule_points();
  test_capsule_model();
  test_geofence();
  test_noalloc();
  std::puts("test_guards_ext: all passed");
  return 0;
}
