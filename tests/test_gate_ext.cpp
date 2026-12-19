// Extended gate: the six extra guards run after the closed 7-guard SafetyGate, each enabled alone, each with a pass
// case and a veto case. Also: disabled guards change nothing, and evaluate_ext does not heap-allocate.
#include "kinguard/safety/gate_ext.hpp"
#include "check.hpp"

#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <new>

namespace {
bool g_armed = false;
std::size_t g_allocs = 0;
}  // namespace

void* operator new(std::size_t n) {
  if (g_armed) ++g_allocs;
  void* p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc{};
  return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace kinguard;

namespace {

// Floor is pushed far below the arm so only the extra guards under test can veto.
Limits open_limits() {
  Limits lim;
  lim.floor_z = -10.0;
  return lim;
}

const Vec6 kQ = (Vec6() << 0.0, 0.4, -0.6, 0.0, 0.2, 0.0).finished();  // same pose as test_guards_ext

// Waypoints that differ from kQ only in joint 0, one per entry.
Chunk chunk_j0(std::initializer_list<double> j0s) {
  Chunk c;
  c.horizon = j0s.size();
  c.t_stamp = 1.0;
  std::size_t k = 0;
  for (double d : j0s) {
    c.q[k].setZero();
    c.q[k].head<kArmDof>() = kQ;
    c.q[k][0] += d;
    ++k;
  }
  return c;
}

State state_kq() {
  State s;
  s.q.head<kArmDof>() = kQ;
  return s;
}

const Context kCtx{1.0, 1.0};

// Runs the gate with exactly one extra guard enabled, via a config the caller builds.
void expect_pass(const SafetyGate& g, const Chunk& c, const ExtConfig& x, ExtGuard which, const char* name) {
  const ExtVerdict v = evaluate_ext(g, state_kq(), c, kCtx, x);
  KG_CHECK(v.ext_triggered == 0);
  KG_CHECK(v.verdict == v.base.verdict);
  KG_CHECK(v.verdict == Verdict::Allow);
  KG_CHECK(v.ext_margin[static_cast<std::size_t>(which)] >= 0.0);
  std::printf("  %s: pass case allowed (margin %.6g)\n", name, v.ext_margin[static_cast<std::size_t>(which)]);
}

void expect_veto(const SafetyGate& g, const Chunk& c, const ExtConfig& x, ExtGuard which, const char* name) {
  const ExtVerdict v = evaluate_ext(g, state_kq(), c, kCtx, x);
  KG_CHECK(v.ext_triggered == ext_guard_bit(which));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.base.triggered == 0);  // the base 7-guard mask is untouched
  std::printf("  %s: veto case held (margin %.6g)\n", name, v.ext_margin[static_cast<std::size_t>(which)]);
}

void test_each_guard() {
  const PoeModel m = nominal_arm_poe();
  const SafetyGate g(open_limits(), m);
  const Vec3 ee = fk_poe(m, kQ).topRightCorner<3, 1>();

  // Accel: deltas 0.005, 0.01 rad over dt 0.02 give accel (0.015 - 2*0.005) / 0.02^2 = 12.5 rad/s^2.
  {
    ExtConfig ok, bad;
    ok.a_max = Vec6::Constant(20.0);
    bad.a_max = Vec6::Constant(10.0);
    const Chunk c = chunk_j0({0.005, 0.015});
    expect_pass(g, c, ok, ExtGuard::Accel, "accel");
    expect_veto(g, c, bad, ExtGuard::Accel, "accel");
  }
  // Jerk: third difference 0.002 rad over dt^3 = 8e-6 gives 250 rad/s^3.
  {
    ExtConfig ok, bad;
    ok.j_max = Vec6::Constant(1000.0);
    bad.j_max = Vec6::Constant(100.0);
    const Chunk c = chunk_j0({0.0, 0.0, 0.002});
    expect_pass(g, c, ok, ExtGuard::Jerk, "jerk");
    expect_veto(g, c, bad, ExtGuard::Jerk, "jerk");
  }
  // Workspace: EE inside a +-0.5 m box passes; a box that excludes the EE vetoes.
  {
    ExtConfig ok, bad;
    ok.workspace = Box{ee - Vec3::Constant(0.5), ee + Vec3::Constant(0.5)};
    bad.workspace = Box{ee + Vec3::Constant(0.1), ee + Vec3::Constant(0.2)};
    const Chunk c = chunk_j0({0.0});
    expect_pass(g, c, ok, ExtGuard::Workspace, "workspace");
    expect_veto(g, c, bad, ExtGuard::Workspace, "workspace");
  }
  // Singularity: sigma_min >= 0 always passes a zero floor; a huge floor vetoes.
  {
    ExtConfig ok, bad;
    ok.sigma_floor = 0.0;
    bad.sigma_floor = 1e6;
    const Chunk c = chunk_j0({0.0});
    expect_pass(g, c, ok, ExtGuard::Singularity, "singularity");
    expect_veto(g, c, bad, ExtGuard::Singularity, "singularity");
  }
  // Capsule: 1 cm links pass at this pose; 1 m capsules always overlap.
  {
    ExtConfig ok, bad;
    ok.capsule_radius = Vec6::Constant(0.01);
    bad.capsule_radius = Vec6::Constant(1.0);
    const Chunk c = chunk_j0({0.0});
    expect_pass(g, c, ok, ExtGuard::Capsule, "capsule");
    expect_veto(g, c, bad, ExtGuard::Capsule, "capsule");
  }
  // Geofence: a keep-out box far away passes; one around the EE vetoes.
  {
    ExtConfig ok, bad;
    ok.geofence = Box{ee + Vec3::Constant(1.0), ee + Vec3::Constant(2.0)};
    bad.geofence = Box{ee - Vec3::Constant(0.01), ee + Vec3::Constant(0.01)};
    const Chunk c = chunk_j0({0.0});
    expect_pass(g, c, ok, ExtGuard::Geofence, "geofence");
    expect_veto(g, c, bad, ExtGuard::Geofence, "geofence");
  }
}

void test_disabled_is_base() {
  const PoeModel m = nominal_arm_poe();
  const SafetyGate g(open_limits(), m);
  const Chunk c = chunk_j0({0.005, 0.015});
  const ExtVerdict v = evaluate_ext(g, state_kq(), c, kCtx, ExtConfig{});
  const GateVerdict b = g.evaluate(state_kq(), c, kCtx);
  KG_CHECK(v.verdict == b.verdict && v.base.triggered == b.triggered && v.ext_triggered == 0);
  for (double x : v.ext_margin) KG_CHECK(x == std::numeric_limits<double>::infinity());
  std::puts("  disabled extra guards: verdict identical to SafetyGate::evaluate, margins infinite: ok");
}

void test_base_veto_kept() {
  // Base VetoHold (stale heartbeat) must stay VetoHold even when no extra guard fires.
  const PoeModel m = nominal_arm_poe();
  const SafetyGate g(open_limits(), m);
  ExtConfig x;
  x.a_max = Vec6::Constant(1e6);
  const ExtVerdict v = evaluate_ext(g, state_kq(), chunk_j0({0.0}), Context{1.0, 0.0}, x);
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.base.triggered == guard_bit(Guard::Stale));
  KG_CHECK(v.ext_triggered == 0);
  std::puts("  base veto kept when extra guards pass: ok");
}

void test_noalloc() {
  const PoeModel m = nominal_arm_poe();
  const SafetyGate g(open_limits(), m);
  const Vec3 ee = fk_poe(m, kQ).topRightCorner<3, 1>();
  ExtConfig x;
  x.a_max = Vec6::Constant(20.0);
  x.j_max = Vec6::Constant(1000.0);
  x.workspace = Box{ee - Vec3::Constant(0.5), ee + Vec3::Constant(0.5)};
  x.sigma_floor = 0.0;
  x.capsule_radius = Vec6::Constant(0.01);
  x.geofence = Box{ee + Vec3::Constant(1.0), ee + Vec3::Constant(2.0)};
  const Chunk c = chunk_j0({0.005, 0.015, 0.02});
  const State s = state_kq();
  g_allocs = 0;
  g_armed = true;
  double sink = 0.0;
  for (int i = 0; i < 2000; ++i) sink += evaluate_ext(g, s, c, kCtx, x).ext_margin[0];
  g_armed = false;
  KG_CHECK(g_allocs == 0);
  std::printf("  evaluate_ext with all six guards x 2000: heap allocations = %zu (sink=%g)\n", g_allocs, sink);
}

}  // namespace

int main() {
  std::puts("test_gate_ext");
  test_each_guard();
  test_disabled_is_base();
  test_base_veto_kept();
  test_noalloc();
  std::puts("test_gate_ext: all passed");
  return 0;
}
