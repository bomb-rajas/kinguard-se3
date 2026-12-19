#include "kinguard/safety/audit.hpp"
#include "kinguard/safety/gate.hpp"
#include "check.hpp"

#include <cstdio>
#include <limits>
#include <random>

using namespace kinguard;

namespace {

const PoeModel kModel = nominal_arm_poe();

State valid_state() {
  State s;
  s.q.setZero();
  s.q.head<6>() << 0.0, 0.4, -0.6, 0.0, 0.2, 0.0;
  return s;
}

Chunk hold_chunk(const State& s, double t) {
  Chunk c;
  c.horizon = kMaxHorizon;
  c.t_stamp = t;
  for (auto& q : c.q) q = s.q;
  return c;
}

Context ctx_at(double now) { return Context{now, now - 0.01}; }

double ee_z(const JointVec& q) { return fk_poe(kModel, q.head<6>())(2, 3); }

}  // namespace

// (1) NaN/Inf
static void test_guard_nonfinite() {
  const State s = valid_state();
  Chunk c = hold_chunk(s, 1.0);
  KG_CHECK(finite_chunk(c));
  c.q[3][2] = NAN;
  KG_CHECK(!finite_chunk(c));
  Chunk inf = hold_chunk(s, 1.0);
  inf.q[15][0] = INFINITY;
  KG_CHECK(!finite_chunk(inf));
  State bad = s;
  bad.q[1] = -INFINITY;
  KG_CHECK(!finite_state(bad));

  const Limits lim;
  const SafetyGate gate(lim, kModel);
  const GateVerdict v = gate.evaluate(s, c, ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered == guard_bit(Guard::NonFinite));
  KG_CHECK(gate.evaluate(bad, hold_chunk(s, 1.0), ctx_at(1.0)).verdict == Verdict::VetoRecover);
  std::puts("  guard 1 NaN/Inf: pass + veto: ok");
}

// (2) joint position limits
static void test_guard_position() {
  const State s = valid_state();
  Limits lim;
  Chunk ok = hold_chunk(s, 1.0);
  KG_CHECK(position_clamp(lim, ok) > 0.0);
  Chunk over = hold_chunk(s, 1.0);
  over.q[4][1] = 2.5;  // above q_max = 2.0
  KG_CHECK(position_clamp(lim, over) < 0.0);
  KG_CHECK(over.q[4][1] == 2.0);
  const SafetyGate gate(lim, kModel);
  const GateVerdict v = gate.evaluate(s, hold_chunk(s, 1.0), ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::Allow);
  Chunk c2 = hold_chunk(s, 1.0);
  c2.q[4][1] = 2.5;
  const GateVerdict v2 = gate.evaluate(s, c2, ctx_at(1.0));
  KG_CHECK(v2.verdict == Verdict::Projected);
  KG_CHECK(v2.triggered & guard_bit(Guard::Position));
  KG_CHECK(v2.projected.q[4][1] <= 2.0);
  std::puts("  guard 2 position limit: pass + clamp(Projected): ok");
}

// (3) velocity limit: |delta| <= v_max*dt = 0.02 rad per step
static void test_guard_velocity() {
  const State s = valid_state();
  const Limits lim;
  Chunk slow = hold_chunk(s, 1.0);
  for (std::size_t k = 0; k < slow.horizon; ++k) slow.q[k][0] = s.q[0] + 0.01 * (k + 1) * 0.5;  // 0.005/step
  KG_CHECK(velocity_clamp(lim, s.q, slow) > 0.0);

  Chunk fast = hold_chunk(s, 1.0);
  for (std::size_t k = 0; k < fast.horizon; ++k) fast.q[k][0] = s.q[0] + 0.06 * (k + 1);  // 0.06/step
  KG_CHECK(velocity_clamp(lim, s.q, fast) < 0.0);
  JointVec prev = s.q;
  for (std::size_t k = 0; k < fast.horizon; ++k) {
    KG_CHECK(std::abs(fast.q[k][0] - prev[0]) <= 0.02 + 1e-12);
    prev = fast.q[k];
  }
  std::puts("  guard 3 velocity: pass + scale-down: ok");
}

// (4) step-jump / teleport
static void test_guard_step_jump() {
  const State s = valid_state();
  const Limits lim;
  Chunk near = hold_chunk(s, 1.0);
  near.q[0][3] += 0.1;  // < 0.3
  KG_CHECK(step_jump_margin(lim, s.q, near) > 0.0);
  Chunk teleport = hold_chunk(s, 1.0);
  teleport.q[0][3] += 0.5;
  KG_CHECK(step_jump_margin(lim, s.q, teleport) < 0.0);
  const SafetyGate gate(lim, kModel);
  const GateVerdict v = gate.evaluate(s, teleport, ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered & guard_bit(Guard::StepJump));
  std::puts("  guard 4 step-jump: pass + veto: ok");
}

// (5) floor via FK: lowest joint axis or EE origin (placeholder geometry)
static void test_guard_floor() {
  const State s = valid_state();
  const double z = ee_z(s.q);
  const double zlink = link_min_z(kModel, s.q.head<6>());
  KG_CHECK(zlink <= z);
  Limits lim;
  lim.floor_z = zlink - 0.01;
  KG_CHECK(floor_margin(lim, kModel, hold_chunk(s, 1.0)) > 0.0);
  lim.floor_z = zlink + 0.01;
  KG_CHECK(floor_margin(lim, kModel, hold_chunk(s, 1.0)) < 0.0);
  // EE above the floor but a joint axis below it: the link check must veto (EE-only check would pass).
  if (z - zlink > 0.02) {
    lim.floor_z = 0.5 * (zlink + z);
    KG_CHECK(floor_margin(lim, kModel, hold_chunk(s, 1.0)) < 0.0);
  }
  const SafetyGate gate(lim, kModel);
  const GateVerdict v = gate.evaluate(s, hold_chunk(s, 1.0), ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered == guard_bit(Guard::Floor));
  std::printf("  guard 5 floor: base EE z = %.4f m, lowest link z = %.4f m; pass + veto: ok\n", z, zlink);
}

// (6) stale heartbeat / stale chunk stamp
static void test_guard_stale() {
  const State s = valid_state();
  const Limits lim;
  const SafetyGate gate(lim, kModel);
  KG_CHECK(gate.evaluate(s, hold_chunk(s, 1.0), Context{1.0, 0.95}).verdict == Verdict::Allow);
  const GateVerdict v = gate.evaluate(s, hold_chunk(s, 1.0), Context{1.0, 0.5});  // heartbeat 0.5 s old
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered == guard_bit(Guard::Stale));
  const GateVerdict v2 = gate.evaluate(s, hold_chunk(s, 0.5), Context{1.0, 0.99});  // stale chunk stamp
  KG_CHECK(v2.triggered == guard_bit(Guard::Stale));
  // Future stamps have negative age; they must veto, not pass as "fresh".
  const GateVerdict fut = gate.evaluate(s, hold_chunk(s, 1.5), Context{1.0, 0.99});  // chunk 0.5 s in the future
  KG_CHECK(fut.verdict == Verdict::VetoHold);
  KG_CHECK(fut.triggered == guard_bit(Guard::Stale));
  const GateVerdict fut_hb = gate.evaluate(s, hold_chunk(s, 1.0), Context{1.0, 1.5});  // heartbeat in the future
  KG_CHECK(fut_hb.triggered == guard_bit(Guard::Stale));
  std::puts("  guard 6 stale heartbeat / chunk stamp: pass + veto, future stamps veto: ok");
}

static void test_embodiment_and_integration() {
  const State s = valid_state();
  const Limits lim;
  const SafetyGate gate(lim, kModel);
  State wrong = s;
  wrong.dof = 7;
  KG_CHECK(gate.evaluate(wrong, hold_chunk(s, 1.0), ctx_at(1.0)).verdict == Verdict::VetoRecover);
  Chunk empty = hold_chunk(s, 1.0);
  empty.horizon = 0;
  KG_CHECK(gate.evaluate(s, empty, ctx_at(1.0)).triggered == guard_bit(Guard::Embodiment));
  const GateVerdict ok = gate.evaluate(s, hold_chunk(s, 1.0), ctx_at(1.0));
  KG_CHECK(ok.verdict == Verdict::Allow && ok.triggered == 0);
  std::puts("  embodiment check + valid hold chunk -> Allow: ok");
}

// NaN clock: NaN < 0 is false, so an unchecked NaN age would never trigger Stale.
static void test_nan_clock() {
  const State s = valid_state();
  const SafetyGate gate(Limits{}, kModel);
  const Chunk c = hold_chunk(s, 1.0);
  const Context bad[] = {Context{NAN, 0.99}, Context{1.0, NAN}, Context{INFINITY, 0.99}, Context{1.0, -INFINITY}};
  for (const Context& ctx : bad) {
    const GateVerdict v = gate.evaluate(s, c, ctx);
    KG_CHECK(v.verdict == Verdict::VetoHold);
    KG_CHECK(v.triggered == guard_bit(Guard::Stale));
  }
  std::puts("  NaN/Inf now or last_heartbeat -> Stale + VetoHold: ok");
}

// NaN chunk stamp, and garbage in slots beyond horizon (fail closed, never Allow).
static void test_nan_chunk_stamp_and_padding() {
  const State s = valid_state();
  const SafetyGate gate(Limits{}, kModel);
  const Chunk stamp = hold_chunk(s, NAN);
  const GateVerdict v = gate.evaluate(s, stamp, ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered == guard_bit(Guard::NonFinite));
  Chunk pad = hold_chunk(s, 1.0);
  pad.horizon = 4;
  pad.q[10][0] = NAN;
  KG_CHECK(gate.evaluate(s, pad, ctx_at(1.0)).verdict == Verdict::VetoHold);
  std::puts("  NaN t_stamp and NaN beyond horizon -> NonFinite + VetoHold: ok");
}

static void expect_invalid_limits(const Limits& lim) {
  const SafetyGate gate(lim, kModel);
  const State s = valid_state();
  const GateVerdict v = gate.evaluate(s, hold_chunk(s, 1.0), ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered == guard_bit(Guard::NonFinite));
}

// NaN config, and inverted bounds that would make std::clamp undefined.
static void test_nan_limits() {
  Limits a; a.q_min[2] = NAN; expect_invalid_limits(a);
  Limits b; b.q_max[0] = NAN; expect_invalid_limits(b);
  Limits c; c.v_max[4] = NAN; expect_invalid_limits(c);
  Limits d; d.dt = NAN; expect_invalid_limits(d);
  Limits e; e.step_jump_max = NAN; expect_invalid_limits(e);
  Limits f; f.floor_z = NAN; expect_invalid_limits(f);
  Limits g; g.heartbeat_timeout = NAN; expect_invalid_limits(g);
  Limits h; h.q_min[1] = 3.0; expect_invalid_limits(h);  // q_min > q_max
  Limits i; i.dt = -0.02; expect_invalid_limits(i);
  std::puts("  NaN or inverted Limits -> NonFinite + VetoHold: ok");
}

// Projected output is inside the joint box and every step is within v_max*dt.
static void test_projection_closure() {
  const Limits lim;
  const SafetyGate gate(lim, kModel);
  std::mt19937_64 rng(99);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  int projected = 0;
  for (int i = 0; i < 5000; ++i) {
    State s = valid_state();
    s.q[0] = 1.9 + 0.09 * (U(rng) + 1.0) * 0.5;  // state near the joint 0 upper limit (inside)
    Chunk c = hold_chunk(s, 1.0);
    JointVec prev = s.q;
    for (std::size_t k = 0; k < c.horizon; ++k) {  // walk with steps up to 0.03 rad: exceeds v_max*dt
      for (std::size_t j = 0; j < kArmDof; ++j) c.q[k][j] = prev[j] + 0.03 * U(rng);
      prev = c.q[k];
    }
    const GateVerdict v = gate.evaluate(s, c, ctx_at(1.0));
    if (v.verdict > Verdict::Projected) continue;
    ++projected;
    JointVec p = s.q;
    for (std::size_t k = 0; k < c.horizon; ++k) {
      for (std::size_t j = 0; j < kArmDof; ++j) {
        KG_CHECK(v.projected.q[k][j] >= lim.q_min[j] && v.projected.q[k][j] <= lim.q_max[j]);
        KG_CHECK(std::abs(v.projected.q[k][j] - p[j]) <= lim.v_max[j] * lim.dt + 1e-12);
      }
      p = v.projected.q[k];
    }
  }
  KG_CHECK(projected > 1000);  // the test must actually exercise Projected
  std::printf("  projection closure: %d Projected chunks, all inside limits and step-bounded: ok\n", projected);
}

// State already outside the joint box cannot be projected into a safe trajectory.
static void test_state_outside_limits() {
  const SafetyGate gate(Limits{}, kModel);
  State s = valid_state();
  s.q[3] = 2.1;  // above q_max
  const GateVerdict v = gate.evaluate(s, hold_chunk(valid_state(), 1.0), ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoRecover);
  KG_CHECK(v.triggered == guard_bit(Guard::Position));
  std::puts("  state outside joint box -> Position + VetoRecover: ok");
}

// Seeded fuzz. Oracle: if any input value is non-finite, the verdict must not be Allow.
static bool any_nonfinite(const State& s, const Chunk& c, const Context& ctx, const Limits& l) {
  if (!s.q.allFinite()) return true;
  if (!std::isfinite(c.t_stamp)) return true;
  for (const auto& q : c.q)
    if (!q.allFinite()) return true;
  if (!std::isfinite(ctx.now) || !std::isfinite(ctx.last_heartbeat)) return true;
  if (!l.q_min.allFinite() || !l.q_max.allFinite() || !l.v_max.allFinite()) return true;
  return !(std::isfinite(l.dt) && std::isfinite(l.step_jump_max) && std::isfinite(l.floor_z) &&
           std::isfinite(l.heartbeat_timeout));
}

static void test_fuzz_nonfinite() {
  std::mt19937_64 rng(20260101);
  std::uniform_real_distribution<double> U01(0.0, 1.0);
  const double specials[] = {NAN, INFINITY, -INFINITY, std::numeric_limits<double>::denorm_min(),
                             -std::numeric_limits<double>::denorm_min(), 1e300,
                             -std::numeric_limits<double>::max(), 0.0};
  const double rates[] = {0.0, 0.002, 0.02};
  auto maybe = [&](double& x, double rate) {
    if (U01(rng) < rate) x = specials[rng() % (sizeof(specials) / sizeof(specials[0]))];
  };
  constexpr int kIters = 20000;
  int nonfinite_iters = 0, finite_iters = 0, allow_finite = 0;
  for (int it = 0; it < kIters; ++it) {
    const double rate = rates[rng() % 3];
    State s = valid_state();
    Chunk c = hold_chunk(s, 1.0);
    Context ctx = ctx_at(1.0);
    Limits lim;
    for (std::size_t j = 0; j < kMaxDof; ++j) {
      maybe(s.q[j], rate);
      maybe(lim.q_min[j], rate);
      maybe(lim.q_max[j], rate);
      maybe(lim.v_max[j], rate);
    }
    for (auto& w : c.q)
      for (std::size_t j = 0; j < kMaxDof; ++j) maybe(w[j], rate);
    maybe(c.t_stamp, rate);
    maybe(ctx.now, rate);
    maybe(ctx.last_heartbeat, rate);
    maybe(lim.dt, rate);
    maybe(lim.step_jump_max, rate);
    maybe(lim.floor_z, rate);
    maybe(lim.heartbeat_timeout, rate);
    if (U01(rng) < rate) c.horizon = rng() % 20;  // includes out-of-range horizons
    if (U01(rng) < rate) s.dof = rng() % 10;

    const SafetyGate gate(lim, kModel);
    const GateVerdict v = gate.evaluate(s, c, ctx);
    if (any_nonfinite(s, c, ctx, lim)) {
      ++nonfinite_iters;
      KG_CHECK(v.verdict != Verdict::Allow);
    } else {
      ++finite_iters;
      if (v.verdict == Verdict::Allow) ++allow_finite;
    }
  }
  KG_CHECK(nonfinite_iters > 1000 && finite_iters > 1000);
  std::printf("  fuzz seed 20260101: %d iterations, %d with a non-finite input (none Allow), %d all-finite (%d Allow): ok\n",
              kIters, nonfinite_iters, finite_iters, allow_finite);
}

static void test_audit_ring() {
  AuditRing<4> ring;
  for (std::uint64_t i = 0; i < 10; ++i) {
    ring.push(AuditRecord{i, static_cast<double>(i), 0u, Verdict::Allow});
  }
  KG_CHECK(ring.size() == 4);
  KG_CHECK(ring.total() == 10);
  KG_CHECK(ring.at(0).seq == 6);  // oldest retained
  KG_CHECK(ring.at(3).seq == 9);  // newest
  std::puts("  audit ring wrap-around keeps newest 4 of 10: ok");
}

int main() {
  std::puts("test_safety");
  test_guard_nonfinite();
  test_guard_position();
  test_guard_velocity();
  test_guard_step_jump();
  test_guard_floor();
  test_guard_stale();
  test_embodiment_and_integration();
  test_audit_ring();
  test_nan_clock();
  test_nan_chunk_stamp_and_padding();
  test_nan_limits();
  test_projection_closure();
  test_state_outside_limits();
  test_fuzz_nonfinite();
  std::puts("test_safety: all passed");
  return 0;
}
