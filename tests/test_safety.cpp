#include "kinguard/safety/audit.hpp"
#include "kinguard/safety/gate.hpp"
#include "check.hpp"

#include <cstdio>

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

// (5) floor via FK on EE origin
static void test_guard_floor() {
  const State s = valid_state();
  const double z = ee_z(s.q);
  KG_CHECK(z > 0.0);  // base pose sits above the nominal floor
  Limits lim;
  lim.floor_z = z - 0.01;
  KG_CHECK(floor_margin(lim, kModel, hold_chunk(s, 1.0)) > 0.0);
  lim.floor_z = z + 0.01;
  KG_CHECK(floor_margin(lim, kModel, hold_chunk(s, 1.0)) < 0.0);
  const SafetyGate gate(lim, kModel);
  const GateVerdict v = gate.evaluate(s, hold_chunk(s, 1.0), ctx_at(1.0));
  KG_CHECK(v.verdict == Verdict::VetoHold);
  KG_CHECK(v.triggered == guard_bit(Guard::Floor));
  std::printf("  guard 5 floor: base EE z = %.4f m; pass (floor z-0.01) + veto (floor z+0.01): ok\n", z);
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
  std::puts("  guard 6 stale heartbeat / chunk stamp: pass + veto: ok");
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
  std::puts("test_safety: all passed");
  return 0;
}
