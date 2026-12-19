// Control-barrier-function safety filter: floor plane (via link_min_z) and joint limits.
// Property: for any safe state and any nominal command, the returned command keeps the next state safe.
#include "kinguard/safety/cbf.hpp"
#include "check.hpp"

#include <cmath>
#include <cstdio>
#include <random>

using namespace kinguard;

static CbfParams params() {
  CbfParams p;
  p.q_min.setConstant(-2.0);
  p.q_max.setConstant(2.0);
  p.floor_z = 0.0;
  p.gamma = 0.5;
  p.dt = 0.001;
  p.dykstra_iters = 100;
  return p;
}

static bool safe_next(const PoeModel& m, const CbfParams& p, const Vec6& q_next) {
  return (q_next.array() >= p.q_min.array()).all() && (q_next.array() <= p.q_max.array()).all() &&
         link_min_z(m, q_next) >= p.floor_z;
}

int main() {
  std::puts("test_cbf");
  const PoeModel m = nominal_arm_poe();
  const CbfParams p = params();
  std::mt19937_64 rng(20260101);
  std::uniform_real_distribution<double> q_dist(-2.0, 2.0), u_dist(-20.0, 20.0);

  // Safe start, zero nominal: zero out.
  Vec6 q_safe = Vec6::Zero();
  q_safe[1] = 0.6;
  q_safe[2] = -0.8;
  const CbfOutput z = cbf_filter(m, p, q_safe, Vec6::Zero());
  KG_CHECK(z.u.isZero() && z.scale == 1.0);

  // A small nominal command that is already safe passes through unchanged.
  const Vec6 small = (Vec6() << 0.01, -0.02, 0.01, 0.0, 0.0, 0.01).finished();
  const CbfOutput s = cbf_filter(m, p, q_safe, small);
  KG_CHECK((s.u - small).cwiseAbs().maxCoeff() < 1e-12 && s.scale == 1.0);
  std::puts("  identity on safe nominal, zero on zero: ok");

  // Property: random safe states, large random nominal commands.
  int trials = 0, modified = 0, scaled = 0, held = 0;
  while (trials < 5000) {
    Vec6 q;
    for (int i = 0; i < 6; ++i) q[i] = q_dist(rng);
    if (!(link_min_z(m, q) >= p.floor_z + 1e-3)) continue;  // safe start, rejection-sampled
    Vec6 un;
    for (int i = 0; i < 6; ++i) un[i] = u_dist(rng);
    const CbfOutput o = cbf_filter(m, p, q, un);
    KG_CHECK(o.u.allFinite());
    KG_CHECK(safe_next(m, p, q + p.dt * o.u));
    ++trials;
    if ((o.u - un).cwiseAbs().maxCoeff() > 1e-12) ++modified;
    if (o.scale < 1.0) ++scaled;
    if (o.scale == 0.0) ++held;
  }
  std::printf("  property: %d random safe states, output keeps next state inside limits and above floor\n", trials);
  std::printf("  nominal modified %d, backtracked (scale<1) %d, held (scale=0) %d\n", modified, scaled, held);
  KG_CHECK(modified > 0);

  // Joint-limit case: at q_max, a command that drives further out must be clipped to zero outward motion.
  Vec6 at_max = Vec6::Zero();
  at_max[0] = 1.99;
  Vec6 push = Vec6::Zero();
  push[0] = 50.0;
  const CbfOutput j = cbf_filter(m, p, at_max, push);
  KG_CHECK(j.u[0] <= p.gamma * (p.q_max[0] - at_max[0]) / p.dt + 1e-9);
  KG_CHECK(safe_next(m, p, at_max + p.dt * j.u));
  std::printf("  joint limit: u_0 for nominal 50.0 at q_0 = 1.99 is %.6f (bound %.6f)\n", j.u[0],
              p.gamma * (p.q_max[0] - at_max[0]) / p.dt);
  // Floor case: lowest point 0 to 0.01 above the floor, command descending along the numeric gradient of link_min_z.
  Vec6 qf = Vec6::Zero();
  bool found = false;
  for (int t = 0; t < 2000000 && !found; ++t) {
    for (int i = 0; i < 6; ++i) qf[i] = q_dist(rng);
    const double zf = link_min_z(m, qf);
    found = zf > p.floor_z + 1e-4 && zf < p.floor_z + 0.01;
  }
  KG_CHECK(found);
  Vec6 grad;
  for (int i = 0; i < 6; ++i) {
    Vec6 qp = qf, qm = qf;
    qp[i] += 1e-6;
    qm[i] -= 1e-6;
    grad[i] = (link_min_z(m, qp) - link_min_z(m, qm)) / 2e-6;
  }
  KG_CHECK(grad.norm() > 0.0);
  const Vec6 down = -1e4 * grad / grad.norm();  // large descending command, so the floor row must bind
  const CbfOutput fl = cbf_filter(m, p, qf, down);
  const double z0 = link_min_z(m, qf);
  const double dz_bound = -p.gamma * (z0 - p.floor_z) / p.dt;  // allowed dz/dt on the floor row
  const double dz_out = grad.dot(fl.u);                        // linearized dz/dt of the filtered command
  std::printf("  floor case: z = %.6f, dz/dt of nominal %.3f, filtered %.6f, bound %.6f, scale %.6f\n", z0,
              grad.dot(down), dz_out, dz_bound, fl.scale);
  KG_CHECK((fl.u - down).cwiseAbs().maxCoeff() > 1e-9);
  KG_CHECK(dz_out >= dz_bound - 1e-6 * (1.0 + std::fabs(dz_bound)));
  KG_CHECK(link_min_z(m, qf + p.dt * fl.u) >= p.floor_z);
  KG_CHECK(safe_next(m, p, qf + p.dt * fl.u));

  // Backtrack case: same state, Dykstra disabled, so the raw command must be backtracked to a safe step.
  CbfParams p0 = p;
  p0.dykstra_iters = 0;
  const CbfOutput bt = cbf_filter(m, p0, qf, down);
  std::printf("  backtrack case (dykstra 0): scale %.6f, next state safe %d\n", bt.scale,
              static_cast<int>(safe_next(m, p, qf + p.dt * bt.u)));
  KG_CHECK(bt.scale < 1.0 && safe_next(m, p, qf + p.dt * bt.u));
  std::puts("test_cbf: all passed");
  return 0;
}
