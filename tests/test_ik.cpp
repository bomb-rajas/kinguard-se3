// Damped-least-squares IK: FK round-trip on random reachable targets.
#include "kinguard/kinematics/ik.hpp"
#include "check.hpp"

#include <algorithm>
#include <cstdio>
#include <random>

using namespace kinguard;

static double pose_err(const Mat4& a, const Mat4& b) { return (a - b).norm(); }

int main() {
  std::puts("test_ik");
  const PoeModel m = nominal_arm_poe();
  std::mt19937_64 rng(20260101);
  std::uniform_real_distribution<double> q_dist(-1.2, 1.2), n_dist(-0.3, 0.3);

  // Exact start: zero iterations.
  {
    const Vec6 q = (Vec6() << 0.1, -0.4, 0.7, 0.0, 0.3, -0.2).finished();
    const IkResult r = ik_dls(m, fk_poe(m, q), q);
    KG_CHECK(r.converged && r.iters == 0);
    std::puts("  exact start converges in 0 iterations: ok");
  }

  // Random reachable targets (FK of random q), start 0.3 rad away in every joint.
  constexpr int kTrials = 200;
  int converged = 0;
  double worst = 0.0;
  for (int k = 0; k < kTrials; ++k) {
    Vec6 qt, q0;
    for (int i = 0; i < 6; ++i) {
      qt[i] = q_dist(rng);
      q0[i] = qt[i] + n_dist(rng);
    }
    const Mat4 target = fk_poe(m, qt);
    const IkResult r = ik_dls(m, target, q0);
    // Independent check: forward kinematics of the returned q must reproduce the target.
    const double e = pose_err(fk_poe(m, r.q), target);
    if (r.converged) {
      ++converged;
      worst = std::max(worst, e);
      KG_CHECK(e < 1e-7);
    }
  }
  std::printf("  FK round-trip, %d random targets: converged %d, worst pose error of converged %.3e\n", kTrials,
              converged, worst);
  KG_CHECK(converged >= kTrials * 9 / 10);

  // Joint limits: a target that is reachable inside the box converges from a start outside it (start is projected).
  {
    IkOptions o;
    o.q_min = Vec6::Constant(-0.2);
    o.q_max = Vec6::Constant(0.2);
    const Vec6 qt = (Vec6() << 0.1, -0.1, 0.1, 0.05, -0.05, 0.1).finished();
    const IkResult r = ik_dls(m, fk_poe(m, qt), Vec6::Constant(0.5), o);
    KG_CHECK(r.converged);
    KG_CHECK((r.q.array() >= -0.2).all() && (r.q.array() <= 0.2).all());
    KG_CHECK(pose_err(fk_poe(m, r.q), fk_poe(m, qt)) < 1e-7);
    std::puts("  joint limits: in-box target converges from out-of-box start, result inside the box: ok");
  }
  // Joint limits: a target that needs joint 0 = 0.5 rad cannot be reached with joint 0 <= 0.2. The result stays
  // inside the box and is reported as not converged.
  {
    IkOptions o;
    o.q_min = Vec6::Constant(-0.2);
    o.q_max = Vec6::Constant(0.2);
    const Vec6 qt = (Vec6() << 0.5, 0.0, 0.0, 0.0, 0.0, 0.0).finished();
    const IkResult r = ik_dls(m, fk_poe(m, qt), Vec6::Zero(), o);
    KG_CHECK((r.q.array() >= -0.2).all() && (r.q.array() <= 0.2).all());
    KG_CHECK(!r.converged);
    std::puts("  joint limits: unreachable-in-box target stays inside the box and does not converge: ok");
  }

  std::puts("test_ik: all passed");
  return 0;
}
