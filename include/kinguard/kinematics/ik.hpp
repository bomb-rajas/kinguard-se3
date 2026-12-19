#pragma once
// Damped-least-squares IK on the PoE model. Joint limits are not enforced here (see cbf.hpp for the filter).
#include "kinguard/kinematics/poe.hpp"

#include <cmath>
#include <limits>

namespace kinguard {

struct IkOptions {
  double damping = 1e-2;  // lambda: dq = J^T (J J^T + lambda^2 I)^-1 e
  double tol = 1e-9;      // converged when ||e|| < tol, e = log(T_target T(q)^-1)
  int max_iter = 200;
};

struct IkResult {
  Vec6 q;
  bool converged;
  int iters;
  double err;  // ||e|| at the returned q
};

inline IkResult ik_dls(const PoeModel& m, const Mat4& target, Vec6 q, const IkOptions& o = {}) noexcept {
  using Mat6 = Eigen::Matrix<double, 6, 6>;
  const Mat6 I6 = Mat6::Identity();
  const double lam2 = o.damping * o.damping;
  IkResult r{q, false, 0, std::numeric_limits<double>::infinity()};
  for (int it = 0; it <= o.max_iter; ++it) {
    const Vec6 e = se3_log(target * fk_poe(m, q).inverse());
    r.q = q;
    r.iters = it;
    r.err = e.norm();
    if (!std::isfinite(r.err)) break;  // NaN in, NaN out: report not converged
    if (r.err < o.tol) {
      r.converged = true;
      return r;
    }
    if (it == o.max_iter) break;
    const Mat6 J = jacobian_space(m, q);
    const Eigen::LDLT<Mat6> ldlt(J * J.transpose() + lam2 * I6);
    q += J.transpose() * ldlt.solve(e);
  }
  return r;
}

}  // namespace kinguard
