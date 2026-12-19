#pragma once
// Discrete control-barrier-function safety filter on joint velocity u for joint limits and the floor z >= floor_z.
// Floor rows use the same points as link_min_z (axis points of joints 2..6 and the EE origin).
// Joint rows are exact half-spaces: u_j >= -gamma (q - qmin)/dt and u_j <= gamma (qmax - q)/dt.
// Floor rows are linearized: a.u >= -gamma (z - floor)/dt with a = dz/dq from the space Jacobian.
// The linearization is approximate, so the output is checked on the real next state (joint limits and
// link_min_z). If that fails the command is backtracked toward zero, which is feasible because every b <= 0 at a safe state.
// shortcut: Dykstra runs a fixed iteration count, not to convergence; the exact next-state check keeps the output safe,
//           upgrade to a convergence test if the scale statistics show frequent backtracking.
#include "kinguard/kinematics/poe.hpp"

#include <array>
#include <cstddef>

namespace kinguard {

struct CbfParams {
  Vec6 q_min, q_max;
  double floor_z;
  double gamma;  // decay rate of the barrier
  double dt;     // control period
  int dykstra_iters;
};

// scale: 1 = projected command kept, (0,1) = backtracked, 0 = held (zero command).
struct CbfOutput {
  Vec6 u;
  double scale;
};

inline CbfOutput cbf_filter(const PoeModel& m, const CbfParams& p, const Vec6& q, const Vec6& u_nom) noexcept {
  constexpr std::size_t kJointSets = 12;
  constexpr std::size_t kFloorPoints = 6;
  constexpr std::size_t kSets = kJointSets + kFloorPoints;
  // Real next-state check: joint limits and the floor on link_min_z.
  const auto safe_at = [&](const Vec6& qn) {
    return (qn.array() >= p.q_min.array()).all() && (qn.array() <= p.q_max.array()).all() &&
           link_min_z(m, qn) >= p.floor_z;
  };
  if (!safe_at(q)) return {Vec6::Zero(), 0.0};  // unsafe input state: hold

  std::array<Vec6, kSets> a;
  std::array<double, kSets> b;
  for (Eigen::Index j = 0; j < 6; ++j) {
    const auto sj = static_cast<std::size_t>(j);
    Vec6 ej = Vec6::Zero();
    ej[j] = 1.0;
    a[2 * sj] = ej;
    b[2 * sj] = -p.gamma * (q[j] - p.q_min[j]) / p.dt;
    a[2 * sj + 1] = -ej;
    b[2 * sj + 1] = -p.gamma * (p.q_max[j] - q[j]) / p.dt;
  }
  // Floor rows: dz/dq_j for a point r is (w_j x r + v_j)_z for joints before the point, zero after.
  const Eigen::Matrix<double, 6, 6> J = jacobian_space(m, q);
  std::size_t row = kJointSets;
  const auto add_point = [&](const Vec3& r, Eigen::Index n_joints) {
    Vec6 aj = Vec6::Zero();
    for (Eigen::Index j = 0; j < n_joints; ++j) aj[j] = J(5, j) + J(0, j) * r.y() - J(1, j) * r.x();
    a[row] = aj;
    b[row] = -p.gamma * (r.z() - p.floor_z) / p.dt;
    ++row;
  };
  Mat4 T = Mat4::Identity();
  for (std::size_t i = 0; i < 6; ++i) {
    if (i > 0) {
      const Vec3 pa = m.screws[i].head<3>().cross(m.screws[i].tail<3>());
      add_point((T * Eigen::Vector4d(pa.x(), pa.y(), pa.z(), 1.0)).head<3>(), static_cast<Eigen::Index>(i));
    }
    T = T * se3_exp(m.screws[i] * q[static_cast<Eigen::Index>(i)]);
  }
  add_point((T * m.M).topRightCorner<3, 1>(), 6);

  // Dykstra: minimum-deviation projection of u_nom onto the intersection of {a.u >= b}.
  Vec6 x = u_nom;
  std::array<Vec6, kSets> inc;
  for (auto& v : inc) v.setZero();
  for (int it = 0; it < p.dykstra_iters; ++it) {
    for (std::size_t k = 0; k < kSets; ++k) {
      const Vec6 y = x + inc[k];
      const double ay = a[k].dot(y);
      const double n2 = a[k].squaredNorm();
      const Vec6 xn = (ay >= b[k] || n2 == 0.0) ? y : Vec6(y + ((b[k] - ay) / n2) * a[k]);
      inc[k] = y - xn;
      x = xn;
    }
  }
  // Exact next-state check; backtrack toward zero, which stays feasible.
  double s = 1.0;
  for (int k = 0; k <= 20; ++k, s *= 0.5) {
    const Vec6 u = s * x;
    if (safe_at(q + p.dt * u)) return {u, s};
  }
  return {Vec6::Zero(), 0.0};
}

}  // namespace kinguard
