#pragma once
// SE(3) exponential, Product-of-Exponentials FK and standard-DH FK for a 6-DoF arm.
// Geometry is NOMINAL (SO-101-like link lengths, not calibrated to any real unit).
#include "kinguard/math/quat.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace kinguard {

using Vec6 = Eigen::Matrix<double, 6, 1>;  // twist (omega, v) or joint vector
using Mat4 = Eigen::Matrix4d;

// Exponential of a twist xi = (omega, v). Scaled: omega = theta * axis.
inline Mat4 se3_exp(const Vec6& xi) noexcept {
  const Vec3 w = xi.head<3>();
  const Vec3 v = xi.tail<3>();
  const double th = w.norm();
  double A, B;  // V = I + A [w] + B [w]^2
  if (th < 1e-2) {
    const double t2 = th * th;
    A = 0.5 - t2 / 24.0 + t2 * t2 / 720.0;
    B = 1.0 / 6.0 - t2 / 120.0 + t2 * t2 / 5040.0;
  } else {
    A = (1.0 - std::cos(th)) / (th * th);
    B = (th - std::sin(th)) / (th * th * th);
  }
  const Mat3 W = hat(w);
  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() = so3_exp(w);
  T.topRightCorner<3, 1>() = (Mat3::Identity() + A * W + B * (W * W)) * v;
  return T;
}

// Inverse of se3_exp: the twist (omega, v) with exp(xi) = T. Uses so3_log and V^-1 (near-pi safe: tan(th/2) is huge there).
inline Vec6 se3_log(const Mat4& T) noexcept {
  const Vec3 w = so3_log(T.topLeftCorner<3, 3>());
  const double th = w.norm();
  const Mat3 W = hat(w);
  const double c = th < 1e-3 ? 1.0 / 12.0 + th * th / 720.0 : (1.0 - 0.5 * th / std::tan(0.5 * th)) / (th * th);
  const Mat3 Vinv = Mat3::Identity() - 0.5 * W + c * (W * W);
  Vec6 xi;
  xi << w, Vinv * T.topRightCorner<3, 1>();
  return xi;
}

// Adjoint of T on twists (omega, v): Ad_T = [[R, 0], [p^ R, R]]. Identity: exp(Ad_T xi) = T exp(xi) T^-1.
inline Eigen::Matrix<double, 6, 6> adjoint(const Mat4& T) noexcept {
  Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
  const Mat3 R = T.topLeftCorner<3, 3>();
  A.topLeftCorner<3, 3>() = R;
  A.bottomRightCorner<3, 3>() = R;
  A.bottomLeftCorner<3, 3>() = hat(T.topRightCorner<3, 1>()) * R;
  return A;
}

struct PoeModel {
  std::array<Vec6, 6> screws;  // space-frame screws S_i = (w_i, -w_i x p_i)
  Mat4 M;                      // home configuration
};

struct DhRow {
  double a, alpha, d;  // theta is the joint variable (no offset in this nominal arm)
};

// Nominal 6-DoF arm, standard DH. Lengths are placeholders in metres.
inline constexpr std::array<DhRow, 6> kNominalArmDh = {{
    {0.0, kPi/2, 0.10},   // base height
    {0.116, 0.0, 0.0},     // upper arm
    {0.135, 0.0, 0.0},     // forearm
    {0.0, kPi/2, 0.0},    // wrist pitch
    {0.0, -kPi/2, 0.0},   // wrist roll
    {0.0, 0.0, 0.05},      // tool offset
}};

inline Mat4 dh_transform(double theta, const DhRow& r) noexcept {
  const double ct = std::cos(theta), st = std::sin(theta);
  const double ca = std::cos(r.alpha), sa = std::sin(r.alpha);
  Mat4 T;
  T << ct, -st * ca, st * sa, r.a * ct,
       st, ct * ca, -ct * sa, r.a * st,
       0.0, sa, ca, r.d,
       0.0, 0.0, 0.0, 1.0;
  return T;
}

inline Mat4 fk_dh(const std::array<DhRow, 6>& rows, const Vec6& q) noexcept {
  Mat4 T = Mat4::Identity();
  for (std::size_t i = 0; i < 6; ++i) T = T * dh_transform(q[i], rows[i]);
  return T;
}

// Build the PoE model from the DH frames at q = 0: joint i rotates about z_{i-1}
// through the origin of frame i-1.
inline PoeModel poe_from_dh(const std::array<DhRow, 6>& rows) noexcept {
  PoeModel m;
  Mat4 F = Mat4::Identity();
  for (std::size_t i = 0; i < 6; ++i) {
    const Vec3 w = F.topLeftCorner<3, 3>().col(2);
    const Vec3 p = F.topRightCorner<3, 1>();
    m.screws[i] << w, -w.cross(p);
    F = F * dh_transform(0.0, rows[i]);
  }
  m.M = F;
  return m;
}

inline PoeModel nominal_arm_poe() noexcept { return poe_from_dh(kNominalArmDh); }

// PoE: T(q) = exp(S1 q1) ... exp(S6 q6) M
inline Mat4 fk_poe(const PoeModel& m, const Vec6& q) noexcept {
  Mat4 T = m.M;
  for (int i = 5; i >= 0; --i) T = se3_exp(m.screws[i] * q[i]) * T;
  return T;
}

// Space Jacobian (spatial twist = J qdot): column i = Ad(exp(S_0 q_0)...exp(S_{i-1} q_{i-1})) S_i.
inline Eigen::Matrix<double, 6, 6> jacobian_space(const PoeModel& m, const Vec6& q) noexcept {
  Eigen::Matrix<double, 6, 6> J;
  Mat4 T = Mat4::Identity();
  for (std::size_t i = 0; i < 6; ++i) {
    J.col(i) = adjoint(T) * m.screws[i];
    T = T * se3_exp(m.screws[i] * q[i]);
  }
  return J;
}

// Lowest z among joint axes 2..6 and the EE origin. Joint 1 is skipped: its axis is the base vertical through the
// origin, so its point sits at base height for every q. Axis point p_i = w_i x v_i (closest point to the origin,
// |w_i| = 1); joint i does not move it, so the prefix product up to i-1 is enough. NaN in -> NaN out.
inline double link_min_z(const PoeModel& m, const Vec6& q) noexcept {
  Mat4 T = Mat4::Identity();
  double zmin = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < 6; ++i) {
    if (i > 0) {
      const Vec3 p = m.screws[i].head<3>().cross(m.screws[i].tail<3>());
      const double z = (T * Eigen::Vector4d(p.x(), p.y(), p.z(), 1.0))(2);
      if (std::isnan(z)) return z;
      zmin = std::min(zmin, z);
    }
    T = T * se3_exp(m.screws[i] * q[i]);
  }
  const double ze = (T * m.M)(2, 3);
  return std::isnan(ze) ? ze : std::min(zmin, ze);
}

}  // namespace kinguard
