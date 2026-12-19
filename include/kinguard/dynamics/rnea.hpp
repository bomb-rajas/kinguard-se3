#pragma once
// Recursive Newton-Euler inverse dynamics for a serial chain of revolute joints given as DH rows.
// Joint k turns about z of its parent frame. tau = M(q) qdd + C(q, qd) qd + g(q) + friction, SI units.
// Link-k quantities are expressed in frame-k coordinates; P is the origin of frame k in frame k-1 coordinates.
#include "kinguard/kinematics/poe.hpp"

#include <array>
#include <cstddef>

namespace kinguard {

struct LinkInertia {
  double mass;
  Vec3 com;      // centre of mass in link frame
  Mat3 inertia;  // inertia about the centre of mass, link frame
};

inline const Vec3 kGravity(0.0, 0.0, -9.81);

// Placeholder inertial parameters for the nominal arm: masses at the frame origins with 0.01 I3 kg m^2 inertia
// (a point mass on a joint axis alone gives singular M), NOT identified.
inline const std::array<LinkInertia, 6> kNominalArmLinks = {{
    {0.30, Vec3::Zero(), 0.01 * Mat3::Identity()},
    {0.30, Vec3::Zero(), 0.01 * Mat3::Identity()},
    {0.20, Vec3::Zero(), 0.01 * Mat3::Identity()},
    {0.10, Vec3::Zero(), 0.01 * Mat3::Identity()},
    {0.10, Vec3::Zero(), 0.01 * Mat3::Identity()},
    {0.05, Vec3::Zero(), 0.01 * Mat3::Identity()},
}};

template <std::size_t N>
using NJointVec = Eigen::Matrix<double, N, 1>;

template <std::size_t N>
NJointVec<N> rnea(const std::array<DhRow, N>& rows, const std::array<LinkInertia, N>& links, const NJointVec<N>& q,
                 const NJointVec<N>& qd, const NJointVec<N>& qdd, const Vec3& gravity) noexcept {
  const Vec3 e3 = Vec3::UnitZ();
  std::array<Mat3, N> R;
  std::array<Vec3, N> P, w, wd, F, Nm;
  // Forward pass. Parent quantities start at the base: zero rates, base acceleration -g.
  Vec3 wp = Vec3::Zero(), wdp = Vec3::Zero(), ap = -gravity;
  for (std::size_t k = 0; k < N; ++k) {
    const Mat4 A = dh_transform(q[k], rows[k]);
    R[k] = A.topLeftCorner<3, 3>();
    P[k] = A.topRightCorner<3, 1>();
    const Vec3 Wz = wp + qd[k] * e3;  // joint axis is the parent z axis
    const Vec3 Az = wdp + qdd[k] * e3 + wp.cross(qd[k] * e3);
    const Vec3 Ao = ap + Az.cross(P[k]) + Wz.cross(Wz.cross(P[k]));  // origin acceleration, parent coords
    const Mat3 Rt = R[k].transpose();
    w[k] = Rt * Wz;
    wd[k] = Rt * Az;
    const Vec3 ad = Rt * Ao;
    const Vec3& s = links[k].com;
    const Vec3 ac = ad + wd[k].cross(s) + w[k].cross(w[k].cross(s));  // COM acceleration
    F[k] = links[k].mass * ac;
    // Moment about the frame origin: inertia about COM plus s x F from the COM offset.
    Nm[k] = links[k].inertia * wd[k] + w[k].cross(links[k].inertia * w[k]) + s.cross(F[k]);
    wp = w[k];
    wdp = wd[k];
    ap = ad;
  }
  // Backward pass: f, n are the wrench the parent applies on link k, about its origin, link-k coordinates.
  NJointVec<N> tau;
  std::array<Vec3, N> f, n;
  for (std::size_t k = N; k-- > 0;) {
    if (k + 1 < N) {
      const Vec3 Rf = R[k + 1] * f[k + 1];
      f[k] = F[k] + Rf;
      n[k] = Nm[k] + R[k + 1] * n[k + 1] + P[k + 1].cross(Rf);
    } else {
      f[k] = F[k];
      n[k] = Nm[k];
    }
    // Torque: moment about the joint axis through the parent origin, i.e. the axis component of n + off x f.
    const Vec3 axis = R[k].transpose() * e3;
    const Vec3 off = R[k].transpose() * P[k];
    tau[static_cast<Eigen::Index>(k)] = axis.dot(n[k] + off.cross(f[k]));
  }
  return tau;
}

// Mass matrix by unit-acceleration passes with zero velocity and gravity.
template <std::size_t N>
Eigen::Matrix<double, N, N> mass_matrix(const std::array<DhRow, N>& rows, const std::array<LinkInertia, N>& links,
                                        const NJointVec<N>& q) noexcept {
  Eigen::Matrix<double, N, N> M;
  const NJointVec<N> zero = NJointVec<N>::Zero();
  for (std::size_t j = 0; j < N; ++j) {
    NJointVec<N> e = zero;
    e[static_cast<Eigen::Index>(j)] = 1.0;
    M.col(static_cast<Eigen::Index>(j)) = rnea<N>(rows, links, q, zero, e, Vec3::Zero());
  }
  return M;
}

// Viscous + Coulomb friction: viscous * qd + coulomb * sign(qd), with sign(0) = 0.
// shortcut: no Stribeck or static-friction band, add when the identified friction model needs it.
template <typename Derived>
typename Eigen::MatrixBase<Derived>::PlainObject friction_torque(const Eigen::MatrixBase<Derived>& qd, double viscous,
                                                                 double coulomb) noexcept {
  return viscous * qd + coulomb * qd.unaryExpr([](double x) { return static_cast<double>((x > 0.0) - (x < 0.0)); });
}

}  // namespace kinguard
