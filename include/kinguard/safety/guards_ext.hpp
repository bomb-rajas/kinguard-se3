#pragma once
// Extra guardrails: acceleration, jerk, EE workspace box, singularity, capsule self-collision, keep-out box.
// Each returns a margin in the gate convention of gate.hpp: margin >= 0 passes, < 0 or NaN vetoes.
// Pure, noexcept, allocation-free (fixed-size Eigen). Not wired into SafetyGate yet: its Guard enum is closed at 7.
// Geometry is the nominal placeholder arm from poe.hpp; radii and boxes are caller-supplied.
#include "kinguard/kinematics/poe.hpp"
#include "kinguard/safety/gate.hpp"

#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace kinguard {

inline constexpr double kNanMargin = std::numeric_limits<double>::quiet_NaN();

// Arm points in metres: [0] joint-0 axis point (base origin), [1..5] joint-axis points, [6] EE origin.
// Link k is the segment [k, k+1].
using ChainPts = std::array<Vec3, 7>;

// Min that keeps NaN sticky. std::min would silently drop a NaN operand.
inline double fold_min(double m, double v) noexcept {
  return (std::isnan(m) || std::isnan(v)) ? kNanMargin : std::min(m, v);
}

inline bool radii_ok(const Vec6& r) noexcept { return r.allFinite() && (r.array() >= 0.0).all(); }

// Horizon within storage and every used waypoint finite (gate.hpp also checks unused slots; this does not need to).
inline bool chunk_ok(const Chunk& c) noexcept {
  if (c.horizon > kMaxHorizon) return false;
  for (std::size_t k = 0; k < c.horizon; ++k)
    if (!c.q[k].head<kArmDof>().allFinite()) return false;
  return true;
}

inline bool box_ok(const Vec3& lo, const Vec3& hi) noexcept {
  return lo.allFinite() && hi.allFinite() && (lo.array() <= hi.array()).all();
}

// Signed distance to an axis-aligned box: > 0 outside (distance to the box), <= 0 inside (minus the depth to the
// nearest face). Points on a face give 0. Caller must check box_ok first.
inline double point_box_sdf(const Vec3& p, const Vec3& lo, const Vec3& hi) noexcept {
  if (!p.allFinite()) return kNanMargin;
  const Vec3 d = (lo - p).cwiseMax(p - hi);
  return d.cwiseMax(0.0).norm() + std::min(d.maxCoeff(), 0.0);
}

// Closest distance between segments [p1,q1] and [p2,q2] (Ericson, Real-Time Collision Detection 5.1.9).
// NaN if any input is non-finite.
inline double segment_distance(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2) noexcept {
  if (!(p1.allFinite() && q1.allFinite() && p2.allFinite() && q2.allFinite())) return kNanMargin;
  constexpr double eps = 1e-12;  // squared-length threshold for a degenerate segment
  const Vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const double a = d1.squaredNorm(), e = d2.squaredNorm(), f = d2.dot(r);
  double s = 0.0, t = 0.0;
  if (a <= eps) {
    if (e > eps) t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= eps) {
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;
      s = denom > eps ? std::clamp((b * f - c * e) / denom, 0.0, 1.0) : 0.0;
      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }
  return (p1 + s * d1 - (p2 + t * d2)).norm();
}

// Joint-axis points at the pose of q, plus the EE origin. Same convention as link_min_z in poe.hpp.
inline void chain_points(const PoeModel& m, const Vec6& q, ChainPts& out) noexcept {
  Mat4 T = Mat4::Identity();
  for (std::size_t i = 0; i < kArmDof; ++i) {
    const Vec3 p = m.screws[i].head<3>().cross(m.screws[i].tail<3>());
    out[i] = (T * Eigen::Vector4d(p.x(), p.y(), p.z(), 1.0)).head<3>();
    T = T * se3_exp(m.screws[i] * q[i]);
  }
  out[6] = (T * m.M).topRightCorner<3, 1>();
}

// True if link a and link b have an endpoint in common (within 1e-9 m). NaN points compare false, so they are not skipped.
inline bool shares_joint_point(const ChainPts& X, std::size_t a, std::size_t b) noexcept {
  for (std::size_t i : {a, a + 1})
    for (std::size_t j : {b, b + 1})
      if ((X[i] - X[j]).squaredNorm() < 1e-18) return true;
  return false;
}

// Capsule self-collision margin over link pairs that are not adjacent and share no joint point.
// Adjacent links (a, a+1) are skipped. Links that share an axis point (placeholder wrist: X3 == X5) are rigidly
// joined there and are skipped too; without that, they touch at distance 0 and every positive radius vetoes.
// shortcut: a pair that touches at a point is excluded even if it is a real contact; upgrade to per-link radii
//           at the joint when the geometry is calibrated.
// Margin = min over checked pairs of (segment distance - (r_a + r_b)). Negative means the capsules overlap.
inline double capsule_points_margin(const ChainPts& X, const Vec6& r) noexcept {
  if (!radii_ok(r)) return kNanMargin;
  double m = std::numeric_limits<double>::infinity();
  for (std::size_t a = 0; a < 6; ++a)
    for (std::size_t b = a + 2; b < 6; ++b) {
      if (shares_joint_point(X, a, b)) continue;
      m = fold_min(m, segment_distance(X[a], X[a + 1], X[b], X[b + 1]) - (r[a] + r[b]));
    }
  return m;
}

// Previous waypoint sequence is [q_now, c.q[0], ..., c.q[H-1]]. q_now stands in for the sample before the chunk.
inline const JointVec& waypoint(const JointVec& q_now, const Chunk& c, std::size_t i) noexcept {
  return i == 0 ? q_now : c.q[i - 1];
}

// Discrete acceleration per joint: |second difference| / dt^2 over the sequence. Margin = min(a_max - |accel|).
// shortcut: first acceleration is taken from q_now as p[-1] with no p[-2], so start-of-chunk jerk is only seen via jerk_margin.
inline double accel_margin(const Vec6& a_max, double dt, const JointVec& q_now, const Chunk& c) noexcept {
  if (!(dt > 0.0 && std::isfinite(dt)) || !q_now.head<kArmDof>().allFinite() || !chunk_ok(c)) return kNanMargin;
  const double inv = 1.0 / (dt * dt);
  double m = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 2 <= c.horizon; ++i) {
    const JointVec& p0 = waypoint(q_now, c, i);
    const JointVec& p1 = waypoint(q_now, c, i + 1);
    const JointVec& p2 = waypoint(q_now, c, i + 2);
    for (std::size_t j = 0; j < kArmDof; ++j) m = fold_min(m, a_max[j] - std::abs(p2[j] - 2.0 * p1[j] + p0[j]) * inv);
  }
  return m;
}

// Discrete jerk per joint: |third difference| / dt^3 over the same sequence. Margin = min(j_max - |jerk|).
inline double jerk_margin(const Vec6& j_max, double dt, const JointVec& q_now, const Chunk& c) noexcept {
  if (!(dt > 0.0 && std::isfinite(dt)) || !q_now.head<kArmDof>().allFinite() || !chunk_ok(c)) return kNanMargin;
  const double inv = 1.0 / (dt * dt * dt);
  double m = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 3 <= c.horizon; ++i) {
    const JointVec& p0 = waypoint(q_now, c, i);
    const JointVec& p1 = waypoint(q_now, c, i + 1);
    const JointVec& p2 = waypoint(q_now, c, i + 2);
    const JointVec& p3 = waypoint(q_now, c, i + 3);
    for (std::size_t j = 0; j < kArmDof; ++j)
      m = fold_min(m, j_max[j] - std::abs(p3[j] - 3.0 * p2[j] + 3.0 * p1[j] - p0[j]) * inv);
  }
  return m;
}

// EE origin must stay inside the box [lo, hi]. Margin = min over waypoints of the distance to the nearest box face.
inline double workspace_margin(const PoeModel& m, const Vec3& lo, const Vec3& hi, const Chunk& c) noexcept {
  if (!box_ok(lo, hi) || !chunk_ok(c)) return kNanMargin;
  double out = std::numeric_limits<double>::infinity();
  ChainPts X;
  for (std::size_t k = 0; k < c.horizon; ++k) {
    chain_points(m, c.q[k].head<kArmDof>(), X);
    out = fold_min(out, -point_box_sdf(X[6], lo, hi));
  }
  return out;
}

// Keep-out box: every arm point (base, joint axes, EE) must stay outside [lo, hi]. Margin = min signed distance.
// shortcut: checks points only, so a link segment can pass through a thin box between samples; upgrade to segment-box distance.
inline double geofence_margin(const PoeModel& m, const Vec3& lo, const Vec3& hi, const Chunk& c) noexcept {
  if (!box_ok(lo, hi) || !chunk_ok(c)) return kNanMargin;
  double out = std::numeric_limits<double>::infinity();
  ChainPts X;
  for (std::size_t k = 0; k < c.horizon; ++k) {
    chain_points(m, c.q[k].head<kArmDof>(), X);
    for (const Vec3& p : X) out = fold_min(out, point_box_sdf(p, lo, hi));
  }
  return out;
}

// Minimum singular value of the 6x6 space Jacobian must stay >= sigma_floor. Margin = min(sigma_min - floor).
// shortcut: the twist mixes rad (omega) and m (v) units, so sigma_min depends on the length scale; upgrade to a
//           characteristic-length-weighted Jacobian before using sigma_floor on hardware.
inline double singularity_margin(const PoeModel& m, const Chunk& c, double sigma_floor) noexcept {
  if (!std::isfinite(sigma_floor) || !chunk_ok(c)) return kNanMargin;
  double out = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0; k < c.horizon; ++k) {
    const Eigen::Matrix<double, 6, 6> J = jacobian_space(m, c.q[k].head<kArmDof>());
    if (!J.allFinite()) return kNanMargin;
    const Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(J);
    out = fold_min(out, svd.singularValues()(kArmDof - 1) - sigma_floor);
  }
  return out;
}

// Capsule self-collision on the arm at every waypoint. r[k] is the radius of link k (metres).
inline double capsule_margin(const PoeModel& m, const Vec6& r, const Chunk& c) noexcept {
  if (!radii_ok(r) || !chunk_ok(c)) return kNanMargin;
  double out = std::numeric_limits<double>::infinity();
  ChainPts X;
  for (std::size_t k = 0; k < c.horizon; ++k) {
    chain_points(m, c.q[k].head<kArmDof>(), X);
    out = fold_min(out, capsule_points_margin(X, r));
  }
  return out;
}

}  // namespace kinguard
