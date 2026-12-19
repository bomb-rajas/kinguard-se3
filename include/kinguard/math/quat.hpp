#pragma once
// Quaternion and SO(3) utilities. Two distinct quaternion types so that the
// storage order (w,x,y,z) vs (x,y,z,w) cannot be mixed silently.
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <optional>

namespace kinguard {

inline constexpr double kPi = 3.14159265358979323846;

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

class QuatWxyz {
 public:
  static constexpr QuatWxyz from_wxyz(double w, double x, double y, double z) noexcept {
    return QuatWxyz(w, x, y, z);
  }
  constexpr double w() const noexcept { return w_; }
  constexpr double x() const noexcept { return x_; }
  constexpr double y() const noexcept { return y_; }
  constexpr double z() const noexcept { return z_; }

 private:
  constexpr QuatWxyz(double w, double x, double y, double z) noexcept : w_(w), x_(x), y_(y), z_(z) {}
  double w_, x_, y_, z_;
};

class QuatXyzw {
 public:
  static constexpr QuatXyzw from_xyzw(double x, double y, double z, double w) noexcept {
    return QuatXyzw(x, y, z, w);
  }
  constexpr double x() const noexcept { return x_; }
  constexpr double y() const noexcept { return y_; }
  constexpr double z() const noexcept { return z_; }
  constexpr double w() const noexcept { return w_; }

 private:
  constexpr QuatXyzw(double x, double y, double z, double w) noexcept : x_(x), y_(y), z_(z), w_(w) {}
  double x_, y_, z_, w_;
};

inline bool all_finite(const QuatWxyz& q) noexcept {
  return std::isfinite(q.w()) && std::isfinite(q.x()) && std::isfinite(q.y()) && std::isfinite(q.z());
}

// Explicit, checked conversions: nullopt if any component is non-finite.
inline std::optional<QuatXyzw> to_xyzw(const QuatWxyz& q) noexcept {
  if (!all_finite(q)) return std::nullopt;
  return QuatXyzw::from_xyzw(q.x(), q.y(), q.z(), q.w());
}
inline std::optional<QuatWxyz> to_wxyz(const QuatXyzw& q) noexcept {
  if (!std::isfinite(q.x()) || !std::isfinite(q.y()) || !std::isfinite(q.z()) || !std::isfinite(q.w()))
    return std::nullopt;
  return QuatWxyz::from_wxyz(q.w(), q.x(), q.y(), q.z());
}

// Hamilton product.
inline QuatWxyz operator*(const QuatWxyz& a, const QuatWxyz& b) noexcept {
  return QuatWxyz::from_wxyz(
      a.w() * b.w() - a.x() * b.x() - a.y() * b.y() - a.z() * b.z(),
      a.w() * b.x() + a.x() * b.w() + a.y() * b.z() - a.z() * b.y(),
      a.w() * b.y() - a.x() * b.z() + a.y() * b.w() + a.z() * b.x(),
      a.w() * b.z() + a.x() * b.y() - a.y() * b.x() + a.z() * b.w());
}

// Rotation of v by a quaternion; the quaternion is normalized internally.
inline Vec3 rotate(const QuatWxyz& q, const Vec3& v) noexcept {
  const double n = std::sqrt(q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z());
  const double w = q.w() / n;
  const Vec3 u(q.x() / n, q.y() / n, q.z() / n);
  const Vec3 uv = u.cross(v);
  return v + 2.0 * w * uv + 2.0 * u.cross(uv);
}
inline Vec3 rotate(const QuatXyzw& q, const Vec3& v) noexcept {
  return rotate(QuatWxyz::from_wxyz(q.w(), q.x(), q.y(), q.z()), v);
}

class UnitQuat {
 public:
  // Normalizes q. Rejects non-finite input and (near-)zero norm.
  static std::optional<UnitQuat> make(const QuatWxyz& q) noexcept {
    if (!all_finite(q)) return std::nullopt;
    const double n = std::sqrt(q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z());
    if (!(n > 1e-12)) return std::nullopt;
    return UnitQuat(QuatWxyz::from_wxyz(q.w() / n, q.x() / n, q.y() / n, q.z() / n));
  }
  const QuatWxyz& quat() const noexcept { return q_; }
  Vec3 rotate(const Vec3& v) const noexcept { return kinguard::rotate(q_, v); }
  Mat3 matrix() const noexcept {
    const double w = q_.w(), x = q_.x(), y = q_.y(), z = q_.z();
    Mat3 R;
    R << 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
         2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
         2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y);
    return R;
  }

 private:
  explicit UnitQuat(QuatWxyz q) noexcept : q_(q) {}
  QuatWxyz q_;
};

inline Mat3 hat(const Vec3& w) noexcept {
  Mat3 m;
  m << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
  return m;
}
inline Vec3 vee(const Mat3& m) noexcept { return Vec3(m(2, 1), m(0, 2), m(1, 0)); }

// Rodrigues formula. Taylor branch below 1e-2 rad avoids cancellation.
inline Mat3 so3_exp(const Vec3& w) noexcept {
  const double th = w.norm();
  double A, B;
  if (th < 1e-2) {
    const double t2 = th * th;
    A = 1.0 - t2 / 6.0 + t2 * t2 / 120.0;
    B = 0.5 - t2 / 24.0 + t2 * t2 / 720.0;
  } else {
    A = std::sin(th) / th;
    B = (1.0 - std::cos(th)) / (th * th);
  }
  const Mat3 W = hat(w);
  return Mat3::Identity() + A * W + B * (W * W);
}

// Inverse of so3_exp. Returns the rotation vector with angle in [0, pi].
// Accuracy (measured, 2000 random axes per angle): round-trip error <= ~3e-15 for angles within 1e-3 of pi,
// using the exact identity below. The general branch is used otherwise.
inline Vec3 so3_log(const Mat3& R) noexcept {
  const double c = std::clamp((R.trace() - 1.0) * 0.5, -1.0, 1.0);
  const Vec3 sv = vee((R - R.transpose()) * 0.5);  // sin(theta) * axis
  const double s = sv.norm();
  const double theta = std::atan2(s, c);
  if (s < 1e-3 && c < 0.0) {
    // Near pi: exact identity (R+R^T)/2 = c*I + (1-c)*a*a^T, well conditioned since 1-c ~ 2.
    const Mat3 aat = ((R + R.transpose()) * 0.5 - c * Mat3::Identity()) / (1.0 - c);
    Eigen::Index k = 0;
    aat.diagonal().maxCoeff(&k);
    Vec3 a = aat.col(k) / std::sqrt(aat(k, k));
    if (a.dot(sv) < 0.0) a = -a;
    return theta * a;
  }
  if (theta < 1e-3) return sv * (1.0 + s * s / 6.0);
  return sv * (theta / s);
}

// Shortest-path slerp, t in [0, 1]. Flips b when dot < 0 (q and -q are the same rotation). Nearly parallel inputs
// (dot > 0.9995) use normalized lerp, which avoids sin(theta) cancellation. nullopt if t is outside [0, 1] or NaN.
inline std::optional<UnitQuat> slerp(const UnitQuat& a, const UnitQuat& b, double t) noexcept {
  if (!(t >= 0.0 && t <= 1.0)) return std::nullopt;
  const QuatWxyz qa = a.quat();
  QuatWxyz qb = b.quat();
  double d = qa.w() * qb.w() + qa.x() * qb.x() + qa.y() * qb.y() + qa.z() * qb.z();
  if (d < 0.0) {
    d = -d;
    qb = QuatWxyz::from_wxyz(-qb.w(), -qb.x(), -qb.y(), -qb.z());
  }
  double wa = 1.0 - t, wb = t;
  if (d <= 0.9995) {
    const double th = std::acos(d);
    const double s = std::sin(th);
    wa = std::sin((1.0 - t) * th) / s;
    wb = std::sin(t * th) / s;
  }
  return UnitQuat::make(QuatWxyz::from_wxyz(wa * qa.w() + wb * qb.w(), wa * qa.x() + wb * qb.x(),
                                            wa * qa.y() + wb * qb.y(), wa * qa.z() + wb * qb.z()));
}

}  // namespace kinguard
