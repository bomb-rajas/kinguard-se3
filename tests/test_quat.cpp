#include "kinguard/math/quat.hpp"
#include "check.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <type_traits>

using namespace kinguard;

// Compile-time: the two quaternion types must not convert in either direction.
static_assert(!std::is_convertible_v<QuatWxyz, QuatXyzw>);
static_assert(!std::is_convertible_v<QuatXyzw, QuatWxyz>);
static_assert(!std::is_constructible_v<QuatXyzw, QuatWxyz>);
static_assert(!std::is_constructible_v<QuatWxyz, QuatXyzw>);
static_assert(!std::is_assignable_v<QuatWxyz&, QuatXyzw>);
static_assert(!std::is_assignable_v<QuatXyzw&, QuatWxyz>);

static bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }
static bool near_mat(const Mat3& a, const Mat3& b, double tol) { return (a - b).cwiseAbs().maxCoeff() <= tol; }

static void test_conversion_roundtrip() {
  const auto q = QuatWxyz::from_wxyz(0.5, -0.5, 0.5, 0.5);
  const auto xyzw = to_xyzw(q);
  KG_CHECK(xyzw.has_value());
  KG_CHECK(xyzw->x() == -0.5 && xyzw->y() == 0.5 && xyzw->z() == 0.5 && xyzw->w() == 0.5);
  const auto back = to_wxyz(*xyzw);
  KG_CHECK(back.has_value());
  KG_CHECK(back->w() == q.w() && back->x() == q.x() && back->y() == q.y() && back->z() == q.z());
  const auto bad = to_xyzw(QuatWxyz::from_wxyz(NAN, 0, 0, 0));
  KG_CHECK(!bad.has_value());
  std::puts("  conversion round-trip + non-finite rejection: ok");
}

static void test_rotate_both_types() {
  std::mt19937_64 rng(7);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  for (int i = 0; i < 1000; ++i) {
    const auto a = UnitQuat::make(QuatWxyz::from_wxyz(U(rng), U(rng), U(rng), U(rng)));
    KG_CHECK(a.has_value());
    const Vec3 v(U(rng), U(rng), U(rng));
    const Vec3 r1 = rotate(a->quat(), v);
    const auto xyzw = to_xyzw(a->quat());
    KG_CHECK(xyzw.has_value());
    const Vec3 r2 = rotate(*xyzw, v);
    KG_CHECK((r1 - r2).norm() < 1e-12);
    KG_CHECK((a->rotate(v) - r1).norm() < 1e-12);
    KG_CHECK(near(r1.norm(), v.norm(), 1e-12));                       // rotation preserves length
    KG_CHECK((a->matrix() * v - r1).norm() < 1e-12);                  // matrix agrees with quaternion
  }
  std::puts("  rotate via QuatWxyz == via QuatXyzw == UnitQuat == matrix (1000 random): ok");
}

static void test_multiply_composes_rotations() {
  const auto a = *UnitQuat::make(QuatWxyz::from_wxyz(0.3, 0.1, -0.7, 0.2));
  const auto b = *UnitQuat::make(QuatWxyz::from_wxyz(-0.4, 0.8, 0.1, 0.3));
  const Vec3 v(0.2, -1.0, 0.5);
  const Vec3 lhs = rotate(a.quat() * b.quat(), v);
  const Vec3 rhs = a.rotate(b.rotate(v));
  KG_CHECK((lhs - rhs).norm() < 1e-12);
  std::puts("  Hamilton product composes rotations: ok");
}

static void test_unit_quat_rejects() {
  KG_CHECK(!UnitQuat::make(QuatWxyz::from_wxyz(0, 0, 0, 0)).has_value());
  KG_CHECK(!UnitQuat::make(QuatWxyz::from_wxyz(NAN, 0, 0, 1)).has_value());
  KG_CHECK(!UnitQuat::make(QuatWxyz::from_wxyz(INFINITY, 0, 0, 1)).has_value());
  const auto u = UnitQuat::make(QuatWxyz::from_wxyz(2, 0, 0, 0));
  KG_CHECK(u.has_value() && near(u->quat().w(), 1.0, 1e-15));
  std::puts("  UnitQuat rejects zero/NaN/Inf and normalizes: ok");
}

static void test_so3_roundtrip() {
  std::mt19937_64 rng(11);
  std::normal_distribution<double> N(0.0, 1.0);
  const double angles[] = {1e-9, 1e-4, 1e-2, 0.5, 2.0, 3.0, kPi - 1e-6, kPi};
  for (double ang : angles) {
    for (int i = 0; i < 200; ++i) {
      Vec3 axis(N(rng), N(rng), N(rng));
      axis.normalize();
      const Mat3 R = so3_exp(axis * ang);
      const Mat3 R2 = so3_exp(so3_log(R));
      KG_CHECK(near_mat(R, R2, 1e-9));
      KG_CHECK(so3_log(R).norm() <= kPi + 1e-12);
    }
  }
  // vee(hat(w)) == w
  const Vec3 w(0.1, -0.2, 0.3);
  KG_CHECK((vee(hat(w)) - w).norm() < 1e-15);
  std::puts("  SO3 exp/log round-trip incl. near 0 and near pi: ok");
}

// Near pi the axis comes from the symmetric part. Check against the known rotation vector and sign.
static void test_so3_near_pi() {
  std::mt19937_64 rng(13);
  std::normal_distribution<double> N(0.0, 1.0);
  const double deltas[] = {1e-3, 5e-4, 1e-4, 1e-6, 1e-8};
  for (double d : deltas) {
    for (int i = 0; i < 500; ++i) {
      Vec3 axis(N(rng), N(rng), N(rng));
      axis.normalize();
      const Vec3 w = axis * (kPi - d);
      const Vec3 L = so3_log(so3_exp(w));
      KG_CHECK((L - w).norm() < 1e-12);
      KG_CHECK(L.dot(w) > 0.0);
    }
  }
  std::puts("  SO3 log near pi (delta 1e-3..1e-8): recovers rotation vector, sign correct: ok");
}

static void test_slerp() {
  const auto a = UnitQuat::make(QuatWxyz::from_wxyz(1, 0, 0, 0));
  const auto b = UnitQuat::make(QuatWxyz::from_wxyz(0, 1, 0, 0));
  KG_CHECK(a && b);
  const auto s0 = slerp(*a, *b, 0.0), s1 = slerp(*a, *b, 1.0), sh = slerp(*a, *b, 0.5);
  KG_CHECK(s0 && s1 && sh);
  KG_CHECK(std::fabs(s0->quat().w() - 1.0) < 1e-15);
  KG_CHECK(std::fabs(s1->quat().x() - 1.0) < 1e-15);
  // Midpoint of 90 deg about x: 45 deg about x, unit norm.
  const double h = std::sqrt(0.5);
  KG_CHECK(std::fabs(sh->quat().w() - h) < 1e-12 && std::fabs(sh->quat().x() - h) < 1e-12);
  // Antipodal input: b and -b are the same rotation, so slerp must take the short path (no 2 pi spin).
  const auto nb = UnitQuat::make(QuatWxyz::from_wxyz(0, -1, 0, 0));
  const auto sn = slerp(*a, *nb, 0.5);
  KG_CHECK(sn && std::fabs(sn->quat().w() - h) < 1e-12 && std::fabs(sn->quat().x() + h) < 1e-12);
  // Nearly parallel: nlerp fallback stays unit and close to both ends.
  const auto c = UnitQuat::make(QuatWxyz::from_wxyz(1, 1e-9, 0, 0));
  const auto sc = slerp(*a, *c, 0.3);
  KG_CHECK(sc && std::fabs(sc->quat().w() * sc->quat().w() + sc->quat().x() * sc->quat().x() - 1.0) < 1e-12);
  KG_CHECK(!slerp(*a, *b, 1.5).has_value() && !slerp(*a, *b, NAN).has_value());
  // Unit norm for random pairs.
  std::mt19937_64 rng(21);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  for (int i = 0; i < 500; ++i) {
    const auto p = UnitQuat::make(QuatWxyz::from_wxyz(U(rng), U(rng), U(rng), U(rng)));
    const auto r = UnitQuat::make(QuatWxyz::from_wxyz(U(rng), U(rng), U(rng), U(rng)));
    const auto s = slerp(*p, *r, 0.37);
    const QuatWxyz& q = s->quat();
    KG_CHECK(std::fabs(q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z() - 1.0) < 1e-12);
  }
  std::puts("  slerp endpoints, midpoint, antipodal, nlerp fallback, unit norm: ok");
}

int main() {
  std::puts("test_quat");
  test_slerp();
  test_conversion_roundtrip();
  test_rotate_both_types();
  test_multiply_composes_rotations();
  test_unit_quat_rejects();
  test_so3_roundtrip();
  test_so3_near_pi();
  std::puts("test_quat: all passed");
  return 0;
}
