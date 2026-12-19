#include "kinguard/kinematics/poe.hpp"
#include "check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

using namespace kinguard;

static void test_se3_exp_translation() {
  Vec6 xi;
  xi << 0, 0, 0, 0.3, -0.2, 0.1;  // pure translation twist
  const Mat4 T = se3_exp(xi);
  KG_CHECK((T.topRightCorner<3, 1>() - Vec3(0.3, -0.2, 0.1)).norm() < 1e-15);
  KG_CHECK((T.topLeftCorner<3, 3>() - Mat3::Identity()).norm() < 1e-15);
  std::puts("  se3_exp of pure translation: ok");
}

static void test_se3_exp_rotation_about_z() {
  // Pure rotation by pi/2 about z through the origin.
  Vec6 xi;
  xi << 0, 0, kPi/2, 0, 0, 0;
  const Mat4 T = se3_exp(xi);
  const Vec3 p = T.topRightCorner<3, 1>();
  KG_CHECK(p.norm() < 1e-15);
  KG_CHECK(std::abs(T(0, 1) + 1.0) < 1e-15);  // R = Rz(pi/2)
  std::puts("  se3_exp of rotation about z: ok");
}

static void test_poe_matches_dh() {
  const PoeModel m = nominal_arm_poe();
  std::mt19937_64 rng(12345);  // fixed seed
  std::uniform_real_distribution<double> U(-kPi, kPi);
  double worst = 0.0;
  for (int i = 0; i < 1000; ++i) {
    Vec6 q;
    for (int j = 0; j < 6; ++j) q[j] = U(rng);
    const Mat4 a = fk_poe(m, q);
    const Mat4 b = fk_dh(kNominalArmDh, q);
    const double err = (a - b).cwiseAbs().maxCoeff();
    if (err > worst) worst = err;
    KG_CHECK(err < 1e-9);
  }
  std::printf("  PoE vs DH FK over 1000 random q (seed 12345): max abs diff = %.3e (tolerance 1e-9)\n", worst);
}

static void test_poe_home_is_M() {
  const PoeModel m = nominal_arm_poe();
  Vec6 zero = Vec6::Zero();
  KG_CHECK((fk_poe(m, zero) - m.M).cwiseAbs().maxCoeff() < 1e-15);
  KG_CHECK((fk_dh(kNominalArmDh, zero) - m.M).cwiseAbs().maxCoeff() < 1e-15);
  std::puts("  FK(0) == M for both: ok");
}

// Absolute check against poses derived by hand from kNominalArmDh. Unlike the PoE-vs-DH comparison,
// this does not share the DH table with the code under test in a way that could hide a geometry error.
//   q = 0:            p = (0.116 + 0.135, -0.05, 0.10), R0 below.
//   q1 = pi/2 only:   whole arm rotates about base z: p = Rz(pi/2) p0 = (0.05, 0.251, 0.10).
//   q2 = pi/2 only:   arm folds about the -y axis through (0,0,0.10): p = (0, -0.05, 0.351).
static void test_poe_hand_fk() {
  Mat4 R0, R1, R2;
  R0 << 1, 0, 0, 0.251,
        0, 0, -1, -0.05,
        0, 1, 0, 0.10,
        0, 0, 0, 1;
  R1 << 0, 0, 1, 0.05,
        1, 0, 0, 0.251,
        0, 1, 0, 0.10,
        0, 0, 0, 1;
  R2 << 0, -1, 0, 0.0,
        0, 0, -1, -0.05,
        1, 0, 0, 0.351,
        0, 0, 0, 1;
  const PoeModel m = nominal_arm_poe();
  Vec6 q1 = Vec6::Zero(), q2 = Vec6::Zero();
  q1[0] = kPi / 2;
  q2[1] = kPi / 2;
  const double tol = 1e-12;  // cos(pi/2) is ~6e-17, not 0
  KG_CHECK((fk_poe(m, Vec6::Zero()) - R0).cwiseAbs().maxCoeff() < tol);
  KG_CHECK((fk_dh(kNominalArmDh, Vec6::Zero()) - R0).cwiseAbs().maxCoeff() < tol);
  KG_CHECK((fk_poe(m, q1) - R1).cwiseAbs().maxCoeff() < tol);
  KG_CHECK((fk_dh(kNominalArmDh, q1) - R1).cwiseAbs().maxCoeff() < tol);
  KG_CHECK((fk_poe(m, q2) - R2).cwiseAbs().maxCoeff() < tol);
  KG_CHECK((fk_dh(kNominalArmDh, q2) - R2).cwiseAbs().maxCoeff() < tol);
  std::puts("  PoE and DH FK vs hand-computed poses (q=0, q1=pi/2, q2=pi/2): ok");
}

static Mat4 rand_se3(std::mt19937_64& rng, double th_max) {
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  Vec6 xi;
  xi << U(rng), U(rng), U(rng), U(rng), U(rng), U(rng);
  xi.head<3>() *= th_max / std::max(1e-12, xi.head<3>().norm());
  return se3_exp(xi);
}

// exp(log(T)) = T and log(exp(xi)) = xi, including near pi (theta = pi - 1e-6, pi - 1e-9).
static void test_se3_log_roundtrip() {
  std::mt19937_64 rng(11);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  for (int i = 0; i < 500; ++i) {
    const Mat4 T = rand_se3(rng, 3.0);
    KG_CHECK((se3_exp(se3_log(T)) - T).norm() < 1e-12);
  }
  for (double th : {1e-4, 0.5, 2.0, kPi - 1e-6, kPi - 1e-9}) {
    for (int i = 0; i < 100; ++i) {
      Vec3 axis(U(rng), U(rng), U(rng));
      axis.normalize();
      Vec6 xi;
      xi << th * axis, U(rng), U(rng), U(rng);
      const Vec6 back = se3_log(se3_exp(xi));
      KG_CHECK((back - xi).norm() < 1e-9);
    }
  }
  std::puts("  se3_log round-trip (random and near-pi): ok");
}

// exp(Ad_T xi) = T exp(xi) T^-1.
static void test_adjoint_identity() {
  std::mt19937_64 rng(12);
  std::uniform_real_distribution<double> U(-1.0, 1.0);
  for (int i = 0; i < 300; ++i) {
    const Mat4 T = rand_se3(rng, 2.5);
    Vec6 xi;
    xi << U(rng), U(rng), U(rng), U(rng), U(rng), U(rng);
    const Mat4 lhs = se3_exp(adjoint(T) * xi);
    const Mat4 rhs = T * se3_exp(xi) * T.inverse();
    KG_CHECK((lhs - rhs).norm() < 1e-12);
  }
  std::puts("  adjoint identity exp(Ad_T xi) = T exp(xi) T^-1: ok");
}

// Space Jacobian vs central finite differences of se3_log(T(q+h e_i) T(q)^-1) / (2h).
static void test_jacobian_fd() {
  const PoeModel m = nominal_arm_poe();
  std::mt19937_64 rng(13);
  std::uniform_real_distribution<double> U(-1.5, 1.5);
  const double h = 1e-5;
  for (int i = 0; i < 50; ++i) {
    Vec6 q;
    q << U(rng), U(rng), U(rng), U(rng), U(rng), U(rng);
    const Mat4 Tq_inv = fk_poe(m, q).inverse();
    const auto J = jacobian_space(m, q);
    double worst = 0.0;
    for (int c = 0; c < 6; ++c) {
      Vec6 dp = q, dm = q;
      dp[c] += h;
      dm[c] -= h;
      const Vec6 fd = (se3_log(fk_poe(m, dp) * Tq_inv) - se3_log(fk_poe(m, dm) * Tq_inv)) / (2.0 * h);
      worst = std::max(worst, (fd - J.col(c)).cwiseAbs().maxCoeff());
    }
    KG_CHECK(worst < 1e-6);
  }
  std::puts("  space Jacobian vs central finite differences (50 random q): ok");
}

// link_min_z is at most the EE z (the EE is one of the points it minimizes over).
static void test_link_min_z() {
  const PoeModel m = nominal_arm_poe();
  const Vec6 q0 = Vec6::Zero();
  const double zlink = link_min_z(m, q0);
  KG_CHECK(zlink <= (fk_poe(m, q0)(2, 3)) + 1e-12);
  Vec6 qn = Vec6::Constant(std::nan(""));
  KG_CHECK(std::isnan(link_min_z(m, qn)));
  std::puts("  link_min_z <= EE z and NaN propagates: ok");
}

int main() {
  std::puts("test_poe");
  test_se3_log_roundtrip();
  test_adjoint_identity();
  test_jacobian_fd();
  test_link_min_z();
  test_se3_exp_translation();
  test_se3_exp_rotation_about_z();
  test_poe_home_is_M();
  test_poe_matches_dh();
  test_poe_hand_fk();
  std::puts("test_poe: all passed");
  return 0;
}
