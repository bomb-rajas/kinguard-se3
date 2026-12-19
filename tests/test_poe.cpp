#include "kinguard/kinematics/poe.hpp"
#include "check.hpp"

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

int main() {
  std::puts("test_poe");
  test_se3_exp_translation();
  test_se3_exp_rotation_about_z();
  test_poe_home_is_M();
  test_poe_matches_dh();
  std::puts("test_poe: all passed");
  return 0;
}
