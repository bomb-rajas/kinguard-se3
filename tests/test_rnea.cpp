// RNEA inverse dynamics: hand-computed 1-DoF and 2-DoF cases, mass matrix symmetry and
// positive definiteness, and gravity torque against the negative-gradient of the potential energy.
#include "kinguard/dynamics/rnea.hpp"
#include "check.hpp"

#include <cmath>
#include <cstdio>
#include <random>

using namespace kinguard;

static bool near(double a, double b, double tol) { return std::fabs(a - b) < tol; }

// Hand computation, 1-DoF: point mass m at radius l on a z-axis joint, gravity G = (0, -g, 0).
//   tau = m l^2 qdd + m g l cos(q) + viscous qd + coulomb sign(qd)
static void test_one_dof() {
  const double m = 2.0, l = 0.5, g = 9.81, b = 0.1, c = 0.2;
  const std::array<DhRow, 1> rows = {{{l, 0.0, 0.0}}};
  const std::array<LinkInertia, 1> links = {{{m, Vec3::Zero(), Mat3::Zero()}}};
  const Vec3 G(0.0, -g, 0.0);
  const double q = kPi / 3.0, qd = 0.4, qdd = 3.0;
  const Eigen::Matrix<double, 1, 1> tau =
      rnea<1>(rows, links, Eigen::Matrix<double, 1, 1>(q), Eigen::Matrix<double, 1, 1>(qd),
              Eigen::Matrix<double, 1, 1>(qdd), G) +
      friction_torque(Eigen::Matrix<double, 1, 1>(qd), b, c);
  const double expect = m * l * l * qdd + m * g * l * std::cos(q) + b * qd + c;
  std::printf("  1-DoF tau = %.9f, hand = %.9f\n", tau(0), expect);
  KG_CHECK(near(tau(0), expect, 1e-9));
  // At rest, horizontal arm (q = 0): gravity torque is m g l, the holding torque.
  const Eigen::Matrix<double, 1, 1> z(0.0);
  KG_CHECK(near(rnea<1>(rows, links, z, z, z, G)(0), m * g * l, 1e-12));
  std::puts("  1-DoF hand case: ok");
}

// Hand computation, planar 2R, point masses m1 at distance l1 along link 1 and m2 at the tip of link 2.
// At q = (0, pi/2), qd = (1, 2), qdd = (1, 0), G = (0, -g, 0):
//   M11 = m1 l1^2 + m2 (l1^2 + l2^2 + 2 l1 l2 cos q2) = 3.25
//   M12 = m2 (l2^2 + l1 l2 cos q2) = 0.25, M22 = m2 l2^2 = 0.25
//   h = -m2 l1 l2 sin q2 = -0.5; c1 = h(2 qd1 qd2 + qd2^2) = -4; c2 = -h qd1^2 = 0.5
//   g1 = g[(m1 + m2) l1 cos q1 + m2 l2 cos(q1 + q2)] = 29.43; g2 = g m2 l2 cos(q1 + q2) = 0
//   tau1 = 3.25 - 4 + 29.43 = 28.68 ; tau2 = 0.25 + 0.5 = 0.75
static void test_two_dof() {
  const double m1 = 2.0, m2 = 1.0, l1 = 1.0, l2 = 0.5, g = 9.81;
  const std::array<DhRow, 2> rows = {{{l1, 0.0, 0.0}, {l2, 0.0, 0.0}}};
  const std::array<LinkInertia, 2> links = {{{m1, Vec3::Zero(), Mat3::Zero()}, {m2, Vec3::Zero(), Mat3::Zero()}}};
  const Vec3 G(0.0, -g, 0.0);
  const Eigen::Vector2d q(0.0, kPi / 2.0), qd(1.0, 2.0), qdd(1.0, 0.0), zero = Eigen::Vector2d::Zero();
  const Eigen::Vector2d tau = rnea<2>(rows, links, q, qd, qdd, G);
  std::printf("  2-DoF tau = (%.9f, %.9f), hand = (28.68, 0.75)\n", tau(0), tau(1));
  KG_CHECK(near(tau(0), 28.68, 1e-9) && near(tau(1), 0.75, 1e-9));

  const Eigen::Matrix2d M = mass_matrix<2>(rows, links, q);
  std::printf("  2-DoF M = [[%.6f, %.6f], [%.6f, %.6f]], hand = [[3.25, 0.25], [0.25, 0.25]]\n", M(0, 0), M(0, 1),
              M(1, 0), M(1, 1));
  KG_CHECK(near(M(0, 0), 3.25, 1e-12) && near(M(0, 1), 0.25, 1e-12) && near(M(1, 0), 0.25, 1e-12) &&
           near(M(1, 1), 0.25, 1e-12));
  // Gravity-only at the same q: g = (29.43, 0).
  const Eigen::Vector2d gq = rnea<2>(rows, links, q, zero, zero, G);
  KG_CHECK(near(gq(0), 29.43, 1e-9) && near(gq(1), 0.0, 1e-9));
  std::puts("  2-DoF hand case (tau, M, g): ok");
}

// Nominal 6-DoF arm: gravity torque equals dU/dq where U(q) = -sum_i m_i G . o_i(q) and o_i are DH frame origins.
static double potential(const std::array<DhRow, 6>& rows, const std::array<LinkInertia, 6>& links, const Vec6& q,
                        const Vec3& G) {
  Mat4 T = Mat4::Identity();
  double U = 0.0;
  for (std::size_t i = 0; i < 6; ++i) {
    T = T * dh_transform(q[i], rows[i]);
    U -= links[i].mass * G.dot(T.topRightCorner<3, 1>());
  }
  return U;
}

// Same potential but over each link's centre of mass, so COM offsets enter the check.
static double potential_com(const std::array<DhRow, 6>& rows, const std::array<LinkInertia, 6>& links, const Vec6& q,
                            const Vec3& G) {
  Mat4 T = Mat4::Identity();
  double U = 0.0;
  for (std::size_t i = 0; i < 6; ++i) {
    T = T * dh_transform(q[i], rows[i]);
    const Eigen::Vector4d c = T * Eigen::Vector4d(links[i].com.x(), links[i].com.y(), links[i].com.z(), 1.0);
    U -= links[i].mass * G.dot(c.head<3>());
  }
  return U;
}

// 1-DoF with COM offset: frame origin on the joint axis, COM at (l,0,0), Izz about the COM.
//   tau = (m l^2 + Izz) qdd + m g l cos q   (the centripetal term is radial and gives no torque)
static void test_com_offset() {
  const double m = 2.0, l = 0.5, izz = 0.05, g = 9.81;
  Mat3 I = Mat3::Zero();
  I(2, 2) = izz;
  const std::array<DhRow, 1> rows = {{{0.0, 0.0, 0.0}}};
  const std::array<LinkInertia, 1> links = {{{m, Vec3(l, 0.0, 0.0), I}}};
  const Vec3 G(0.0, -g, 0.0);
  const double q = kPi / 3.0, qd = 0.4, qdd = 3.0;
  const Eigen::Matrix<double, 1, 1> tau =
      rnea<1>(rows, links, Eigen::Matrix<double, 1, 1>(q), Eigen::Matrix<double, 1, 1>(qd),
              Eigen::Matrix<double, 1, 1>(qdd), G);
  const double expect = (m * l * l + izz) * qdd + m * g * l * std::cos(q);
  std::printf("  1-DoF COM offset tau = %.9f, hand = %.9f\n", tau(0), expect);
  KG_CHECK(near(tau(0), expect, 1e-9));
  std::puts("  1-DoF COM offset and inertia about COM: ok");
}

// Gravity vs dU/dq, M symmetry and positive definiteness over 100 random q, for one link set.
static void check_six_dof(const std::array<LinkInertia, 6>& links, const Vec3& G, const char* label, bool com) {
  const auto& rows = kNominalArmDh;
  std::mt19937_64 rng(20260101);
  std::uniform_real_distribution<double> q_dist(-1.5, 1.5);
  double worst_grav = 0.0, worst_asym = 0.0, min_eig = 1e9;
  for (int k = 0; k < 100; ++k) {
    Vec6 q;
    for (int i = 0; i < 6; ++i) q[i] = q_dist(rng);
    const Vec6 zero = Vec6::Zero();
    const Vec6 tau_g = rnea<6>(rows, links, q, zero, zero, G);
    for (int j = 0; j < 6; ++j) {
      const double h = 1e-6;
      Vec6 qp = q, qm = q;
      qp[j] += h;
      qm[j] -= h;
      const double up = com ? potential_com(rows, links, qp, G) : potential(rows, links, qp, G);
      const double um = com ? potential_com(rows, links, qm, G) : potential(rows, links, qm, G);
      const double fd = (up - um) / (2 * h);
      worst_grav = std::max(worst_grav, std::fabs(tau_g[j] - fd));
    }
    const Eigen::Matrix<double, 6, 6> M = mass_matrix<6>(rows, links, q);
    worst_asym = std::max(worst_asym, (M - M.transpose()).cwiseAbs().maxCoeff());
    min_eig = std::min(min_eig, Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>>(M).eigenvalues()(0));
  }
  std::printf("  %s gravity vs dU/dq (100 q): worst abs diff %.3e\n", label, worst_grav);
  std::printf("  %s M(q) (100 q): worst asymmetry %.3e, min eigenvalue %.6f\n", label, worst_asym, min_eig);
  KG_CHECK(worst_grav < 1e-5);
  KG_CHECK(worst_asym < 1e-12);
  KG_CHECK(min_eig > 0.0);
}

static void test_six_dof() {
  check_six_dof(kNominalArmLinks, kGravity, "6-DoF origin-mass links", false);
  // Distinct COM offsets and inertia tensors on every link, with the same checks against U over the COMs.
  std::array<LinkInertia, 6> com_links;
  for (std::size_t i = 0; i < 6; ++i) {
    const double k = static_cast<double>(i);
    com_links[i] = {0.2 + 0.05 * k, Vec3(0.02 * (k + 1), 0.01, -0.02 + 0.01 * k),
                    (0.01 + 0.002 * k) * Mat3::Identity()};
  }
  check_six_dof(com_links, kGravity, "6-DoF COM links", true);
  std::puts("  6-DoF gravity, symmetry, positive definiteness (origin-mass and COM links): ok");
}

static void test_friction() {
  const Eigen::Matrix<double, 3, 1> qd(0.0, 2.0, -0.5);
  const auto f = friction_torque(qd, 0.5, 0.25);
  KG_CHECK(near(f(0), 0.0, 1e-15) && near(f(1), 0.5 * 2.0 + 0.25, 1e-15) && near(f(2), -0.5 * 0.5 - 0.25, 1e-15));
  std::puts("  friction (viscous + Coulomb, sign(0)=0): ok");
}

int main() {
  std::puts("test_rnea");
  test_one_dof();
  test_two_dof();
  test_com_offset();
  test_six_dof();
  test_friction();
  std::puts("test_rnea: all passed");
  return 0;
}
