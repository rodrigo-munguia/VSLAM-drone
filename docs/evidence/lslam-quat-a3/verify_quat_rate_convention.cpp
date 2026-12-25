// Quick standalone check: dRn2r/dt ?= -[ω]_× Rn2r under LocalSLAM Euler kinematics.
#include <armadillo>
#include <cmath>
#include <iostream>
#include "../../src/common/Transforms/Euler_to_Ra2b.hpp"
#include "../../src/common/Transforms/quaternion_math.hpp"

using common::quat_exp_map;
using common::quat_multiply;
using common::quat_normalize;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;
using common::skew3;

arma::mat::fixed<3,3> euler_Rn2r(double r, double p, double y) {
  double M[9];
  Euler_to_Ra2b_colum_major(r, p, y, M);
  return arma::mat::fixed<3,3>(M);
}

int main() {
  const double eps = 1e-7;
  double max_so3 = 0, max_quat = 0, max_wrong_sign = 0;
  struct Case { double r,p,y, wx,wy,wz; };
  Case cases[] = {
    {0,0,0, 0.5,0,0}, {0,0,0, 0,0.4,0}, {0,0,0, 0,0,0.3},
    {0.2,-0.1,0.5, 0.3,-0.2,0.1}, {0.4,0.2,-0.3, -0.1,0.5,0.2},
    {0.1,1.4,0.2, 0.2,0.1,-0.3}, {0.6,0.05,0.2, 0.0,0.0,0.4},
  };
  for (auto c : cases) {
    arma::vec::fixed<3> e({c.r,c.p,c.y}), w({c.wx,c.wy,c.wz});
    double phi=e(0), th=e(1);
    arma::mat::fixed<3,3> Rb2e = {
      {1, std::sin(phi)*std::tan(th), std::cos(phi)*std::tan(th)},
      {0, std::cos(phi), -std::sin(phi)},
      {0, std::sin(phi)/std::cos(th), std::cos(phi)/std::cos(th)}};
    arma::vec::fixed<3> edot = Rb2e * w;
    arma::mat::fixed<3,3> R0 = euler_Rn2r(e(0),e(1),e(2));
    arma::mat::fixed<3,3> Rp = euler_Rn2r(e(0)+edot(0)*eps, e(1)+edot(1)*eps, e(2)+edot(2)*eps);
    arma::mat::fixed<3,3> Rm = euler_Rn2r(e(0)-edot(0)*eps, e(1)-edot(1)*eps, e(2)-edot(2)*eps);
    arma::mat::fixed<3,3> dR_num = (Rp - Rm) / (2*eps);
    arma::mat::fixed<3,3> dR_an = -skew3(w) * R0;
    arma::mat::fixed<3,3> dR_wrong = skew3(w) * R0;
    max_so3 = std::max(max_so3, arma::abs(dR_num - dR_an).max());
    max_wrong_sign = std::max(max_wrong_sign, arma::abs(dR_num - dR_wrong).max());

    // Finite-step: Exp(-w dt) * R0 vs R(e + edot*dt) for small dt
    double dt = 1e-4;
    arma::vec::fixed<4> q0, dq;
    rotation_matrix_to_quaternion(R0, q0);
    quat_exp_map(-w*dt, dq);
    arma::vec::fixed<4> q1 = quat_multiply(dq, q0);
    arma::vec::fixed<4> q1n; quat_normalize(q1, q1n);
    arma::mat::fixed<3,3> Rq;
    rotation_matrix_body_to_nav(q1n, Rq);
    arma::vec::fixed<3> e1 = e + edot*dt;
    arma::mat::fixed<3,3> Re = euler_Rn2r(e1(0),e1(1),e1(2));
    max_quat = std::max(max_quat, arma::abs(Rq - Re).max());
  }
  std::cout << "MAX_dR_MATCH_NEG_SKEW=" << max_so3 << "\n";
  std::cout << "MAX_dR_WRONG_POS_SKEW=" << max_wrong_sign << "\n";
  std::cout << "MAX_FINITE_STEP_QUAT_VS_EULER=" << max_quat << "\n";
  // Detectability: wrong sign should be much larger
  bool ok = (max_so3 < 1e-5) && (max_wrong_sign > 0.1) && (max_quat < 1e-6);
  std::cout << (ok ? "CONVENTION_OK\n" : "CONVENTION_FAIL\n");
  return ok ? 0 : 1;
}
