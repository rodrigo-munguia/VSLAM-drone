#include "covariance_math.hpp"

namespace nam
{

bool normalize_quaternion_state_covariance(arma::vec & x, arma::mat & P)
{
  if (static_cast<int>(x.n_elem) < kQuatDim) {
    return false;
  }
  if (P.n_rows != P.n_cols || P.n_rows != x.n_elem) {
    return false;
  }
  if (!is_finite_vec(x) || !is_finite_mat(P)) {
    return false;
  }

  arma::vec::fixed<4> q_orig;
  q_orig = x.subvec(0, 3);

  arma::mat::fixed<4, 4> Jq;
  if (!quat_normalize_jacobian(q_orig, Jq)) {
    return false;
  }

  arma::vec::fixed<4> q_unit;
  if (!quat_normalize(q_orig, q_unit)) {
    return false;
  }

  // Partition before mutating x. Index 0..3 = quaternion; 4..n-1 = remainder.
  const arma::uword n = x.n_elem;
  const arma::mat P_qq = P(arma::span(0, 3), arma::span(0, 3));

  arma::mat P_new = P;  // start from original; overwrite transformed blocks

  P_new(arma::span(0, 3), arma::span(0, 3)) = Jq * P_qq * Jq.t();

  if (n > 4) {
    const arma::mat P_qr = P(arma::span(0, 3), arma::span(4, n - 1));
    const arma::mat P_qr_new = Jq * P_qr;
    P_new(arma::span(0, 3), arma::span(4, n - 1)) = P_qr_new;
    P_new(arma::span(4, n - 1), arma::span(0, 3)) = P_qr_new.t();
    // P_rr unchanged (already copied).
  }

  // Commit mean and covariance together only after success.
  x.subvec(0, 3) = q_unit;
  P = P_new;
  return true;
}

}  // namespace nam
