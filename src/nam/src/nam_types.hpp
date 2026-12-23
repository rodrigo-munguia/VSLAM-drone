#ifndef NAM_TYPES_HPP
#define NAM_TYPES_HPP

// NAM navigation-state layout and mathematical reference state.
//
// Direct-state EKF navigation prefix (13 physical scalars, no unused slot):
//   x_R = [q_WB(4), omega_B(3), p_W(3), v_W(3)]
// Quaternion: scalar-first Hamilton [qw, qx, qy, qz].
// q_WB rotates body → world/navigation: v_W = R_WB(q_WB) * v_B.
//
// Frames (NAM-A2a.2):
//   World / navigation: ENU — position p_W and linear velocity v_W
//   Body: FLU — angular velocity omega_B
//   Camera (future): ROS optical
//
#include <armadillo>
#include <cmath>

namespace nam
{

constexpr int kNavStateDim = 13;

constexpr int kQuatIdx0 = 0;
constexpr int kQuatDim = 4;
constexpr int kOmegaIdx0 = 4;
constexpr int kOmegaDim = 3;
constexpr int kPosIdx0 = 7;
constexpr int kPosDim = 3;
constexpr int kVelIdx0 = 10;
constexpr int kVelDim = 3;

// Minimum acceptable quaternion Euclidean norm for normalize / Jacobian.
constexpr double kQuatNormEps = 1e-12;

// Allowed | ||q|| − 1 | when a function requires an already-unit quaternion.
constexpr double kUnitQuatTol = 1e-9;

inline bool is_finite_vec(const arma::vec & v)
{
  for (arma::uword i = 0; i < v.n_elem; ++i) {
    if (!std::isfinite(v(i))) {
      return false;
    }
  }
  return true;
}

inline bool is_finite_mat(const arma::mat & M)
{
  for (arma::uword i = 0; i < M.n_elem; ++i) {
    if (!std::isfinite(M(i))) {
      return false;
    }
  }
  return true;
}

// Thin accessor over a contiguous 13-vector (or augmented vector with nav prefix).
class NavigationState
{
public:
  arma::vec x;

  NavigationState()
  : x(kNavStateDim, arma::fill::zeros)
  {
    x(0) = 1.0;  // identity quaternion
  }

  explicit NavigationState(const arma::vec & state)
  : x(state)
  {
  }

  // Identity attitude, zero rates / position / velocity. Mathematical reference
  // only — not the future sensor-driven initialization policy.
  static NavigationState ReferenceZero()
  {
    return NavigationState();
  }

  static bool has_nav_dimension(const arma::vec & state)
  {
    return static_cast<int>(state.n_elem) >= kNavStateDim;
  }

  bool has_exact_nav_dimension() const
  {
    return static_cast<int>(x.n_elem) == kNavStateDim;
  }

  bool is_finite() const
  {
    return is_finite_vec(x);
  }

  bool quaternion_norm_ok() const
  {
    if (!has_nav_dimension(x)) {
      return false;
    }
    const arma::vec q = x.subvec(kQuatIdx0, kQuatIdx0 + kQuatDim - 1);
    if (!is_finite_vec(q)) {
      return false;
    }
    return arma::norm(q) >= kQuatNormEps;
  }

  arma::vec::fixed<4> quaternion() const
  {
    arma::vec::fixed<4> q;
    q = x.subvec(kQuatIdx0, kQuatIdx0 + kQuatDim - 1);
    return q;
  }

  arma::vec::fixed<3> omega_body() const
  {
    arma::vec::fixed<3> w;
    w = x.subvec(kOmegaIdx0, kOmegaIdx0 + kOmegaDim - 1);
    return w;
  }

  arma::vec::fixed<3> position_world() const
  {
    arma::vec::fixed<3> p;
    p = x.subvec(kPosIdx0, kPosIdx0 + kPosDim - 1);
    return p;
  }

  // World/navigation-frame linear velocity v_W [m/s] (ENU).
  arma::vec::fixed<3> velocity_world() const
  {
    arma::vec::fixed<3> v;
    v = x.subvec(kVelIdx0, kVelIdx0 + kVelDim - 1);
    return v;
  }

  void set_quaternion(const arma::vec::fixed<4> & q)
  {
    x.subvec(kQuatIdx0, kQuatIdx0 + kQuatDim - 1) = q;
  }

  void set_omega_body(const arma::vec::fixed<3> & w)
  {
    x.subvec(kOmegaIdx0, kOmegaIdx0 + kOmegaDim - 1) = w;
  }

  void set_position_world(const arma::vec::fixed<3> & p)
  {
    x.subvec(kPosIdx0, kPosIdx0 + kPosDim - 1) = p;
  }

  void set_velocity_world(const arma::vec::fixed<3> & v)
  {
    x.subvec(kVelIdx0, kVelIdx0 + kVelDim - 1) = v;
  }
};

}  // namespace nam

#endif  // NAM_TYPES_HPP
