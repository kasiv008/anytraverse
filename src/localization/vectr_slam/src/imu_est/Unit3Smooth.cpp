/* ----------------------------------------------------------------------------

 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * @file Unit3Smooth.h
 * @date Feb 02, 2011
 * @author Can Erdogan
 * @author Frank Dellaert
 * @author Alex Trevor
 * @author Zhaoyang Lv
 * @author Ryan Nemiroff
 * @brief The Unit3Smooth class - basically a point on a unit sphere.
 *        Modified to behave (mostly) like a Lie group. This is enabled by using a tangent space basis that is continuous except at -identity.
 */

#include <imu_est/Unit3Smooth.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/config.h>  // for GTSAM_USE_TBB

#include <iostream>
#include <limits>
#include <cmath>
#include <vector>

using namespace std;

namespace gtsam {

const Vector3 Unit3Smooth::id{0, 0, 1};
const Matrix32 Unit3Smooth::id_tangent_basis = (Matrix32() << 1, 0, /**/ 0, 1, /**/ 0, 0).finished();

/* ************************************************************************* */
Unit3Smooth Unit3Smooth::FromPoint3(const Point3& point, OptionalJacobian<2, 3> H) {
  // 3*3 Derivative of representation with respect to point is 3*3:
  Matrix3 D_p_point;
  Unit3Smooth direction;
  direction.p_ = normalize(point, H ? &D_p_point : 0);
  if (H)
    *H << direction.basis().transpose() * D_p_point;
  return direction;
}

/* ************************************************************************* */
Unit3Smooth Unit3Smooth::Random(std::mt19937& rng) {
  // http://mathworld.wolfram.com/SpherePointPicking.html
  // Adapted from implementation in boost, but using std <random>
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  double sqsum;
  double x, y;
  do {
    x = uniform(rng);
    y = uniform(rng);
    sqsum = x * x + y * y;
  } while (sqsum > 1);
  const double mult = 2 * sqrt(1 - sqsum);
  return Unit3Smooth(x * mult, y * mult, 2 * sqsum - 1);
}

/* ************************************************************************* */
// Get axis for generating tangent space basis per https://dare.uva.nl/personal/pure/en/publications/intrinsic-statistical-techniques-for-robust-pose-estimation(9bf37001-eb9d-4c35-b238-77bf6ecd4159).html
Point3 Unit3Smooth::CalculateBestAxis() const {
  return action(-id_tangent_basis.col(1));
}

/* ************************************************************************* */
const Matrix32& Unit3Smooth::basis(OptionalJacobian<6, 2> H) const {
#ifdef GTSAM_USE_TBB
  // NOTE(hayk): At some point it seemed like this reproducably resulted in
  // deadlock. However, I don't know why and I can no longer reproduce it.
  // It either was a red herring or there is still a latent bug left to debug.
  std::unique_lock<std::mutex> lock(B_mutex_);
#endif

  const bool cachedBasis = static_cast<bool>(B_);
  const bool cachedJacobian = static_cast<bool>(H_B_);

  if (H) {
    if (!cachedJacobian) {
      // Compute Jacobian. Recomputes B_
      Matrix32 B;
      Matrix62 jacobian;
      Matrix33 H_B1_n, H_b1_B1, H_b2_n, H_b2_b1;

      // Choose the direction of the first basis vector b1 in the tangent plane
      // by crossing n with the chosen axis.
      const Point3 n(p_), axis = CalculateBestAxis();
      const Point3 B1 = gtsam::cross(n, axis, &H_B1_n);

      // Normalize result to get a unit vector: b1 = B1 / |B1|.
      B.col(0) = normalize(B1, &H_b1_B1);

      // Get the second basis vector b2, which is orthogonal to n and b1.
      B.col(1) = gtsam::cross(n, B.col(0), &H_b2_n, &H_b2_b1);

      // Chain rule tomfoolery to compute the jacobian.
      const Matrix32& H_n_p = B;
      jacobian.block<3, 2>(0, 0) = H_b1_B1 * H_B1_n * H_n_p;
      auto H_b1_p = jacobian.block<3, 2>(0, 0);
      jacobian.block<3, 2>(3, 0) = H_b2_n * H_n_p + H_b2_b1 * H_b1_p;

      // Cache the result and jacobian
      H_B_.reset(jacobian);
      B_.reset(B);
    }

    // Return cached jacobian, possibly computed just above
    *H = *H_B_;
  }

  if (!cachedBasis) {
    // Same calculation as above, without derivatives.
    // Done after H block, as that possibly computes B_ for the first time
    Matrix32 B;

    const Point3 n(p_), axis = CalculateBestAxis();
    const Point3 B1 = gtsam::cross(n, axis);
    B.col(0) = normalize(B1);
    B.col(1) = gtsam::cross(n, B.col(0));
    B_.reset(B);
  }

  return *B_;
}

/* ************************************************************************* */
Point3 Unit3Smooth::point3(OptionalJacobian<3, 2> H) const {
  if (H)
    *H = basis();
  return Point3(p_);
}

/* ************************************************************************* */
Vector3 Unit3Smooth::unitVector(OptionalJacobian<3, 2> H) const {
  if (H)
    *H = basis();
  return p_;
}

/* ************************************************************************* */
std::ostream& operator<<(std::ostream& os, const Unit3Smooth& pair) {
  os << pair.p_ << endl;
  return os;
}

/* ************************************************************************* */
void Unit3Smooth::print(const std::string& s) const {
  cout << s << ":" << p_ << endl;
}

/* ************************************************************************* */
Matrix3 Unit3Smooth::skew() const {
  return skewSymmetric(p_.x(), p_.y(), p_.z());
}

/* ************************************************************************* */
double Unit3Smooth::dot(const Unit3Smooth& q, OptionalJacobian<1, 2> H_p,
                  OptionalJacobian<1, 2> H_q) const {
  // Get the unit vectors of each, and the derivative.
  Matrix32 H_pn_p;
  Point3 pn = point3(H_p ? &H_pn_p : nullptr);

  Matrix32 H_qn_q;
  const Point3 qn = q.point3(H_q ? &H_qn_q : nullptr);

  // Compute the dot product of the Point3s.
  Matrix13 H_dot_pn, H_dot_qn;
  double d = gtsam::dot(pn, qn, H_p ? &H_dot_pn : nullptr, H_q ? &H_dot_qn : nullptr);

  if (H_p) {
    (*H_p) << H_dot_pn * H_pn_p;
  }

  if (H_q) {
    (*H_q) = H_dot_qn * H_qn_q;
  }

  return d;
}

/* ************************************************************************* */
Vector2 Unit3Smooth::error(const Unit3Smooth& q, OptionalJacobian<2, 2> H_q) const {
  // 2D error is equal to B'*q, as B is 3x2 matrix and q is 3x1
  const Vector2 xi = basis().transpose() * q.p_;
  if (H_q) {
    *H_q = basis().transpose() * q.basis();
  }
  return xi;
}

/* ************************************************************************* */
Vector2 Unit3Smooth::errorVector(const Unit3Smooth& q, OptionalJacobian<2, 2> H_p,
                           OptionalJacobian<2, 2> H_q) const {
  // Get the point3 of this, and the derivative.
  Matrix32 H_qn_q;
  const Point3 qn = q.point3(H_q ? &H_qn_q : nullptr);

  // 2D error here is projecting q into the tangent plane of this (p).
  Matrix62 H_B_p;
  Matrix23 Bt = basis(H_p ? &H_B_p : nullptr).transpose();
  Vector2 xi = Bt * qn;

  if (H_p) {
    // Derivatives of each basis vector.
    const Matrix32& H_b1_p = H_B_p.block<3, 2>(0, 0);
    const Matrix32& H_b2_p = H_B_p.block<3, 2>(3, 0);

    // Derivatives of the two entries of xi wrt the basis vectors.
    const Matrix13 H_xi1_b1 = qn.transpose();
    const Matrix13 H_xi2_b2 = qn.transpose();

    // Assemble dxi/dp = dxi/dB * dB/dp.
    const Matrix12 H_xi1_p = H_xi1_b1 * H_b1_p;
    const Matrix12 H_xi2_p = H_xi2_b2 * H_b2_p;
    *H_p << H_xi1_p, H_xi2_p;
  }

  if (H_q) {
    // dxi/dq is given by dxi/dqu * dqu/dq, where qu is the unit vector of q.
    const Matrix23 H_xi_qu = Bt;
    *H_q = H_xi_qu * H_qn_q;
  }

  return xi;
}

/* ************************************************************************* */
double Unit3Smooth::distance(const Unit3Smooth& q, OptionalJacobian<1, 2> H) const {
  Matrix2 H_xi_q;
  const Vector2 xi = error(q, H ? &H_xi_q : nullptr);
  const double theta = xi.norm();
  if (H)
    *H = (xi.transpose() / theta) * H_xi_q;
  return theta;
}

/* ************************************************************************* */
Unit3Smooth Unit3Smooth::Expmap(const Vector2& v, OptionalJacobian<2, 2> H) {
  double v_norm = v.norm();
  double sin_v_norm = sin(v_norm);

  if (H) {
    if (v_norm <= 0) {
      *H = Matrix2::Identity();
    } else {
      Matrix2 B = (Matrix2() << v, Vector2(-v(1), v(0))).finished() / v_norm;
      *H = B * (Matrix2() << 1, 0, /**/ 0, sin_v_norm/v_norm).finished() * B.transpose();
    }
  }

  if (v_norm <= 0) {
    return Unit3Smooth();
  }

  return Unit3Smooth(id * cos(v_norm) + id_tangent_basis * sin_v_norm * v / v_norm);
}

/* ************************************************************************* */
Vector2 Unit3Smooth::Logmap(const Unit3Smooth& p, OptionalJacobian<2, 2> H) {
  Vector2 d = id_tangent_basis.transpose() * p.p_;
  double d_norm = d.norm();
  double acos_id_dot_p = acos(id.dot(p.p_));

  if (H) {
    if (d_norm <= 0) {
      *H = Matrix2::Identity();
    } else {
      Matrix2 B = (Matrix2() << d, Vector2(-d(1), d(0))).finished() / d_norm;
      *H = B * (Matrix2() << 1, 0, /**/ 0, acos_id_dot_p/d_norm).finished() * B.transpose();
    }
  }

  if (d_norm <= 0) {
    return Vector2::Zero();
  }

  return acos_id_dot_p * d / d_norm;
}

/* ************************************************************************* */
Vector3 Unit3Smooth::action(Vector3 v) const {
    double cos_theta = id.dot(p_);
    if (cos_theta > -1) {
      Vector3 r = id.cross(p_); // rotation axis times sin(theta)
      Vector3 r_cross_v = r.cross(v);
      v += r_cross_v + r.cross(r_cross_v) / (1 + cos_theta); // rotate q
    } else {
      v *= -1;
    }
    return v;
}

/* ************************************************************************* */

}  // namespace gtsam
