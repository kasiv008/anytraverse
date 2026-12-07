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
 * @author Ryan Nemiroff
 * @brief Develop a Unit3Smooth class - basically a point on a unit sphere.
 *        Modified to behave (mostly) like a Lie group. This is enabled by using a tangent space basis that is continuous except at -identity.
 */

#pragma once

#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/base/Lie.h>
#include <gtsam/base/Vector.h>
// #include <gtsam/base/VectorSerialization.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/dllexport.h>

#include <boost/optional.hpp>

#include <random>
#include <string>

#ifdef GTSAM_USE_TBB
#include <mutex> // std::mutex
#endif

namespace gtsam {

/// Represents a 3D point on a unit sphere.
class Unit3Smooth : public LieGroup<Unit3Smooth, 2> {

private:

  static const Vector3 id;
  static const Matrix32 id_tangent_basis;

  Vector3 p_; ///< The location of the point on the unit sphere
  mutable boost::optional<Matrix32> B_; ///< Cached basis
  mutable boost::optional<Matrix62> H_B_; ///< Cached basis derivative

#ifdef GTSAM_USE_TBB
  mutable std::mutex B_mutex_; ///< Mutex to protect the cached basis.
#endif

public:

  enum {
    dimension = 2
  };

  /// @name Constructors
  /// @{

  /// Default constructor
  Unit3Smooth() :
      p_(id) {
  }

  /// Construct from point
  explicit Unit3Smooth(const Vector3& p) :
      p_(p.normalized()) {
  }

  /// Construct from x,y,z
  Unit3Smooth(double x, double y, double z) :
      p_(x, y, z) {
    p_.normalize();
  }

  /// Construct from 2D point in plane at focal length f
  /// Unit3Smooth(p,1) can be viewed as normalized homogeneous coordinates of 2D point
  explicit Unit3Smooth(const Point2& p, double f) : p_(p.x(), p.y(), f) {
    p_.normalize();
  }

  /// Copy constructor
  Unit3Smooth(const Unit3Smooth& u) {
    p_ = u.p_;
  }

  /// Copy assignment
  Unit3Smooth& operator=(const Unit3Smooth & u) {
    p_ = u.p_;
    B_ = u.B_;
    H_B_ = u.H_B_;
    return *this;
  }

  /// Named constructor from Point3 with optional Jacobian
  static Unit3Smooth FromPoint3(const Point3& point, //
      OptionalJacobian<2, 3> H = boost::none);

  /**
   * Random direction, using boost::uniform_on_sphere
   * Example:
   *   std::mt19937 engine(42);
   *   Unit3Smooth unit = Unit3Smooth::Random(engine);
   */
  static Unit3Smooth Random(std::mt19937 & rng);

  /// @}

  /// @name Testable
  /// @{

  friend std::ostream& operator<<(std::ostream& os, const Unit3Smooth& pair);

  /// The print fuction
  void print(const std::string& s = std::string()) const;

  /// The equals function with tolerance
  bool equals(const Unit3Smooth& s, double tol = 1e-9) const {
    return equal_with_abs_tol(p_, s.p_, tol);
  }
  /// @}

  /// @name Other functionality
  /// @{

  Point3 CalculateBestAxis() const;

  /**
   * Returns the local coordinate frame to tangent plane
   * It is a 3*2 matrix [b1 b2] composed of two orthogonal directions
   * tangent to the sphere at the current direction.
   * Provides derivatives of the basis with the two basis vectors stacked up as a 6x1.
   */
  const Matrix32& basis(OptionalJacobian<6, 2> H = boost::none) const;

  /// Return skew-symmetric associated with 3D point on unit sphere
  Matrix3 skew() const;

  /// Return unit-norm Point3
  Point3 point3(OptionalJacobian<3, 2> H = boost::none) const;

  /// Return unit-norm Vector
  Vector3 unitVector(OptionalJacobian<3, 2> H = boost::none) const;

  /// Return scaled direction as Point3
  friend Point3 operator*(double s, const Unit3Smooth& d) {
    return Point3(s * d.p_);
  }

  /// Return dot product with q
  double dot(const Unit3Smooth& q, OptionalJacobian<1,2> H1 = boost::none, //
                             OptionalJacobian<1,2> H2 = boost::none) const;

  /// Signed, vector-valued error between two directions
  /// @deprecated, errorVector has the proper derivatives, this confusingly has only the second.
  Vector2 error(const Unit3Smooth& q, OptionalJacobian<2, 2> H_q = boost::none) const;

  /// Signed, vector-valued error between two directions
  /// NOTE(hayk): This method has zero derivatives if this (p) and q are orthogonal.
  Vector2 errorVector(const Unit3Smooth& q, OptionalJacobian<2, 2> H_p = boost::none, //
                      OptionalJacobian<2, 2> H_q = boost::none) const;

  /// Distance between two directions
  double distance(const Unit3Smooth& q, OptionalJacobian<1, 2> H = boost::none) const;

  /// Cross-product between two Unit3s
  Unit3Smooth cross(const Unit3Smooth& q) const {
    return Unit3Smooth(p_.cross(q.p_));
  }

  /// Cross-product w Point3
  Point3 cross(const Point3& q) const {
    return point3().cross(q);
  }

  /// @}

  /// @name Manifold
  /// @{

  /// Dimensionality of tangent space = 2 DOF
  inline static size_t Dim() {
    return 2;
  }

  /// Dimensionality of tangent space = 2 DOF
  inline size_t dim() const {
    return 2;
  }

  /// Return identity element
  inline static Unit3Smooth identity() { return Unit3Smooth(); }

  /// Return identity element (required by GTSAM Lie group interface)
  inline static Unit3Smooth Identity() { return identity(); }

  /// @}
  /// @name Group
  /// @{

  /** inverse */
  Unit3Smooth inverse() const { return Unit3Smooth(2*id.dot(p_)*id - p_); }

  /** Compose */
  Unit3Smooth operator*(const Unit3Smooth& q) const {
    return Unit3Smooth(action(q.p_));
  }

  /// @}
  /// @name Lie Group
  /// @{

  /// Exponential map at identity
  static Unit3Smooth Expmap(const Vector2& v, ChartJacobian H = boost::none);

  /// Log map at identity
  static Vector2 Logmap(const Unit3Smooth& p, ChartJacobian H = boost::none);

  /** Calculate Adjoint map */
  Matrix2 AdjointMap() const {
    // With S2 not being a Lie group and having a non-associative operation, it probably doesn't have an adjoint map (at least not a linear one).
    // Identity should yield approximately correct Jacobians when the value is close to the identity, and also when the two values are near eachother in Between().
    return Matrix2::Identity();
  }

  // Chart at origin simply uses exponential map and its inverse
  struct ChartAtOrigin {
    static Unit3Smooth Retract(const Vector2& v, ChartJacobian H = boost::none) {
      return Expmap(v, H);
    }
    static Vector2 Local(const Unit3Smooth& p, ChartJacobian H = boost::none) {
      return Logmap(p, H);
    }
  };

  using LieGroup<Unit3Smooth, 2>::inverse; // version with derivative

  /// @}
  /// @name Group Action on Vector3
  /// @{

  /** rotate vector */
  Vector3 action(Vector3 v) const;

private:

  /// @name Advanced Interface
  /// @{
  /** Serialization function */
  friend class boost::serialization::access;
  template<class ARCHIVE>
  void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
    ar & BOOST_SERIALIZATION_NVP(p_);
  }

  /// @}

public:
  GTSAM_MAKE_ALIGNED_OPERATOR_NEW
};

// Define GTSAM traits
template<> struct traits<Unit3Smooth> : public internal::LieGroup<Unit3Smooth> {
};

template<> struct traits<const Unit3Smooth> : public internal::LieGroup<Unit3Smooth> {
};

} // namespace gtsam
