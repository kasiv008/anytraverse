#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include "Unit3Smooth.h"

namespace gtsam {

class AccelFactor : public NoiseModelFactor3<Vector9, Vector3, Unit3Smooth> {
  Matrix39 A_S_;
  Matrix33 A_b_;
  Matrix33 A_g_;
  Vector3 m_dp_;

public:
  AccelFactor(Key j1, Key j2, Key j3, Matrix39 A_S, Matrix33 A_b, Matrix33 A_g,
              Vector3 dp, const SharedNoiseModel &model)
      : NoiseModelFactor3<Vector9, Vector3, Unit3Smooth>(model, j1, j2, j3),
        A_S_(A_S), A_b_(A_b), A_g_(A_g), m_dp_(dp) {}

  Vector
  evaluateError(const Vector9 &S, const Vector3 &b, const Unit3Smooth &g,
                boost::optional<Matrix &> H1 = boost::none,
                boost::optional<Matrix &> H2 = boost::none,
                boost::optional<Matrix &> H3 = boost::none) const override {
    Vector3 g_vec;

    if (H1) {
      *H1 = A_S_;
    }
    if (H2) {
      *H2 = A_b_;
    }
    if (H3) {
      Matrix32 H_m_to_v; // Jacobian of identity (no-op) function with input
                         // on manifold and output in the vector space R3.
      g_vec = g.unitVector(&H_m_to_v);
      *H3 = A_g_ * H_m_to_v;
    } else {
      g_vec = g.unitVector();
    }
    Vector3 h = A_S_ * S + A_b_ * b + A_g_ * g_vec;
    return h - m_dp_;
  }
};

} // namespace gtsam
