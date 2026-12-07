#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include "Unit3Smooth.h"

namespace gtsam {

class YawFactor : public NoiseModelFactor1<Pose3> {
  Rot3 nRb_mean_inv_;

public:
  YawFactor(Key key, Rot3 nRb_mean)
      : NoiseModelFactor1<Pose3>(noiseModel::Constrained::All(1), key),
        nRb_mean_inv_(nRb_mean.inverse()) {}

  Vector
  evaluateError(const Pose3 &nTb,
                boost::optional<Matrix &> H = boost::none) const override {

    Rot3 nRb = nTb.rotation();

    Matrix33 D_Rdiff_nRb;
    Matrix33 D_e3_Rdiff;

    Rot3 Rdiff =
        traits<Rot3>::Compose(nRb, nRb_mean_inv_, H ? &D_Rdiff_nRb : nullptr);
    Vector3 e3 = traits<Rot3>::Logmap(Rdiff, H ? &D_e3_Rdiff : nullptr);
    Vector1 e(e3(2));

    if (H) {
      Matrix33 D_e3_nRb = D_e3_Rdiff * D_Rdiff_nRb;
      *H = Matrix::Zero(1, 6);
      H->block<1, 3>(0, 0) = D_e3_nRb.block<1, 3>(2, 0);
    }

    return e;
  }
};

} // namespace gtsam
