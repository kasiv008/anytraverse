#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include "Unit3Smooth.h"

namespace gtsam {

class GravityFactor : public NoiseModelFactor1<Pose3> {
  Unit3Smooth bG_; // measured gravity in body frame
  Point3 nRef_;    // known gravity in navigation frame

public:
  GravityFactor(Key key, const Unit3Smooth &bG, const SharedNoiseModel &model,
                const Unit3Smooth &nRef = Unit3Smooth(0, 0, 1))
      : NoiseModelFactor1<Pose3>(model, key), bG_(bG), nRef_(nRef.point3()) {}

  Vector
  evaluateError(const Pose3 &nTb,
                boost::optional<Matrix &> H = boost::none) const override {
    Matrix33 D3_bRef_R;
    Matrix22 D_e_bRef;

    Rot3 nRb = nTb.rotation();
    Unit3Smooth bRef =
        Unit3Smooth::FromPoint3(nRb.unrotate(nRef_, H ? &D3_bRef_R : nullptr));
    Vector e = traits<Unit3Smooth>::Local(bG_, bRef, boost::none,
                                          H ? &D_e_bRef : nullptr);

    if (H) {
      Matrix23 D_bRef_R = bRef.basis().transpose() * D3_bRef_R;
      *H = Matrix::Zero(2, 6);
      H->block<2, 3>(0, 0) = D_e_bRef * D_bRef_R;
    }

    return e;
  }

  inline static void TransformMeasurement(Unit3Smooth &mean, Matrix2 &cov,
                                          const Matrix3 &R) {
    Matrix32 old_mean_basis = mean.basis();
    mean = Unit3Smooth::FromPoint3(R * mean.unitVector());
    Matrix2 H = mean.basis().transpose() * R * old_mean_basis;
    cov = H * cov * H.transpose();
  }
};

} // namespace gtsam
