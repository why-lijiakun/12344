#include <gtest/gtest.h>

#include "map_builder/ieskf.h"

namespace
{

constexpr double kExpectedGravityMagnitudeMps2 = 9.7913;

TEST(GravityCalibration, UsesMeasuredMagnitudeForDefaultState)
{
  const State state;

  EXPECT_DOUBLE_EQ(State::gravity, kExpectedGravityMagnitudeMps2);
  EXPECT_DOUBLE_EQ(state.g.norm(), kExpectedGravityMagnitudeMps2);
}

TEST(GravityCalibration, UsesMeasuredMagnitudeWhenInitializingDirection)
{
  State state;
  state.initGravityDir(V3D(1.0, 2.0, -3.0));

  EXPECT_NEAR(state.g.norm(), kExpectedGravityMagnitudeMps2, 1e-12);
}

TEST(GravityCalibration, S2BasisAndBoxplusPreserveNormAndRoundtripBoxminus)
{
  State ref;
  ref.initGravityDir(V3D(0.12, -0.08, -0.99));
  const auto B = gravityBasis(ref.g);

  EXPECT_NEAR((B.transpose() * ref.g).norm(), 0.0, 1e-12);
  EXPECT_TRUE((B.transpose() * B).isApprox(Eigen::Matrix2d::Identity(), 1e-12));

  V23D delta = V23D::Zero();
  delta(21) = 0.035;
  delta(22) = -0.022;
  State perturbed = ref;
  perturbed += delta;

  EXPECT_NEAR(perturbed.g.norm(), kExpectedGravityMagnitudeMps2, 1e-12);
  const V23D recovered = perturbed.minus23(ref);
  EXPECT_NEAR(recovered(21), delta(21), 1e-9);
  EXPECT_NEAR(recovered(22), delta(22), 1e-9);
}

TEST(GravityCalibration, EmptyObservationDoesNotOverwritePredictedCovariance)
{
  IESKF kf;
  kf.P() = M23D::Identity() * 0.04;
  kf.setLossFunction([](State &, SharedState &shared) { shared.valid = false; });
  kf.update();

  EXPECT_NEAR(kf.P()(5, 5), 0.04, 1e-12);
  EXPECT_NEAR(kf.P()(21, 21), 0.04, 1e-12);
}

}  // namespace
