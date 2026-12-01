#include <gtest/gtest.h>

#include <sophus/so3.hpp>

#include "map_builder/lidar_measurement_model.h"

namespace
{

Eigen::Matrix<double, 1, 3> finiteDifferenceRotationJacobian(
  const Eigen::Matrix3d & r_wi,
  const Eigen::Matrix3d & r_il,
  const Eigen::Vector3d & t_il,
  const Eigen::Vector3d & laser_point,
  const Eigen::Vector3d & normal,
  const Eigen::Vector3d & t_wi)
{
  constexpr double epsilon = 1e-7;
  Eigen::Matrix<double, 1, 3> result;
  const Eigen::Vector3d point_imu = r_il * laser_point + t_il;

  for (int axis = 0; axis < 3; ++axis)
  {
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta(axis) = epsilon;
    const double residual_plus =
      normal.dot(r_wi * Sophus::SO3d::exp(delta).matrix() * point_imu + t_wi);
    const double residual_minus =
      normal.dot(r_wi * Sophus::SO3d::exp(-delta).matrix() * point_imu + t_wi);
    result(axis) = (residual_plus - residual_minus) / (2.0 * epsilon);
  }

  return result;
}

TEST(LidarMeasurementModel, RotationJacobianMatchesRightPerturbationFiniteDifference)
{
  const Eigen::Matrix3d r_wi =
    (Eigen::AngleAxisd(0.31, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-0.17, Eigen::Vector3d::UnitY())).toRotationMatrix();
  const Eigen::Matrix3d r_il =
    Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Vector3d t_il(-0.011, -0.02329, 0.04412);
  const Eigen::Vector3d laser_point(3.2, -1.4, 0.7);
  const Eigen::Vector3d normal = Eigen::Vector3d(0.4, -0.2, 0.9).normalized();
  const Eigen::Vector3d t_wi(83.0, -47.0, 12.0);

  const auto analytical = fastlio2::pointToPlaneRotationJacobian(
    r_wi, r_il, t_il, laser_point, normal);
  const auto numerical = finiteDifferenceRotationJacobian(
    r_wi, r_il, t_il, laser_point, normal, t_wi);

  EXPECT_TRUE(analytical.isApprox(numerical, 1e-6));
}

TEST(LidarMeasurementModel, NumericalRotationJacobianIsIndependentOfWorldTranslation)
{
  const Eigen::Matrix3d r_wi =
    Eigen::AngleAxisd(-0.42, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d r_il = Eigen::Matrix3d::Identity();
  const Eigen::Vector3d t_il(-0.011, -0.02329, 0.04412);
  const Eigen::Vector3d laser_point(5.0, 1.2, -0.4);
  const Eigen::Vector3d normal = Eigen::Vector3d(-0.3, 0.8, 0.5).normalized();

  const auto at_origin = finiteDifferenceRotationJacobian(
    r_wi, r_il, t_il, laser_point, normal, Eigen::Vector3d::Zero());
  const auto far_from_origin = finiteDifferenceRotationJacobian(
    r_wi, r_il, t_il, laser_point, normal, Eigen::Vector3d(120.0, -90.0, 30.0));

  EXPECT_TRUE(at_origin.isApprox(far_from_origin, 1e-6));
}

}  // namespace
