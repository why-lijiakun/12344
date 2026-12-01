#pragma once

#include <Eigen/Core>
#include <sophus/so3.hpp>

namespace fastlio2
{

/// @brief 计算点到平面残差对旋转右扰动的导数，返回一行三列。模板参数 double、1、3 指定元素类型和矩阵大小；inline 函数定义可放在头文件（8.1、第14章）。
inline Eigen::Matrix<double, 1, 3> pointToPlaneRotationJacobian(
  const Eigen::Matrix3d & r_wi,
  const Eigen::Matrix3d & r_il,
  const Eigen::Vector3d & t_il,
  const Eigen::Vector3d & laser_point,
  const Eigen::Vector3d & normal)
{
  const Eigen::Vector3d point_imu = r_il * laser_point + t_il;
  return -normal.transpose() * r_wi * Sophus::SO3d::hat(point_imu);
}

}  // namespace fastlio2
