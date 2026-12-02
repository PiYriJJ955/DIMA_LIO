#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace LI2Sup {

// Preserve the parameter convention explicitly, independent of Eigen's
// storage order: translation followed by three columns of T_imu_lidar.R.
// Scalar 模板决定输出使用的数值精度。参数顺序固定为平移加旋转矩阵列。
template <typename Scalar>
Eigen::Matrix<Scalar, 3, 3> ReadLidarImuRotation(
    const std::vector<double>& extrinsic) {
  if (extrinsic.size() != 12) {
    throw std::invalid_argument("lio.extrinsic.lidar_imu requires 12 values");
  }
  Eigen::Matrix<Scalar, 3, 3> rotation;
  for (int col = 0; col < 3; ++col) {
    for (int row = 0; row < 3; ++row) {
      // 按列下标计算 YAML 中的元素位置，和 Eigen 内部存储布局无关。
      rotation(row, col) = static_cast<Scalar>(extrinsic[3 + 3 * col + row]);
    }
  }
  return rotation;
}

// /initialpose is an IMU pose and may already include the mounting tilt.
// Take only its heading; measured gravity supplies roll/pitch exactly once.
template <typename Scalar>
Eigen::Matrix<Scalar, 3, 3> GravityAlignedSeedRotation(
    const Eigen::Matrix<Scalar, 3, 3>& seed_rotation,
    const Eigen::Matrix<Scalar, 3, 1>& gravity,
    const Eigen::Matrix<Scalar, 3, 1>& reference_gravity) {
  using Matrix = Eigen::Matrix<Scalar, 3, 3>;
  using Vector = Eigen::Matrix<Scalar, 3, 1>;
  Matrix tilt = Eigen::Quaternion<Scalar>::FromTwoVectors(
      gravity, reference_gravity).toRotationMatrix();
  const Scalar tilt_yaw = std::atan2(tilt(1, 0), tilt(0, 0));
  const Scalar seed_yaw = std::atan2(seed_rotation(1, 0), seed_rotation(0, 0));
  return Eigen::AngleAxis<Scalar>(seed_yaw - tilt_yaw, Vector::UnitZ())
             .toRotationMatrix() * tilt;
}

}  // namespace LI2Sup
