#include "lio/extrinsic_conventions.h"
#include <gtest/gtest.h>

namespace {
using Matrix = Eigen::Matrix3d;
using Vector = Eigen::Vector3d;
constexpr double kPitch = 23.5 * 3.14159265358979323846 / 180.;

Matrix rotation(double roll, double pitch, double yaw) {
  return (Eigen::AngleAxisd(yaw, Vector::UnitZ()) *
          Eigen::AngleAxisd(pitch, Vector::UnitY()) *
          Eigen::AngleAxisd(roll, Vector::UnitX())).toRotationMatrix();
}

TEST(ExtrinsicConventions, ColumnMajorParametersInvertTheFrontMount) {
  const std::vector<double> params = {
      -.324795752, 0., -.261173734,
      .917060074, 0., .398749069, 0., 1., 0., -.398749069, 0., .917060074};
  Matrix imu_from_base = LI2Sup::ReadLidarImuRotation<double>(params);
  Matrix base_from_imu = rotation(0., kPitch, 0.);
  EXPECT_TRUE(imu_from_base.isApprox(base_from_imu.transpose(), 1.e-8));
  Vector offset(params[0], params[1], params[2]);
  EXPECT_TRUE((base_from_imu * offset + Vector(.402, 0., .110))
                  .isMuchSmallerThan(1., 1.e-8));
  Vector base_point(10., 2., .5);
  Vector imu_point = imu_from_base * base_point + offset;
  EXPECT_TRUE((base_from_imu * imu_point + Vector(.402, 0., .110))
                  .isApprox(base_point, 1.e-8));
}

TEST(ExtrinsicConventions, RejectsIncompleteParameters) {
  EXPECT_THROW(LI2Sup::ReadLidarImuRotation<double>(std::vector<double>(11)),
               std::invalid_argument);
}

TEST(ExtrinsicConventions, FullImuSeedDoesNotDoubleTheMountPitch) {
  Matrix mount = rotation(0., kPitch, 0.);
  Vector reference_gravity(0., 0., -9.7946);
  for (double yaw : {-2.4, 0., 1.7}) {
    Matrix expected = rotation(0., 0., yaw) * mount;
    Vector gravity = expected.transpose() * reference_gravity;
    Matrix result = LI2Sup::GravityAlignedSeedRotation(
        expected, gravity, reference_gravity);
    EXPECT_TRUE(result.isApprox(expected, 1.e-10));
    Matrix heading_only = rotation(0., 0., yaw);
    EXPECT_TRUE(LI2Sup::GravityAlignedSeedRotation(
        heading_only, gravity, reference_gravity).isApprox(expected, 1.e-10));
  }
}

TEST(ExtrinsicConventions, MeasuredGravityPreservesVehicleSlopeAndHeading) {
  Vector reference_gravity(0., 0., -9.7946);
  for (double roll : {-.15, .12}) {
    for (double pitch : {-.2, .25}) {
      for (double yaw : {-2.4, 0., 1.7}) {
        Matrix expected = rotation(roll, pitch, yaw) * rotation(0., kPitch, 0.);
        Vector gravity = expected.transpose() * reference_gravity;
        Matrix result = LI2Sup::GravityAlignedSeedRotation(
            expected, gravity, reference_gravity);
        EXPECT_TRUE(result.isApprox(expected, 1.e-10));
        EXPECT_TRUE((result * gravity).isApprox(reference_gravity, 1.e-10));
      }
    }
  }
}
}  // namespace
