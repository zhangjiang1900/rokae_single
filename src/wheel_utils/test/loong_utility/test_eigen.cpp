#include <gtest/gtest.h>

#include <Eigen/Dense>

#include <cmath>

#include "loong_utility/eigen.h"
#include "loong_utility/algorithms.h"

namespace
{

// 节卡：SXYZ

enum RotationOrder
{
  SXYZ,
  SZYX
};

/// @brief 使用外部提供的欧拉角实现生成 4x4 位姿矩阵
/// @param c_pos 长度为 6 的位姿数组，顺序为 [x, y, z, rx, ry, rz]，rx, ry, rz 的单位为弧度
/// @param order 欧拉角顺序
/// @return 4x4 齐次变换矩阵
Eigen::Matrix4d EulerToMatrix(const double c_pos[6], RotationOrder order)
{
  if (order == SXYZ) {
    const Eigen::Quaterniond q =
      Eigen::AngleAxisd(c_pos[5], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(c_pos[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(c_pos[3], Eigen::Vector3d::UnitX());
    const Eigen::Vector3d trans(c_pos[0], c_pos[1], c_pos[2]);
    const Eigen::Affine3d t_affine = Eigen::Translation3d(trans) * q;
    return t_affine.matrix();
  }

  if (order == SZYX) {
    const Eigen::Quaterniond q =
      Eigen::AngleAxisd(c_pos[5], Eigen::Vector3d::UnitX()) *
      Eigen::AngleAxisd(c_pos[4], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(c_pos[3], Eigen::Vector3d::UnitZ());
    const Eigen::Vector3d trans(c_pos[0], c_pos[1], c_pos[2]);
    const Eigen::Affine3d t_affine = Eigen::Translation3d(trans) * q;
    return t_affine.matrix();
  }

  return Eigen::Matrix4d::Identity();
}

/// @brief 使用外部提供的四元数实现生成 4x4 位姿矩阵
/// @param c_pos 长度为 7 的位姿数组，顺序为 [x, y, z, qw, qx, qy, qz]
/// @return 4x4 齐次变换矩阵
Eigen::Matrix4d QuatToMatrix(const double c_pos[7])
{
  Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
  Eigen::Quaterniond quat(c_pos[3], c_pos[4], c_pos[5], c_pos[6]);
  quat.normalize();
  matrix.block<3, 3>(0, 0) = quat.toRotationMatrix();
  matrix.block<3, 1>(0, 3) = Eigen::Vector3d(c_pos[0], c_pos[1], c_pos[2]);
  return matrix;
}

/// @brief 使用外部提供的矩阵转欧拉角实现，从 4x4 位姿矩阵解析出平移和欧拉角
/// @param t 输入 4x4 齐次变换矩阵
/// @param c_pos 输出长度为 6 的位姿数组，顺序为 [x, y, z, rx, ry, rz]，rx, ry, rz 的单位为弧度
/// @param order 欧拉角顺序
void MatrixToEuler(const Eigen::Matrix4d & t, double c_pos[6], RotationOrder order)
{
  c_pos[0] = t(0, 3);
  c_pos[1] = t(1, 3);
  c_pos[2] = t(2, 3);

  const Eigen::Matrix3d r = t.block<3, 3>(0, 0);
  if (order == SXYZ) {
    c_pos[3] = std::atan2(r(2, 1), r(2, 2));
    c_pos[4] = std::atan2(-r(2, 0), std::sqrt(r(2, 1) * r(2, 1) + r(2, 2) * r(2, 2)));
    c_pos[5] = std::atan2(r(1, 0), r(0, 0));
    if (std::fabs(c_pos[4]) > M_PI / 2 - 1e-3) {
      c_pos[5] = 0.0;
    }
    return;
  }

  if (order == SZYX) {
    c_pos[3] = std::atan2(r(1, 0), r(0, 0));
    c_pos[4] = std::asin(-r(2, 0));
    c_pos[5] = std::atan2(r(2, 1), r(2, 2));
    if (std::fabs(c_pos[4]) > M_PI / 2 - 1e-3) {
      c_pos[3] = 0.0;
    }
  }
}

void ExpectMatrixNear(
  const Eigen::MatrixXd & actual, const Eigen::MatrixXd & expected, double tolerance)
{
  ASSERT_EQ(actual.rows(), expected.rows());
  ASSERT_EQ(actual.cols(), expected.cols());
  for (Eigen::Index row = 0; row < actual.rows(); ++row) {
    for (Eigen::Index col = 0; col < actual.cols(); ++col) {
      EXPECT_NEAR(actual(row, col), expected(row, col), tolerance)
        << "row=" << row << ", col=" << col;
    }
  }
}

void ExpectVectorNear(
  const Eigen::VectorXd & actual, const Eigen::VectorXd & expected, double tolerance)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (Eigen::Index index = 0; index < actual.size(); ++index) {
    EXPECT_NEAR(actual(index), expected(index), tolerance) << "index=" << index;
  }
}

}  // namespace

TEST(EigenConversionTest, XyzEulerToMatrixMatchesRpy2R)
{
  const double pose[6] = {1.0, -2.0, 3.5, 0.31, -0.42, 0.73};

  // SXYZ = rpy
  const Eigen::Matrix4d expected = EulerToMatrix(pose, SXYZ);

  Eigen::Matrix4d actual = Eigen::Matrix4d::Identity();
  actual.block<3, 3>(0, 0) = Ei::rpy2R(pose[3], pose[4], pose[5]);
  actual.block<3, 1>(0, 3) = Eigen::Vector3d(pose[0], pose[1], pose[2]);

  ExpectMatrixNear(actual, expected, 1e-12);
}

TEST(EigenConversionTest, MatrixToXyzEulerMatchesR2rpy)
{
  const double pose[6] = {0.5, -1.2, 2.8, -0.41, 0.37, 1.13};
  const Eigen::Matrix4d transform = EulerToMatrix(pose, SXYZ);
  const mat3d rotation = transform.block<3, 3>(0, 0);

  double expected_pose[6] = {};
  MatrixToEuler(transform, expected_pose, SXYZ);

  const vec3d actual_rpy = Ei::R2rpy(rotation);
  const Eigen::Vector3d expected_rpy(expected_pose[3], expected_pose[4], expected_pose[5]);

  ExpectVectorNear(actual_rpy, expected_rpy, 1e-12);
}

TEST(EigenConversionTest, QuaternionToMatrixMatchesReference)
{
  // xyz，wxyz
  const double pose[7] = {1.2, -0.5, 2.3, 0.78, -0.11, 0.42, 0.44};
  const Eigen::Matrix4d expected = QuatToMatrix(pose);

  vec7d eig_pose;
  for (int index = 0; index < 7; ++index) {
    eig_pose[index] = pose[index];
  }

  const mat4d actual_from_pose = Ei::quat2mat<double>(eig_pose);
  const mat4d actual_from_scalars =
    Ei::qua2Mat<double>(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5], pose[6]);

  ExpectMatrixNear(actual_from_pose, expected, 1e-12);
  ExpectMatrixNear(actual_from_scalars, expected, 1e-12);
}

TEST(EigenConversionTest, QuaternionPoseToXyzRpyMatchesReference)
{
  const double pose[7] = {0.3, -1.1, 2.4, 0.86, 0.12, -0.31, 0.38};
  const Eigen::Matrix4d transform = QuatToMatrix(pose);

  double expected_pose[6] = {};
  MatrixToEuler(transform, expected_pose, SXYZ);

  double actual_pose[6] = {};
  Ei::quatPose2xyzrpy(pose, actual_pose);

  const Eigen::Vector<double, 6> expected = Eigen::Map<Eigen::Vector<double, 6>>(expected_pose);
  const Eigen::Vector<double, 6> actual = Eigen::Map<Eigen::Vector<double, 6>>(actual_pose);

  ExpectVectorNear(actual, expected, 1e-12);
}

TEST(EigenConversionTest, XyzRpyPoseToQuaternionPoseMatchesReference)
{
  const double pose[6] = {0.8, -0.6, 1.7, 0.35, -0.28, 1.04};
  const Eigen::Matrix4d transform = EulerToMatrix(pose, SXYZ);

  Eigen::Quaterniond q(transform.block<3, 3>(0, 0));
  q.normalize();

  double expected_pose[7] = {};
  expected_pose[0] = pose[0];
  expected_pose[1] = pose[1];
  expected_pose[2] = pose[2];
  expected_pose[3] = q.w();
  expected_pose[4] = q.x();
  expected_pose[5] = q.y();
  expected_pose[6] = q.z();

  double actual_pose[7] = {};
  Ei::xyzrpyPose2quatPose(pose, actual_pose);

  const Eigen::Vector<double, 7> expected = Eigen::Map<Eigen::Vector<double, 7>>(expected_pose);
  const Eigen::Vector<double, 7> actual = Eigen::Map<Eigen::Vector<double, 7>>(actual_pose);

  ExpectVectorNear(actual, expected, 1e-6);
}

TEST(EigenConversionTest, QuaternionMatrixRoundTripKeepsTransform)
{
  vec7f pose;
  pose << 0.25F, -0.75F, 1.5F, 0.61F, -0.27F, 0.19F, 0.72F;

  const mat4f transform = Ei::quat2mat<float>(pose);
  const vec7f roundtrip_pose = Ei::mat2quat(transform);
  const mat4f roundtrip_transform = Ei::quat2mat<float>(roundtrip_pose);

  ExpectMatrixNear(transform.cast<double>(), roundtrip_transform.cast<double>(), 1e-5);
}

TEST(EigenConversionTest, Test)
{
  // left arm
  double pose[6] = {0,0,0,90*Deg2rad,0,180*Deg2rad};
  double xyzrpy_pose[7] = {};
  Ei::xyzrpyPose2quatPose(pose, xyzrpy_pose);
  std::cout << "rpy pose: ";
  for (int i = 0; i < 6; ++i) {
    std::cout << pose[i] << " ";
  }
  std::cout << std::endl;
  std::cout << "quat pose: ";
  for (int i = 0; i < 7; ++i) {
    std::cout << xyzrpy_pose[i] << " ";
  }
  std::cout << std::endl;

  // right arm
  pose[3] = -149.90*Deg2rad;
  pose[4] = -65.54*Deg2rad;
  pose[5] = -5.45*Deg2rad;
  Ei::xyzrpyPose2quatPose(pose, xyzrpy_pose);
  std::cout << "rpy pose: ";
  for (int i = 0; i < 6; ++i) {
    std::cout << pose[i] << " ";
  }
  std::cout << std::endl;
  std::cout << "quat pose: ";
  for (int i = 0; i < 7; ++i) {
    std::cout << xyzrpy_pose[i] << " ";
  }
  std::cout << std::endl;
  std::cout << "test" << std::endl;
  double quat[7] = {0,0,0, 0.464242, 0.16245, 0.794179, 0.356888};
  double rpy[6] = {};
  Ei::quatPose2xyzrpy(quat, rpy);
  double new_quat[7] = {};
  Ei::xyzrpyPose2quatPose(rpy, new_quat);
  for (int i = 0; i < 7; ++i) {
    std::cout << new_quat[i] << " ";
  }
  std::cout << std::endl;

  

}



int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
