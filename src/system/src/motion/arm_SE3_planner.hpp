/*
 * SE(3) 在线增量轨迹规划器
 *
 * 功能：
 * 1. 不预设 A -> B 的总时间
 * 2. 每个控制周期朝目标位姿推进一小步
 * 3. 限制线速度、线加速度、线 jerk
 * 4. 限制角速度、角加速度、角 jerk
 * 5. 平移使用欧氏空间积分
 * 6. 姿态使用 SO(3) Exp / Log 更新，始终保持合法旋转矩阵
 * 7. 内部状态使用上一周期命令位姿，不会每周期退回实际反馈重新规划
 *
 * 单位：
 * - 位置：m
 * - 线速度：m/s
 * - 线加速度：m/s^2
 * - 线 jerk：m/s^3
 * - 角度：rad
 * - 角速度：rad/s
 * - 角加速度：rad/s^2
 * - 角 jerk：rad/s^3
 */

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

class ArmSE3Planner
{
public:
  struct Parameters
  {
    // ---------------- 平移约束 ----------------

    // 最大末端线速度，单位 m/s
    double max_linear_velocity{0.10};

    // 最大末端线加速度，单位 m/s^2
    double max_linear_acceleration{0.50};

    // 最大末端线 jerk，单位 m/s^3
    double max_linear_jerk{5.0};

    // 平移一阶跟随时间常数
    //
    // desired_linear_velocity = position_error / linear_time_constant
    //
    // 越小：跟随越快、越硬
    // 越大：跟随越慢、越柔和
    double linear_time_constant{0.10};

    // ---------------- 旋转约束 ----------------

    // 最大角速度，单位 rad/s
    double max_angular_velocity{0.80};

    // 最大角加速度，单位 rad/s^2
    double max_angular_acceleration{3.0};

    // 最大角 jerk，单位 rad/s^3
    double max_angular_jerk{30.0};

    // 姿态一阶跟随时间常数
    double angular_time_constant{0.10};

    // ---------------- 控制周期 ----------------

    // 8 ms 控制周期
    double period{0.008};

    // ---------------- 到达阈值 ----------------

    // 位置到达阈值，默认 0.1 mm
    double position_tolerance{1e-4};

    // 姿态到达阈值，默认约 0.057°
    double orientation_tolerance{1e-3};

    // 停止时线速度阈值
    double linear_velocity_tolerance{1e-3};

    // 停止时角速度阈值
    double angular_velocity_tolerance{2e-3};

    // 停止时线加速度阈值
    double linear_acceleration_tolerance{1e-2};

    // 停止时角加速度阈值
    double angular_acceleration_tolerance{2e-2};
  };

public:
  ArmSE3Planner()
  : ArmSE3Planner(Parameters())
  {
  }

  explicit ArmSE3Planner(const Parameters& parameters)
  : params_(parameters)
  {
    sanitizeParameters();

    min_stop_linear_velocity_ =
      std::max(params_.max_linear_velocity * 0.02, 1e-4);

    min_stop_angular_velocity_ =
      std::max(params_.max_angular_velocity * 0.02, 1e-4);
  }

  /**
   * @brief 使用当前机械臂实际末端位姿初始化规划器
   *
   * 一般在：
   * 1. 程序启动
   * 2. 开始一次新的伺服运动
   * 3. 退出急停后重新启动
   *
   * 调用一次。
   */
  bool reset(const Eigen::Isometry3d& current_pose)
  {
    if (!isValidPose(current_pose)) {
      initialized_ = false;
      return false;
    }

    position_ = current_pose.translation();
    rotation_ = normalizeRotation(current_pose.rotation());

    linear_velocity_.setZero();
    linear_acceleration_.setZero();

    angular_velocity_.setZero();
    angular_acceleration_.setZero();

    translation_reached_ = false;
    rotation_reached_ = false;
    initialized_ = true;

    return true;
  }

  /**
   * @brief 每个控制周期调用一次
   *
   * @param target_pose 当前目标末端位姿
   * @param current_pose 当前机械臂实际末端位姿
   *
   * current_pose 只在规划器未初始化时使用。
   * 初始化之后不会每周期用实际位姿覆盖内部命令状态。
   *
   * @return 下一周期应当执行的末端命令位姿
   */
  Eigen::Isometry3d update(
    const Eigen::Isometry3d& target_pose,
    const Eigen::Isometry3d& current_pose)
  {
    // 第一次调用时，以实际机械臂位姿初始化
    if (!initialized_) {
      if (!reset(current_pose)) {
        return Eigen::Isometry3d::Identity();
      }
    }

    // 无效目标不更新，保持上一周期命令
    if (!isValidPose(target_pose)) {
      translation_reached_ = false;
      rotation_reached_ = false;
      return getCommandPose();
    }

    const Eigen::Vector3d target_position = target_pose.translation();

    // 将目标旋转投影回合法 SO(3)
    const Eigen::Matrix3d target_rotation =
      normalizeRotation(target_pose.rotation());

    updateTranslation(target_position);
    updateRotation(target_rotation);

    return getCommandPose();
  }

  /**
   * @brief 查询当前规划出的命令位姿
   */
  Eigen::Isometry3d getCommandPose() const
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = rotation_;
    pose.translation() = position_;
    return pose;
  }

  bool isInitialized() const
  {
    return initialized_;
  }

  /**
   * @brief 位置和姿态是否都已到达
   */
  bool isReached() const
  {
    return translation_reached_ && rotation_reached_;
  }

  bool isTranslationReached() const
  {
    return translation_reached_;
  }

  bool isRotationReached() const
  {
    return rotation_reached_;
  }

  // ---------------- 状态查询 ----------------

  const Eigen::Vector3d& getPosition() const
  {
    return position_;
  }

  const Eigen::Matrix3d& getRotation() const
  {
    return rotation_;
  }

  const Eigen::Vector3d& getLinearVelocity() const
  {
    return linear_velocity_;
  }

  const Eigen::Vector3d& getLinearAcceleration() const
  {
    return linear_acceleration_;
  }

  /**
   * 角速度、角加速度均在基座/世界坐标系下表达。
   */
  const Eigen::Vector3d& getAngularVelocity() const
  {
    return angular_velocity_;
  }

  const Eigen::Vector3d& getAngularAcceleration() const
  {
    return angular_acceleration_;
  }

private:
  /**
   * @brief 更新平移部分
   */
  void updateTranslation(const Eigen::Vector3d& target_position)
  {
    const double dt = params_.period;

    // 当前命令位置到目标位置的误差
    const Eigen::Vector3d position_error =
      target_position - position_;

    const double distance = position_error.norm();

    // ========== 1. 终点吸附 ==========
    if (
      distance <= params_.position_tolerance &&
      linear_velocity_.norm() <= params_.linear_velocity_tolerance &&
      linear_acceleration_.norm() <= params_.linear_acceleration_tolerance)
    {
      position_ = target_position;
      linear_velocity_.setZero();
      linear_acceleration_.setZero();
      translation_reached_ = true;
      return;
    }

    translation_reached_ = false;

    // ========== 2. 一阶位置误差产生期望线速度 ==========
    //
    // v_des = (p_target - p_cmd) / tau
    //
    Eigen::Vector3d desired_velocity =
      position_error / params_.linear_time_constant;

    desired_velocity =
      limitNorm(desired_velocity, params_.max_linear_velocity);

    // ========== 3. 制动速度限制 ==========
    //
    // v_brake = sqrt(2 * a_max * remaining_distance)
    //
    // 越靠近目标，允许的最大速度越低。
    //
    const double braking_speed =
      std::sqrt(
        std::max(
          0.0,
          2.0 * params_.max_linear_acceleration * distance));

    desired_velocity =
      limitNorm(desired_velocity, braking_speed);

    // ========== 4. 计算期望线加速度 ==========
    Eigen::Vector3d desired_acceleration =
      (desired_velocity - linear_velocity_) / dt;

    desired_acceleration =
      limitNorm(
        desired_acceleration,
        params_.max_linear_acceleration);

    // ========== 5. 限制线 jerk ==========
    //
    // ||a_k - a_{k-1}|| <= jerk_max * dt
    //
    Eigen::Vector3d acceleration_change =
      desired_acceleration - linear_acceleration_;

    acceleration_change =
      limitNorm(
        acceleration_change,
        params_.max_linear_jerk * dt);

    linear_acceleration_ += acceleration_change;

    linear_acceleration_ =
      limitNorm(
        linear_acceleration_,
        params_.max_linear_acceleration);

    // ========== 6. 积分得到线速度 ==========
    linear_velocity_ += linear_acceleration_ * dt;

    linear_velocity_ =
      limitNorm(
        linear_velocity_,
        params_.max_linear_velocity);

    // ========== 7. 积分得到位置 ==========
    const Eigen::Vector3d position_step =
      linear_velocity_ * dt;

    const Eigen::Vector3d candidate_position =
      position_ + position_step;

    const Eigen::Vector3d remaining_error =
      target_position - candidate_position;

    // ========== 8. 过冲保护 ==========
    //
    // 原误差和更新后的剩余误差方向相反，说明已经越过目标平面。
    //
    if (
      position_error.dot(remaining_error) <= 0.0 &&
      position_step.dot(position_error) > 0.0)
    {
      position_ = target_position;
      linear_velocity_.setZero();
      linear_acceleration_.setZero();
      translation_reached_ = true;
      return;
    }

    position_ = candidate_position;

    // ========== 9. 低速终点吸附 ==========
    const double remaining_distance =
      remaining_error.norm();

    if (remaining_distance > 1e-12) {
      const Eigen::Vector3d direction =
        remaining_error / remaining_distance;

      // 朝向目标方向的速度分量
      const double closing_speed =
        std::max(0.0, linear_velocity_.dot(direction));

      const double stop_distance =
        closing_speed * closing_speed /
        (2.0 * params_.max_linear_acceleration);

      if (
        remaining_distance <= stop_distance &&
        linear_velocity_.norm() <= min_stop_linear_velocity_ &&
        linear_acceleration_.norm() <=
          params_.linear_acceleration_tolerance)
      {
        position_ = target_position;
        linear_velocity_.setZero();
        linear_acceleration_.setZero();
        translation_reached_ = true;
      }
    }
  }

  /**
   * @brief 更新旋转部分
   *
   * 本实现全部使用世界/基座坐标系角速度：
   *
   * R_error = R_target * R_current^T
   *
   * rotation_error = Log(R_error)
   *
   * R_next = Exp(delta_theta_world) * R_current
   */
  void updateRotation(const Eigen::Matrix3d& target_rotation)
  {
    const double dt = params_.period;

    // 当前姿态到目标姿态的相对旋转
    const Eigen::Matrix3d relative_rotation =
      target_rotation * rotation_.transpose();

    // 世界坐标系旋转误差向量
    const Eigen::Vector3d rotation_error =
      so3Log(relative_rotation);

    const double remaining_angle =
      rotation_error.norm();

    // ========== 1. 姿态终点吸附 ==========
    if (
      remaining_angle <= params_.orientation_tolerance &&
      angular_velocity_.norm() <=
        params_.angular_velocity_tolerance &&
      angular_acceleration_.norm() <=
        params_.angular_acceleration_tolerance)
    {
      rotation_ = target_rotation;
      angular_velocity_.setZero();
      angular_acceleration_.setZero();
      rotation_reached_ = true;
      return;
    }

    rotation_reached_ = false;

    // ========== 2. 姿态误差产生期望角速度 ==========
    //
    // omega_des = rotation_error / angular_tau
    //
    Eigen::Vector3d desired_angular_velocity =
      rotation_error / params_.angular_time_constant;

    desired_angular_velocity =
      limitNorm(
        desired_angular_velocity,
        params_.max_angular_velocity);

    // ========== 3. 角速度制动限制 ==========
    //
    // omega_brake = sqrt(2 * alpha_max * remaining_angle)
    //
    const double braking_angular_speed =
      std::sqrt(
        std::max(
          0.0,
          2.0 *
          params_.max_angular_acceleration *
          remaining_angle));

    desired_angular_velocity =
      limitNorm(
        desired_angular_velocity,
        braking_angular_speed);

    // ========== 4. 计算期望角加速度 ==========
    Eigen::Vector3d desired_angular_acceleration =
      (desired_angular_velocity - angular_velocity_) / dt;

    desired_angular_acceleration =
      limitNorm(
        desired_angular_acceleration,
        params_.max_angular_acceleration);

    // ========== 5. 限制角 jerk ==========
    Eigen::Vector3d angular_acceleration_change =
      desired_angular_acceleration - angular_acceleration_;

    angular_acceleration_change =
      limitNorm(
        angular_acceleration_change,
        params_.max_angular_jerk * dt);

    angular_acceleration_ += angular_acceleration_change;

    angular_acceleration_ =
      limitNorm(
        angular_acceleration_,
        params_.max_angular_acceleration);

    // ========== 6. 积分得到角速度 ==========
    angular_velocity_ += angular_acceleration_ * dt;

    angular_velocity_ =
      limitNorm(
        angular_velocity_,
        params_.max_angular_velocity);

    // ========== 7. 积分得到旋转增量 ==========
    const Eigen::Vector3d rotation_step =
      angular_velocity_ * dt;

    Eigen::Matrix3d candidate_rotation =
      so3Exp(rotation_step) * rotation_;

    // 消除长时间矩阵乘法带来的数值正交误差
    candidate_rotation =
      normalizeRotation(candidate_rotation);

    // 更新后的剩余旋转误差
    const Eigen::Vector3d remaining_rotation_error =
      so3Log(
        target_rotation *
        candidate_rotation.transpose());

    // ========== 8. 姿态过冲保护 ==========
    //
    // 当前误差和更新后的误差方向反向，表示越过目标姿态。
    //
    if (
      rotation_error.dot(remaining_rotation_error) <= 0.0 &&
      rotation_step.dot(rotation_error) > 0.0)
    {
      rotation_ = target_rotation;
      angular_velocity_.setZero();
      angular_acceleration_.setZero();
      rotation_reached_ = true;
      return;
    }

    rotation_ = candidate_rotation;

    // ========== 9. 姿态低速终点吸附 ==========
    const double remaining_rotation_angle =
      remaining_rotation_error.norm();

    if (remaining_rotation_angle > 1e-12) {
      const Eigen::Vector3d rotation_direction =
        remaining_rotation_error /
        remaining_rotation_angle;

      const double closing_angular_speed =
        std::max(
          0.0,
          angular_velocity_.dot(rotation_direction));

      const double angular_stop_distance =
        closing_angular_speed *
        closing_angular_speed /
        (2.0 * params_.max_angular_acceleration);

      if (
        remaining_rotation_angle <= angular_stop_distance &&
        angular_velocity_.norm() <=
          min_stop_angular_velocity_ &&
        angular_acceleration_.norm() <=
          params_.angular_acceleration_tolerance)
      {
        rotation_ = target_rotation;
        angular_velocity_.setZero();
        angular_acceleration_.setZero();
        rotation_reached_ = true;
      }
    }
  }

  /**
   * @brief SO(3) 指数映射
   *
   * 输入旋转向量：
   *   phi = axis * angle
   *
   * 输出旋转矩阵：
   *   R = Exp(phi^)
   */
  static Eigen::Matrix3d so3Exp(const Eigen::Vector3d& rotation_vector)
  {
    const double angle = rotation_vector.norm();

    if (angle < 1e-12) {
      // 小角度一阶近似对应的四元数
      Eigen::Quaterniond quaternion(
        1.0,
        0.5 * rotation_vector.x(),
        0.5 * rotation_vector.y(),
        0.5 * rotation_vector.z());

      quaternion.normalize();
      return quaternion.toRotationMatrix();
    }

    const Eigen::Vector3d axis =
      rotation_vector / angle;

    return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
  }

  /**
   * @brief SO(3) 对数映射
   *
   * 输入旋转矩阵 R
   * 输出旋转向量 axis * angle
   *
   * 通过四元数实现，自动选择 [-pi, pi] 范围内的最短旋转。
   */
  static Eigen::Vector3d so3Log(const Eigen::Matrix3d& rotation)
  {
    Eigen::Quaterniond quaternion(
      normalizeRotation(rotation));

    quaternion.normalize();

    // q 和 -q 表示同一个旋转。
    // 强制 w >= 0，以选择最短旋转路径。
    if (quaternion.w() < 0.0) {
      quaternion.coeffs() *= -1.0;
    }

    const Eigen::Vector3d vector_part =
      quaternion.vec();

    const double vector_norm =
      vector_part.norm();

    if (vector_norm < 1e-12) {
      return 2.0 * vector_part;
    }

    const double angle =
      2.0 * std::atan2(
        vector_norm,
        quaternion.w());

    return vector_part / vector_norm * angle;
  }

  /**
   * @brief 将矩阵重新归一化为合法旋转矩阵
   */
  static Eigen::Matrix3d normalizeRotation(
    const Eigen::Matrix3d& rotation)
  {
    Eigen::Quaterniond quaternion(rotation);

    if (
      !std::isfinite(quaternion.w()) ||
      !quaternion.vec().allFinite() ||
      quaternion.norm() < 1e-12)
    {
      return Eigen::Matrix3d::Identity();
    }

    quaternion.normalize();
    return quaternion.toRotationMatrix();
  }

  /**
   * @brief 限制三维向量模长
   */
  static Eigen::Vector3d limitNorm(
    const Eigen::Vector3d& vector,
    double maximum_norm)
  {
    if (!vector.allFinite()) {
      return Eigen::Vector3d::Zero();
    }

    if (
      !std::isfinite(maximum_norm) ||
      maximum_norm <= 0.0)
    {
      return Eigen::Vector3d::Zero();
    }

    const double norm = vector.norm();

    if (norm <= maximum_norm || norm < 1e-12) {
      return vector;
    }

    return vector * (maximum_norm / norm);
  }

  static bool isValidRotation(
    const Eigen::Matrix3d& rotation)
  {
    if (!rotation.allFinite()) {
      return false;
    }

    const Eigen::Matrix3d orthogonality_error =
      rotation.transpose() *
      rotation -
      Eigen::Matrix3d::Identity();

    const double determinant =
      rotation.determinant();

    return
      orthogonality_error.norm() < 1e-2 &&
      determinant > 0.0 &&
      std::abs(determinant - 1.0) < 1e-2;
  }

  static bool isValidPose(
    const Eigen::Isometry3d& pose)
  {
    return
      pose.translation().allFinite() &&
      isValidRotation(pose.rotation());
  }

  static double sanitizePositive(
    double value,
    double fallback)
  {
    return
      std::isfinite(value) && value > 0.0 ?
      value :
      fallback;
  }

  void sanitizeParameters()
  {
    params_.max_linear_velocity =
      sanitizePositive(
        params_.max_linear_velocity,
        0.10);

    params_.max_linear_acceleration =
      sanitizePositive(
        params_.max_linear_acceleration,
        0.50);

    params_.max_linear_jerk =
      sanitizePositive(
        params_.max_linear_jerk,
        5.0);

    params_.linear_time_constant =
      sanitizePositive(
        params_.linear_time_constant,
        0.10);

    params_.max_angular_velocity =
      sanitizePositive(
        params_.max_angular_velocity,
        0.80);

    params_.max_angular_acceleration =
      sanitizePositive(
        params_.max_angular_acceleration,
        3.0);

    params_.max_angular_jerk =
      sanitizePositive(
        params_.max_angular_jerk,
        30.0);

    params_.angular_time_constant =
      sanitizePositive(
        params_.angular_time_constant,
        0.10);

    params_.period =
      sanitizePositive(
        params_.period,
        0.008);

    params_.position_tolerance =
      sanitizePositive(
        params_.position_tolerance,
        1e-4);

    params_.orientation_tolerance =
      sanitizePositive(
        params_.orientation_tolerance,
        1e-3);

    params_.linear_velocity_tolerance =
      sanitizePositive(
        params_.linear_velocity_tolerance,
        1e-3);

    params_.angular_velocity_tolerance =
      sanitizePositive(
        params_.angular_velocity_tolerance,
        2e-3);

    params_.linear_acceleration_tolerance =
      sanitizePositive(
        params_.linear_acceleration_tolerance,
        1e-2);

    params_.angular_acceleration_tolerance =
      sanitizePositive(
        params_.angular_acceleration_tolerance,
        2e-2);
  }

private:
  Parameters params_;

  // ---------------- 规划器内部命令状态 ----------------

  Eigen::Vector3d position_{
    Eigen::Vector3d::Zero()};

  Eigen::Matrix3d rotation_{
    Eigen::Matrix3d::Identity()};

  Eigen::Vector3d linear_velocity_{
    Eigen::Vector3d::Zero()};

  Eigen::Vector3d linear_acceleration_{
    Eigen::Vector3d::Zero()};

  // 世界/基座坐标系角速度
  Eigen::Vector3d angular_velocity_{
    Eigen::Vector3d::Zero()};

  // 世界/基座坐标系角加速度
  Eigen::Vector3d angular_acceleration_{
    Eigen::Vector3d::Zero()};

  double min_stop_linear_velocity_{1e-4};
  double min_stop_angular_velocity_{1e-4};

  bool translation_reached_{false};
  bool rotation_reached_{false};
  bool initialized_{false};
};