#include "kalman_filter.h"

KalmanFilter::KalmanFilter() 
    : x_(STATE_DIM), P_(STATE_DIM, STATE_DIM), F_(STATE_DIM, STATE_DIM),
      H_(MEAS_DIM, STATE_DIM), Q_(STATE_DIM, STATE_DIM), R_(MEAS_DIM, MEAS_DIM),
      I_(STATE_DIM, STATE_DIM), is_initialized_(false) {
    I_.setIdentity();  // 单位矩阵初始化
    F_.setIdentity();  // 状态转移矩阵初始化
    H_.setIdentity();  // 测量矩阵初始化
    Q_.setIdentity(); Q_ *= 0.01;  // 过程噪声协方差
    R_.setIdentity(); R_ *= 0.1;   // 测量噪声协方差
    P_.setIdentity(); P_ *= 1.0;   // 状态协方差初始化
}

void KalmanFilter::init(const Eigen::Matrix4d& initial_pose) {
    x_ = poseToState(initial_pose);  // 设置初始状态
    last_time_ = std::chrono::high_resolution_clock::now();  // 记录初始时间
    is_initialized_ = true;  // 标记初始化完成
}

void KalmanFilter::set(const Eigen::Matrix4d& measurement) {
    if (!is_initialized_) { init(measurement); return; }  // 未初始化则先初始化
    predict();  // 执行预测步骤
    
    // 测量更新（整合原set函数中调用的计算逻辑）
    Eigen::VectorXd z = poseToState(measurement);  // 测量值转状态向量
    Eigen::VectorXd y = z - H_ * x_;  // 计算残差
    Eigen::MatrixXd Ht = H_.transpose();  // 测量矩阵转置
    Eigen::MatrixXd S = H_ * P_ * Ht + R_;  // 残差协方差
    Eigen::MatrixXd K = P_ * Ht * S.inverse();  // 卡尔曼增益
    x_ += K * y;  // 更新状态估计
    P_ = (I_ - K * H_) * P_;  // 更新状态协方差
}

Eigen::Matrix4d KalmanFilter::get() {
    return is_initialized_ ? stateToPose(x_) : Eigen::Matrix4d::Identity();
}

// 预测步骤（整合原updateStateTransitionMatrix函数逻辑）
void KalmanFilter::predict() {
    if (!is_initialized_) return;  // 未初始化不执行预测
    
    // 计算时间间隔
    auto current_time = std::chrono::high_resolution_clock::now();
    double dt = std::chrono::duration<double>(current_time - last_time_).count();
    last_time_ = current_time;
    
    // 状态转移矩阵更新（原updateStateTransitionMatrix函数内容）
    F_.setIdentity();
    F_(0, 3) = dt;  // x受rx影响(匀速模型)
    F_(1, 4) = dt;  // y受ry影响
    F_(2, 5) = dt;  // z受rz影响
    Q_.setIdentity(); Q_ *= 0.01 * dt;  // 过程噪声随时间调整
    
    // 执行预测
    x_ = F_ * x_;
    P_ = F_ * P_ * F_.transpose() + Q_;
}

// 位姿转状态向量
Eigen::VectorXd KalmanFilter::poseToState(const Eigen::Matrix4d& pose) {
    Eigen::VectorXd state(STATE_DIM);
    state[0] = pose(0, 3);  // x平移
    state[1] = pose(1, 3);  // y平移
    state[2] = pose(2, 3);  // z平移
    Eigen::Vector3d r = rotationMatrixToVector(pose.block<3,3>(0,0));
    state[3] = r[0]; state[4] = r[1]; state[5] = r[2];
    return state;
}

// 状态向量转位姿
Eigen::Matrix4d KalmanFilter::stateToPose(const Eigen::VectorXd& state) {
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pose(0, 3) = state[0];  // x平移
    pose(1, 3) = state[1];  // y平移
    pose(2, 3) = state[2];  // z平移
    pose.block<3,3>(0,0) = rotationVectorToMatrix(Eigen::Vector3d(state[3], state[4], state[5]));
    return pose;
}

// 旋转矩阵转旋转向量(罗德里格斯公式)
Eigen::Vector3d KalmanFilter::rotationMatrixToVector(const Eigen::Matrix3d& R) {
    double theta = acos((R.trace() - 1) / 2.0);
    if (theta < 1e-6) return Eigen::Vector3d(R(2,1)-R(1,2), R(0,2)-R(2,0), R(1,0)-R(0,1)) / 2.0;
    double factor = theta / (2.0 * sin(theta));
    return Eigen::Vector3d(factor*(R(2,1)-R(1,2)), factor*(R(0,2)-R(2,0)), factor*(R(1,0)-R(0,1)));
}

// 旋转向量转旋转矩阵(罗德里格斯公式)
Eigen::Matrix3d KalmanFilter::rotationVectorToMatrix(const Eigen::Vector3d& r) {
    double theta = r.norm();
    if (theta < 1e-6) {
        Eigen::Matrix3d r_skew;
        r_skew << 0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0;
        return Eigen::Matrix3d::Identity() + r_skew;
    }
    Eigen::Vector3d r_norm = r / theta;
    Eigen::Matrix3d r_skew;
    r_skew << 0, -r_norm[2], r_norm[1], r_norm[2], 0, -r_norm[0], -r_norm[1], r_norm[0], 0;
    return Eigen::Matrix3d::Identity() + sin(theta)*r_skew + (1-cos(theta))*r_skew*r_skew;
}
