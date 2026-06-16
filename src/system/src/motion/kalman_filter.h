#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Eigen/Dense>
#include <chrono>

#define STATE_DIM 6  // 状态维度: x,y,z,rx,ry,rz
#define MEAS_DIM 6   // 测量维度(与状态维度一致)

class KalmanFilter {
public:
    KalmanFilter();  // 构造函数
    void init(const Eigen::Matrix4d& initial_pose);  // 初始化滤波器
    void set(const Eigen::Matrix4d& measurement);    // 输入测量值并更新
    Eigen::Matrix4d get();  // 获取滤波结果

private:
    // 状态与协方差矩阵
    Eigen::VectorXd x_;  // 状态向量
    Eigen::MatrixXd P_;  // 状态协方差矩阵
    Eigen::MatrixXd F_;  // 状态转移矩阵
    Eigen::MatrixXd H_;  // 测量矩阵
    Eigen::MatrixXd Q_;  // 过程噪声协方差
    Eigen::MatrixXd R_;  // 测量噪声协方差
    Eigen::MatrixXd I_;  // 单位矩阵
    
    bool is_initialized_;  // 初始化标志
    std::chrono::high_resolution_clock::time_point last_time_;  // 上次更新时间
    
    // 核心转换与计算函数
    Eigen::VectorXd poseToState(const Eigen::Matrix4d& pose);  // 位姿转状态向量
    Eigen::Matrix4d stateToPose(const Eigen::VectorXd& state);  // 状态向量转位姿
    Eigen::Vector3d rotationMatrixToVector(const Eigen::Matrix3d& R);  // 旋转矩阵转向量
    Eigen::Matrix3d rotationVectorToMatrix(const Eigen::Vector3d& r);  // 旋转向量转矩阵
    void predict();  // 预测步骤
};

#endif // KALMAN_FILTER_H
