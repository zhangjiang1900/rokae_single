#pragma once
#include <string>
#include <iostream>
#include <map>
#include <deque>
#include <vector>
#include <numeric>
#include <algorithm>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "kalman_filter.h"
#include "arm_lowfilter.h"
#include "robot_kinematic.h"
#include "rokae_kinematic_solver.hpp"
#include "vr_processing/vr_handler.h"
//#include "arm/include/rokae/robot.h"

class QWheelMotion
{
private:
    // 逆运动学求解缓存序列
    static const int CACHE_SIZE = 20;
    std::deque<std::vector<double>> left_arm_cache;
    std::deque<std::vector<double>> right_arm_cache;

    // 方差阈值（可根据需要调整）
    double variance_threshold = 0.1;
    Eigen::Matrix3d left_home_rotation_correction_ = Eigen::Matrix3d::Identity();
    //rokae::xMateErProRobot ikdof7_solver_roake;

    // 缓存管理函数
    void updateCache(std::deque<std::vector<double>> &cache, const double new_joints[7]);
    bool isSolutionValid(const std::deque<std::vector<double>> &cache, const double new_joints[7]);
    bool predictFromCache(const std::deque<std::vector<double>> &cache, double predicted[7]);
    void scale(double *pose, double factor = 1);

public:
    QWheelMotion();
    ~QWheelMotion();

    void resetCache(bool left_arm = true, bool right_arm = true);

    // 设置滤波类型（0-不使用，1-卡尔曼，2-均值滤波）
    void useFilter(int id);

    // 初始化滤波器（使用指定初始位姿）
    void init(const double pos[6]);

    // 设置位姿（根据当前滤波类型处理）
    void set(double pos[6]);

    // 获取位姿（根据当前滤波类型返回对应值）
    bool get(double pos[6]);

    Eigen::Matrix4d rotateMatrixToAlignZAxis(const Eigen::Matrix4d &inputMatrix);
    bool quatIK(ArmDelta &remote_cmd, double q_now[7], double q_end[7], double q_cache[7], bool arm_side);
    bool quatIK_rokae(ArmDelta &remote_cmd, double q_now[7], double q_end[7], double q_cache[7], bool arm_side);
    void updateLeftHomeRotationCorrection(const double q_actual[7], const double q_nominal[7]);
    Matrix4d getFwdKineT_rokae(const double q[7], bool arm_side);

    bool isJointDiff(double q_base[7], double q_input[7]);
    Matrix4d getDeltaVR(ArmDelta &remote_cmd, bool arm_side);


    typedef Eigen::Matrix<double, 7, 1> Vector7d;
    

};
