#ifndef ROBOT_KINEMATIC_H
#define ROBOT_KINEMATIC_H

#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <fstream>
#include <thread>
#include <math.h>
#include <numeric>
#include <vector>

#include <string>
#include <algorithm>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/Core>

using Eigen::Matrix4d;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using Eigen::VectorXd;
using std::vector;
using std::string;
using std::pair;

using namespace std;
using namespace Eigen;


// 数值逆解迭代选项
struct IKSolverOptions {
    int max_iterations = 50;
    double tolerance = 1e-4;
    double alpha = 0.1;
    double lambda = 0.01;
    bool adaptive_step = true;
};

typedef Matrix<double, 6, 1> Vector6d;

#define rad2deg(x) ((x) * 180.0 / M_PI)
#define deg2rad(x) ((x) * M_PI / 180.0)
#define JAKA_ROBOT_MAX_JOINT 7

typedef struct
{
	double jVal[JAKA_ROBOT_MAX_JOINT]; ///< 7关节位置值，单位：rad
} JointValue;

typedef struct
{
	double alpha[JAKA_ROBOT_MAX_JOINT];
	double a[JAKA_ROBOT_MAX_JOINT];
	double d[JAKA_ROBOT_MAX_JOINT];
	double joint_homeoff[JAKA_ROBOT_MAX_JOINT];
} DHParam;

enum RotationOrder
{
	XYZ, // 绕固定轴 X -> Y -> Z 旋转,jaka机器人
	ZYX	 // 绕固定轴 Z -> Y -> X 旋转
};

// DH参数
// 关节	alpha (°)	a (mm)	d (mm)	homeoff（deg）
static DHParam dh_k1 = {
	.alpha = {-90.000000, 90.000000, -90.000000, 90.000000, -90.000000, 90.000000, 0.000000},
	.a = {0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000},
	.d = {210.000000, 0.000000, 328.500000, 0.000000, 235.000000, 0.000000, 203.200000},
	.joint_homeoff = {0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000}};

static DHParam dh_rokae = {
    .alpha = {0.000000, -90.000000, 90.000000, -90.000000, 90.000000, -90.000000, -90.000000},
	.a = {0.000000, 0.000000, 0.000000, 10.000000, -10.000000, 0.000000, 0.000000},
	.d = {174.500000, 0.000000, 314.000000, 0.000000, 272.000000, 0.000000, 0.000000},
	.joint_homeoff = {0.000000, 0.000000, 0.000000, 0.000000, 0.000000, -90.000000, 9.000000}};

static const double joint_min[7] = {deg2rad(-178.0), deg2rad(-120.0), deg2rad(-178.0), deg2rad(-60.0), deg2rad(-178.0), deg2rad(-55.0), deg2rad(-55.0)};
static const double joint_max[7] = {deg2rad(178.0), deg2rad(120.0), deg2rad(178.0), deg2rad(145.0), deg2rad(178.0), deg2rad(55.0), deg2rad(55.0)};

Matrix4d getSDHTransform(double alpha, double a, double d, double theta);
Matrix4d getMDHTransform(double alpha, double a, double d, double theta);

Matrix4d getRotXTransform(double rrad);
Matrix4d getRotYTransform(double rrad);
Matrix4d getRotZTransform(double rrad);

Matrix4d getEuler2Matrix(double cPos[6], RotationOrder order);
void getMatrix2Euler(Matrix4d T, double cPos[6], RotationOrder order);
Matrix4d Quat2Matrix(const double cPos[7]);

bool isJointLimit(JointValue &jPos);

// arm_side(false: left arm, true: right arm)
Matrix4d getFwdKineT_k1(const double jPos[7], bool arm_side);
Matrix4d getFwdKineT_rokae(const double jPos[7], bool arm_side);
double getPsi(const double q[7], bool arm_side);
bool getInvKineQ_k1(Matrix4d T, double q_now[7], double q_end[7], bool arm_side);

extern Matrix4d tf_body_baseL, tf_body_baseR;
extern Matrix4d tf_baseL_flangeL, tf_baseR_flangeR;
extern Matrix4d tf_flangeL_gripperL, tf_flangeR_gripperR;
extern Matrix4d tf_body_gripperL, tf_body_gripperR;

// 传入vr坐标的矩阵
Matrix4d get_tf_base_flange(Matrix4d &tf_body_gripper, bool arm_side);

double adaptStepSize(int iteration, double error, double base_alpha);
MatrixXd getGeoJacobian(const double q[7]);
void enforceJointLimits(const double q[7], double q_limited[7]);
void getPoseError(const Matrix4d &T_desired, const Matrix4d &T_current, Vector3d &pos_error, Vector3d &rot_error);
bool arePosesClose(const Matrix4d &T_desired, const Matrix4d &T_current);
const IKSolverOptions options;
bool srsNumericalIK(const Matrix4d &T_desired, const double q_init[7], double q_solution[7], bool arm_side);
Matrix4d srsFK(const double q[7]);


typedef Eigen::Matrix<double, 7, 1> Vector7d;

struct WristSolutions {
    vector<Vector3d> sols;  // th5, th6, th7
    bool isSing = false;
    double psi = NAN;
    double th6_sing = NAN;
};

struct IKParams {
    // 必选参数
    double d1, d3, d5, d7;

    // 可选参数（默认值见构造函数）
    string phiMode = "plane";
    double posTol = 1e-4;
    double rotTol = 1e-6;
    bool verifyFK = false;
    double uniqueTol = 1e-8;
    double wristSingThresh = 0.02;
    double shoulderSingThresh = 0.02;
    double elbowSingThresh = 1e-3;

    // 构造函数（强制初始化必选参数）
    IKParams(double d1_, double d3_, double d5_, double d7_) 
        : d1(d1_), d3(d3_), d5(d5_), d7(d7_) {}
};

struct IKSolution {
    // 求解得到的全部解
    vector<Vector7d> q_all;
    // 求解是否成功（true=成功，false=失败）           
    bool ik_success;
    // 求解得到的7维关节角度（成功时有效）   
    Vector7d q_end;
    // 失败时的错误信息（成功时为空字符串）   
    std::string err_msg;

    // 构造函数（强制初始化）
    IKSolution() 
        : q_all()          // 显式调用vector的默认构造（空vector）
        , ik_success(false)// 默认初始化求解失败
        , q_end()          // 显式初始化7维向量为空
        , err_msg("")      // 默认错误信息为空字符串
    {}    
};


double compute_arm_angle_from_q(const Vector7d& q);
IKSolution ik7dof_analytic_continuous(const Matrix4d& T07, double phi, const Vector7d& q_prev);

Vector7d double_to_vector(const double arr[7]);
void vector_to_double(const Vector7d& vec, double arr[7]);
void scaleQuaternion(double *quat, double scale);

Vector7d apply_angle_offset(Vector7d origin_angle, Vector7d offset, int sign);
IKSolution ik7dof_slover(const Matrix4d &T07, const Vector7d &q_prev, bool arm_side);

static Vector7d offset_right = (Vector7d() << M_PI, 0.0, 0.0, 0.0, M_PI, 0.0, 0.0).finished();


#endif //ROBOT_KINEMATIC_H
