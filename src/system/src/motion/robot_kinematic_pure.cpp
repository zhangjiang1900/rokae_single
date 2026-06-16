
#include "robot_kinematic_pure.h"
using namespace std;
using namespace Eigen;


namespace {

// Pure Rokae kinematics settings.
// Units: DH a/d are in mm; joint q is in rad; alpha/homeoff are in deg in dh_rokae.
constexpr int kRokaeDof = 7;
constexpr double kIkPositionTolMm = 1e-4;      // 0.0001 mm
constexpr double kIkRotationTolRad = 1e-8;     // strict orientation residual
constexpr double kJacobianDiffStepRad = 1e-6;  // central difference step
constexpr double kRotWeightMm = 100.0;         // convert rotation residual to mm-like scale
constexpr double kMaxIkStepRad = 0.20;
constexpr int kMaxIkIterations = 300;
constexpr int kRestartCount = 4;

inline double clampScalar(double x, double lo, double hi)
{
	return std::max(lo, std::min(hi, x));
}

inline bool isFiniteMatrix4d(const Matrix4d &T)
{
	for (int r = 0; r < 4; ++r)
	{
		for (int c = 0; c < 4; ++c)
		{
			if (!std::isfinite(T(r, c))) return false;
		}
	}
	return true;
}

inline Matrix3d projectToSO3(const Matrix3d &R)
{
	Eigen::JacobiSVD<Matrix3d> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
	Matrix3d U = svd.matrixU();
	Matrix3d V = svd.matrixV();
	Matrix3d Rp = U * V.transpose();
	if (Rp.determinant() < 0.0)
	{
		U.col(2) *= -1.0;
		Rp = U * V.transpose();
	}
	return Rp;
}

inline Vector3d so3Log(const Matrix3d &R_in)
{
	Matrix3d R = projectToSO3(R_in);
	double cos_theta = clampScalar((R.trace() - 1.0) * 0.5, -1.0, 1.0);
	double theta = std::acos(cos_theta);

	Vector3d vee;
	vee << R(2, 1) - R(1, 2),
		R(0, 2) - R(2, 0),
		R(1, 0) - R(0, 1);

	if (theta < 1e-12)
	{
		return 0.5 * vee;
	}

	if (M_PI - theta < 1e-6)
	{
		Vector3d axis;
		int idx = 0;
		if (R(1, 1) > R(idx, idx)) idx = 1;
		if (R(2, 2) > R(idx, idx)) idx = 2;
		double val = std::sqrt(std::max(0.0, (R(idx, idx) + 1.0) * 0.5));
		if (val < 1e-12) return Vector3d::Zero();
		axis.setZero();
		axis(idx) = val;
		int j = (idx + 1) % 3;
		int k = (idx + 2) % 3;
		axis(j) = (R(j, idx) + R(idx, j)) / (4.0 * val);
		axis(k) = (R(k, idx) + R(idx, k)) / (4.0 * val);
		axis.normalize();
		return theta * axis;
	}

	return (theta / (2.0 * std::sin(theta))) * vee;
}

inline Matrix4d getRokaePureMDHTransform(const double q[7])
{
	Matrix4d T = Matrix4d::Identity();
	for (int i = 0; i < kRokaeDof; ++i)
	{
		const double alpha = deg2rad(dh_rokae.alpha[i]);
		const double a = dh_rokae.a[i];
		const double d = dh_rokae.d[i];
		const double theta = q[i] + deg2rad(dh_rokae.joint_homeoff[i]);
		T = T * getMDHTransform(alpha, a, d, theta);
	}
	return T;
}

inline Vector7d arrayToVector7dLocal(const double q[7])
{
	Vector7d v;
	for (int i = 0; i < kRokaeDof; ++i) v(i) = q[i];
	return v;
}

inline void unwrapArrayNearSeed(const double seed[7], double q[7])
{
	for (int i = 0; i < kRokaeDof; ++i)
	{
		double diff = q[i] - seed[i];
		while (diff > M_PI)
		{
			q[i] -= 2.0 * M_PI;
			diff -= 2.0 * M_PI;
		}
		while (diff < -M_PI)
		{
			q[i] += 2.0 * M_PI;
			diff += 2.0 * M_PI;
		}
	}
}

inline double poseCost(const Matrix4d &T_desired, const Matrix4d &T_current,
                       double *pos_norm = nullptr, double *rot_norm = nullptr)
{
	Vector3d pos_error, rot_error;
	getPoseError(T_desired, T_current, pos_error, rot_error);
	const double pn = pos_error.norm();
	const double rn = rot_error.norm();
	if (pos_norm) *pos_norm = pn;
	if (rot_norm) *rot_norm = rn;
	return pn * pn + (kRotWeightMm * rn) * (kRotWeightMm * rn);
}

inline void makeRestartSeed(int restart_idx, const double q_init[7], double q_seed[7])
{
	for (int i = 0; i < kRokaeDof; ++i) q_seed[i] = q_init[i];
	static const double offsets[kRestartCount][7] = {
		{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
		{0.0, 0.10, 0.0, -0.10, 0.0, 0.05, 0.0},
		{0.0, -0.10, 0.0, 0.10, 0.0, -0.05, 0.0},
		{0.05, 0.0, -0.05, 0.0, 0.05, 0.0, -0.05}
	};
	for (int i = 0; i < kRokaeDof; ++i) q_seed[i] += offsets[restart_idx][i];
}

} // namespace

Matrix4d getSDHTransform(double alpha, double a, double d, double theta)
{
	Matrix4d T;
	T << cos(theta), -sin(theta) * cos(alpha), sin(theta) * sin(alpha), a * cos(theta),
		sin(theta), cos(theta) * cos(alpha), -cos(theta) * sin(alpha), a * sin(theta),
		0, sin(alpha), cos(alpha), d,
		0, 0, 0, 1;
	return T;
}

Matrix4d getMDHTransform(double alpha, double a, double d, double theta)
{
	Matrix4d T;
	T << cos(theta), -sin(theta), 0, a,
		sin(theta) * cos(alpha), cos(theta) * cos(alpha), -sin(alpha), -sin(alpha) * d,
		sin(theta) * sin(alpha), cos(theta) * sin(alpha), cos(alpha), cos(alpha) * d,
		0, 0, 0, 1;
	return T;
}

Matrix4d getRotXTransform(double rrad)
{
	Matrix4d T;
	T << 1, 0, 0, 0,
		0, cos(rrad), -sin(rrad), 0,
		0, sin(rrad), cos(rrad), 0,
		0, 0, 0, 1;
	return T;
}

Matrix4d getRotYTransform(double rrad)
{
	Matrix4d T;
	T << cos(rrad), 0, sin(rrad), 0,
		0, 1, 0, 0,
		-sin(rrad), 0, cos(rrad), 0,
		0, 0, 0, 1;
	return T;
}

Matrix4d getRotZTransform(double rrad)
{
	Matrix4d T;
	T << cos(rrad), -sin(rrad), 0, 0,
		sin(rrad), cos(rrad), 0, 0,
		0, 0, 1, 0,
		0, 0, 0, 1;
	return T;
}

Matrix4d getEuler2Matrix(double cPos[6], RotationOrder order)
{
	if (order == XYZ)
	{
		Eigen::Quaterniond q = Eigen::AngleAxisd(cPos[5], Eigen::Vector3d::UnitZ()) *
							   Eigen::AngleAxisd(cPos[4], Eigen::Vector3d::UnitY()) *
							   Eigen::AngleAxisd(cPos[3], Eigen::Vector3d::UnitX());
		Eigen::Vector3d trans(cPos[0], cPos[1], cPos[2]);
		Eigen::Affine3d T_affine = Eigen::Translation3d(trans) * q;
		return T_affine.matrix();
	}
	else if (order == ZYX)
	{
		Eigen::Quaterniond q = Eigen::AngleAxisd(cPos[5], Eigen::Vector3d::UnitX()) *
							   Eigen::AngleAxisd(cPos[4], Eigen::Vector3d::UnitY()) *
							   Eigen::AngleAxisd(cPos[3], Eigen::Vector3d::UnitZ());
		Eigen::Vector3d trans(cPos[0], cPos[1], cPos[2]);
		Eigen::Affine3d T_affine = Eigen::Translation3d(trans) * q;
		return T_affine.matrix();
	}
	return Matrix4d::Identity();
}

Matrix4d Quat2Matrix(const double cPos[7])
{
	Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
	Eigen::Quaterniond quat(cPos[3], cPos[4], cPos[5], cPos[6]);
	quat.normalize(); // 确保四元数是归一化的
	matrix.block<3, 3>(0, 0) = quat.toRotationMatrix();
	Eigen::Vector3d position(cPos[0], cPos[1], cPos[2]);
	matrix.block<3, 1>(0, 3) = position;
	return matrix;
}

void getMatrix2Euler(Matrix4d T, double cPos[6], RotationOrder order)
{
	cPos[0] = T(0, 3);
	cPos[1] = T(1, 3);
	cPos[2] = T(2, 3);

	Eigen::Matrix3d R = T.block<3, 3>(0, 0);
	if (order == XYZ)
	{
		cPos[3] = atan2(R(2, 1), R(2, 2)); // roll (X) 根据 (R(2, 1), R(2, 2)) 这个点，计算它相对于原点的角度（弧度）
		// cPos[4] = asin(-R(2,0));                  // pitch (Y)
		cPos[4] = atan2(-R(2, 0), sqrt(R(2, 1) * R(2, 1) + R(2, 2) * R(2, 2)));
		cPos[5] = atan2(R(1, 0), R(0, 0)); // yaw (Z)
		if (fabs(cPos[4]) > M_PI / 2 - 1e-3)
		{
			cPos[5] = 0.0;
		}
	}
	else if (order == ZYX)
	{
		cPos[3] = atan2(R(1, 0), R(0, 0)); // yaw (Z)
		cPos[4] = asin(-R(2, 0));		   // pitch (Y)
		cPos[5] = atan2(R(2, 1), R(2, 2)); // roll (X)
		if (fabs(cPos[4]) > M_PI / 2 - 1e-3)
		{
			cPos[3] = 0.0;
		}
	}
}

double optimized_asin(double sinTheta)
{
	// 将输入限制在 [-1, 1]
	double clamped = std::max(-1.0, std::min(1.0, sinTheta));
	// 返回受限后的 asin 结果
	return std::asin(clamped);
}

double optimized_acos(double cosTheta)
{
	// 将输入限制在 [-1, 1]
	double clamped = std::max(-1.0, std::min(1.0, cosTheta));
	// 返回受限后的 acos 结果
	return std::acos(clamped);
}

double unwrap_atan(double q_cal, double q_now)
{
	double deltaTheta = q_cal - q_now;

	while (deltaTheta > M_PI)
	{
		deltaTheta -= 2 * M_PI;
	}
	while (deltaTheta < -M_PI)
	{
		deltaTheta += 2 * M_PI;
	}
	q_cal = q_now + deltaTheta;
	return q_cal;
}

Matrix4d getFwdKineT_rokae(const double jPos[7], bool arm_side)
{
	// Pure Rokae forward kinematics.
	// No left/right arm joint offset, no J7 special X-axis rewrite, no T7F flange compensation.
	// The only constants used are dh_rokae.alpha/a/d/joint_homeoff.
	(void)arm_side;
	return getRokaePureMDHTransform(jPos);
}

double getPsi(const double q[7], bool arm_side)
{
	// 参数定义
	double dBS = dh_k1.d[0];
	double dSE = dh_k1.d[2];
	double dEW = dh_k1.d[4];

	// 提取前5个关节角度
	double q1 = q[0], q2 = q[1], q3 = q[2], q4 = q[3], q5 = q[4];
	if (arm_side)
	{
		q1 = q1 + deg2rad(180);
		q5 = q5 + deg2rad(180);
	}

	// 定义齐次变换矩阵 T01 ~ T45
	Matrix4d T01, T12, T23, T34, T45;

	// T01
	T01 << cos(q1), 0, -sin(q1), 0,
		sin(q1), 0, cos(q1), 0,
		0, -1, 0, dBS,
		0, 0, 0, 1;

	// T12
	T12 << cos(q2), 0, sin(q2), 0,
		sin(q2), 0, -cos(q2), 0,
		0, 1, 0, 0,
		0, 0, 0, 1;

	// T23
	T23 << cos(q3), 0, -sin(q3), 0,
		sin(q3), 0, cos(q3), 0,
		0, -1, 0, dSE,
		0, 0, 0, 1;

	// T34
	T34 << cos(q4), 0, sin(q4), 0,
		sin(q4), 0, -cos(q4), 0,
		0, 1, 0, 0,
		0, 0, 0, 1;

	// T45
	T45 << cos(q5), 0, -sin(q5), 0,
		sin(q5), 0, cos(q5), 0,
		0, -1, 0, dEW,
		0, 0, 0, 1;

	// 合成变换矩阵
	Matrix4d T03 = T01 * T12 * T23;
	Matrix4d T05 = T03 * T34 * T45;

	// 获取各点位置
	Vector3d pS = Vector3d::Zero();
	pS(2) = dBS;

	Vector3d pE = T03.block<3, 1>(0, 3);
	Vector3d pW = T05.block<3, 1>(0, 3);

	Vector3d pSW = pW - pS;
	Vector3d pSE = pE - pS;

	double dSW = pSW.norm();

	// theta_ESW：余弦定理
	double cos_theta_ESW = (dSE * dSE + dSW * dSW - dEW * dEW) / (2 * dSE * dSW);
	double theta_ESW = optimized_acos(cos_theta_ESW);

	// uSW 单位化
	Vector3d uSW = pSW / dSW;

	// z0
	Vector3d z0 = Vector3d::UnitZ();

	// k 向量
	Vector3d cross_uSW_z0 = uSW.cross(z0);
	Vector3d k = cross_uSW_z0 / cross_uSW_z0.norm();

	// K 矩阵（叉乘矩阵）
	Matrix3d K;
	K << 0, -k(2), k(1),
		k(2), 0, -k(0),
		-k(1), k(0), 0;

	// 单位矩阵
	Matrix3d I = Matrix3d::Identity();

	// 罗德里格斯公式
	Matrix3d R_k_theta_ESW = I + sin(theta_ESW) * K + (1 - cos(theta_ESW)) * K * K;

	// y3
	Vector3d y3 = -R_k_theta_ESW * uSW;

	// 肘部最高点位置
	Vector3d pE_top = pS - y3 * dSE;

	// 垂足 foot
	double dot_pSE_pSW = pSE.dot(pSW);
	Vector3d foot = (dot_pSE_pSW / dSW) * uSW + pS;

	// pFE_top 和 pFE
	Vector3d pFE_top = pE_top - foot;
	Vector3d pFE = pE - foot;

	// psi 角度
	double dot_val = pFE_top.dot(pFE);
	double norm_top = pFE_top.norm();
	double norm_fe = pFE.norm();

	double cos_psi = dot_val / (norm_top * norm_fe);
	double psi = optimized_acos(cos_psi);

	// 符号判断
	double sign_val = uSW.dot(pFE_top.cross(pFE));
	double res = (sign_val >= 0 ? 1 : -1) * psi;

	return res;
}

bool isJointLimit(JointValue &jPos)
{
	for (int i = 0; i < 7; ++i)
	{
		if ((jPos.jVal[i] < joint_min[i]) || (jPos.jVal[i] > joint_max[i]))
		{
			return true;
		}
	}
	return false;
}

// unit: mm, rad
bool getInvKineQ_k1(Matrix4d T, double q_now[7], double q_end[7], bool arm_side)
{
	double nx, ox, ax, px, ny, oy, ay, py, nz, oz, az, pz, dSW, theta_ESW_1, theta_ESW_2, theta_SEW_1, theta_SEW_2, q4_1, q4_2, variationAngle, curVariationAngleCur;
	double q2_1_1, q2_1_2, q2_2_1, q2_2_2, q1_1_1, q1_2_1, q3_1_1, q3_2_1, q1_1_2, q1_2_2, q3_1_2, q3_2_2, q6_1_1, q6_1_2, q6_2_1, q6_2_2, q5_1_1, q5_2_1, q7_1_1, q7_2_1, q5_1_2, q5_2_2, q7_1_2, q7_2_2;
	Matrix3d R07, I, K, R_k_theta_ESW_1, R_k_theta_ESW_2, R03_psi0_1, R03_psi0_2, uSW_cha, R34_1, R34_2, As_1, As_2, Bs_1, Bs_2, Cs_1, Cs_2, Aw_1, Aw_2, Bw_1, Bw_2, Cw_1, Cw_2;
	Matrix<double, 3, 1> pW, pSW, uSW, z0, k, x3_1, x3_2, y3_1, y3_2, z3_1, z3_2;
	Matrix<double, 8, 7> q_all;
	std::vector<Eigen::Matrix<double, 1, 7>> valid_q_all;
	Eigen::Matrix<double, 1, 7> res;

	double d_BS = dh_k1.d[0];
	double d_SE = dh_k1.d[2];
	double d_EW = dh_k1.d[4];
	double d_WT = dh_k1.d[6];

	Matrix<double, 1, 7> qPrev;
	// 由当前位姿计算臂角
	double psi = getPsi(q_now, arm_side);

	for (int i = 0; i < 7; ++i)
	{
		qPrev(i) = q_now[i];
	}

	nx = T(0, 0);
	ox = T(0, 1);
	ax = T(0, 2);
	px = T(0, 3);
	ny = T(1, 0);
	oy = T(1, 1);
	ay = T(1, 2);
	py = T(1, 3);
	nz = T(2, 0);
	oz = T(2, 1);
	az = T(2, 2);
	pz = T(2, 3);

	R07 << nx, ox, ax,
		ny, oy, ay,
		nz, oz, az;

	pW << -d_WT * ax + px, -d_WT * ay + py, -d_WT * az + pz;

	// 腕部参考点在 XY 平面上的投影是否接近坐标原点（即奇异区域）
	if ((abs(pW(0)) < 0.05) && (abs(pW(1)) < 0.05))
	{
		for (int i = 0; i < 7; i++)
		{
			q_end[i] = q_now[i];
		}
		cout << "奇异区域" << endl;
		return false;
	}

	pSW << -d_WT * ax + px, -d_WT * ay + py, -d_WT * az + pz - d_BS;
	dSW = pSW.norm();

	// 肩到腕的距离超过了肩到肘和肘到腕的长度之和,无法形成三角形
	if (dSW >= (d_SE + d_EW))
	{
		cout << "dSW >= (d_SE + d_EW" << endl;
		for (int i = 0; i < 7; i++)
		{
			q_end[i] = q_now[i];
		}
		return false;
	}

	theta_ESW_1 = optimized_acos((d_SE * d_SE + dSW * dSW - d_EW * d_EW) / (2 * d_SE * dSW));
	theta_ESW_2 = -optimized_acos((d_SE * d_SE + dSW * dSW - d_EW * d_EW) / (2 * d_SE * dSW));

	theta_SEW_1 = optimized_acos((d_SE * d_SE + d_EW * d_EW - dSW * dSW) / (2 * d_SE * d_EW));
	theta_SEW_2 = -optimized_acos((d_SE * d_SE + d_EW * d_EW - dSW * dSW) / (2 * d_SE * d_EW));

	q4_1 = M_PI - theta_SEW_1;
	q4_2 = -M_PI - theta_SEW_2;

	uSW = pSW / dSW;
	z0 << 0, 0, 1;
	k = uSW.cross(z0) / (uSW.cross(z0).norm());

	I << 1, 0, 0,
		0, 1, 0,
		0, 0, 1;

	K << 0, -k(2), k(1),
		k(2), 0, -k(0),
		-k(1), k(0), 0;

	R_k_theta_ESW_1 = I + sin(theta_ESW_1) * K + (1 - cos(theta_ESW_1)) * K * K;
	R_k_theta_ESW_2 = I + sin(theta_ESW_2) * K + (1 - cos(theta_ESW_2)) * K * K;

	y3_1 = -R_k_theta_ESW_1 * uSW;
	x3_1 = (pSW + y3_1 * d_SE + cos(q4_1) * y3_1 * d_EW) / (sin(q4_1) * d_EW);
	z3_1 = x3_1.cross(y3_1);

	y3_2 = -R_k_theta_ESW_2 * uSW;
	x3_2 = (pSW + y3_2 * d_SE + cos(q4_2) * y3_2 * d_EW) / (sin(-q4_2) * d_EW);
	z3_2 = x3_2.cross(y3_2);

	R03_psi0_1 << x3_1, y3_1, z3_1;
	R03_psi0_2 << x3_2, y3_2, z3_2;

	uSW_cha << 0, -uSW(2), uSW(1),
		uSW(2), 0, -uSW(0),
		-uSW(1), uSW(0), 0;

	R34_1 << cos(q4_1), 0, sin(q4_1),
		sin(q4_1), 0, -cos(q4_1),
		0, 1, 0;

	R34_2 << cos(q4_2), 0, sin(-q4_2),
		sin(-q4_2), 0, -cos(q4_2),
		0, 1, 0;

	As_1 = uSW_cha * R03_psi0_1;
	Bs_1 = -uSW_cha * uSW_cha * R03_psi0_1;
	Cs_1 = (I + uSW_cha * uSW_cha) * R03_psi0_1;

	As_2 = -(uSW_cha * R03_psi0_2);
	Bs_2 = -(-uSW_cha * uSW_cha * R03_psi0_2);
	Cs_2 = (I + uSW_cha * uSW_cha) * R03_psi0_2;

	Aw_1 = R34_1.transpose() * As_1.transpose() * R07;
	Bw_1 = R34_1.transpose() * Bs_1.transpose() * R07;
	Cw_1 = R34_1.transpose() * Cs_1.transpose() * R07;

	Aw_2 = R34_2.transpose() * As_2.transpose() * R07;
	Bw_2 = R34_2.transpose() * Bs_2.transpose() * R07;
	Cw_2 = R34_2.transpose() * Cs_2.transpose() * R07;

	q2_1_1 = optimized_acos(-As_1(2, 1) * sin(psi) - Bs_1(2, 1) * cos(psi) - Cs_1(2, 1));
	q2_1_2 = -optimized_acos(-As_1(2, 1) * sin(psi) - Bs_1(2, 1) * cos(psi) - Cs_1(2, 1));
	q2_2_1 = optimized_acos(-As_2(2, 1) * sin(psi) - Bs_2(2, 1) * cos(psi) - Cs_2(2, 1));
	q2_2_2 = -optimized_acos(-As_2(2, 1) * sin(psi) - Bs_2(2, 1) * cos(psi) - Cs_2(2, 1));

	q1_1_1 = atan2(As_1(1, 1) * sin(psi) + Bs_1(1, 1) * cos(psi) + Cs_1(1, 1), As_1(0, 1) * sin(psi) + Bs_1(0, 1) * cos(psi) + Cs_1(0, 1));
	q1_2_1 = atan2(As_2(1, 1) * sin(psi) + Bs_2(1, 1) * cos(psi) + Cs_2(1, 1), As_2(0, 1) * sin(psi) + Bs_2(0, 1) * cos(psi) + Cs_2(0, 1));

	q3_1_1 = atan2(-As_1(2, 2) * sin(psi) - Bs_1(2, 2) * cos(psi) - Cs_1(2, 2), As_1(2, 0) * sin(psi) + Bs_1(2, 0) * cos(psi) + Cs_1(2, 0));
	q3_2_1 = atan2(-As_2(2, 2) * sin(psi) - Bs_2(2, 2) * cos(psi) - Cs_2(2, 2), As_2(2, 0) * sin(psi) + Bs_2(2, 0) * cos(psi) + Cs_2(2, 0));

	q1_1_2 = atan2(-As_1(1, 1) * sin(psi) - Bs_1(1, 1) * cos(psi) - Cs_1(1, 1), -As_1(0, 1) * sin(psi) - Bs_1(0, 1) * cos(psi) - Cs_1(0, 1));
	q1_2_2 = atan2(-As_2(1, 1) * sin(psi) - Bs_2(1, 1) * cos(psi) - Cs_2(1, 1), -As_2(0, 1) * sin(psi) - Bs_2(0, 1) * cos(psi) - Cs_2(0, 1));

	q3_1_2 = atan2(As_1(2, 2) * sin(psi) + Bs_1(2, 2) * cos(psi) + Cs_1(2, 2), -As_1(2, 0) * sin(psi) - Bs_1(2, 0) * cos(psi) - Cs_1(2, 0));
	q3_2_2 = atan2(As_2(2, 2) * sin(psi) + Bs_2(2, 2) * cos(psi) + Cs_2(2, 2), -As_2(2, 0) * sin(psi) - Bs_2(2, 0) * cos(psi) - Cs_2(2, 0));

	q6_1_1 = optimized_acos(Aw_1(2, 2) * sin(psi) + Bw_1(2, 2) * cos(psi) + Cw_1(2, 2));
	q6_1_2 = -optimized_acos(Aw_1(2, 2) * sin(psi) + Bw_1(2, 2) * cos(psi) + Cw_1(2, 2));
	q6_2_1 = optimized_acos(Aw_2(2, 2) * sin(psi) + Bw_2(2, 2) * cos(psi) + Cw_2(2, 2));
	q6_2_2 = -optimized_acos(Aw_2(2, 2) * sin(psi) + Bw_2(2, 2) * cos(psi) + Cw_2(2, 2));

	q5_1_1 = atan2(-Aw_1(1, 2) * sin(psi) - Bw_1(1, 2) * cos(psi) - Cw_1(1, 2), -Aw_1(0, 2) * sin(psi) - Bw_1(0, 2) * cos(psi) - Cw_1(0, 2));
	q5_2_1 = atan2(-Aw_2(1, 2) * sin(psi) - Bw_2(1, 2) * cos(psi) - Cw_2(1, 2), -Aw_2(0, 2) * sin(psi) - Bw_2(0, 2) * cos(psi) - Cw_2(0, 2));

	q7_1_1 = atan2(-Aw_1(2, 1) * sin(psi) - Bw_1(2, 1) * cos(psi) - Cw_1(2, 1), Aw_1(2, 0) * sin(psi) + Bw_1(2, 0) * cos(psi) + Cw_1(2, 0));
	q7_2_1 = atan2(-Aw_2(2, 1) * sin(psi) - Bw_2(2, 1) * cos(psi) - Cw_2(2, 1), Aw_2(2, 0) * sin(psi) + Bw_2(2, 0) * cos(psi) + Cw_2(2, 0));

	q5_1_2 = atan2(Aw_1(1, 2) * sin(psi) + Bw_1(1, 2) * cos(psi) + Cw_1(1, 2), Aw_1(0, 2) * sin(psi) + Bw_1(0, 2) * cos(psi) + Cw_1(0, 2));
	q5_2_2 = atan2(Aw_2(1, 2) * sin(psi) + Bw_2(1, 2) * cos(psi) + Cw_2(1, 2), Aw_2(0, 2) * sin(psi) + Bw_2(0, 2) * cos(psi) + Cw_2(0, 2));

	q7_1_2 = atan2(Aw_1(2, 1) * sin(psi) + Bw_1(2, 1) * cos(psi) + Cw_1(2, 1), -Aw_1(2, 0) * sin(psi) - Bw_1(2, 0) * cos(psi) - Cw_1(2, 0));
	q7_2_2 = atan2(Aw_2(2, 1) * sin(psi) + Bw_2(2, 1) * cos(psi) + Cw_2(2, 1), -Aw_2(2, 0) * sin(psi) - Bw_2(2, 0) * cos(psi) - Cw_2(2, 0));

	// 消除节卡系统的默认1、5轴偏置
	if (arm_side)
	{
		q1_1_1 = q1_1_1 - deg2rad(180);
		q1_1_2 = q1_1_2 - deg2rad(180);
		q1_2_1 = q1_2_1 - deg2rad(180);
		q1_2_2 = q1_2_2 - deg2rad(180);
		q5_1_1 = q5_1_1 - deg2rad(180);
		q5_1_2 = q5_1_2 - deg2rad(180);
		q5_2_1 = q5_2_1 - deg2rad(180);
		q5_2_2 = q5_2_2 - deg2rad(180);
	}

	// 使atan2相位连续化
	q1_1_1 = unwrap_atan(q1_1_1, q_now[0]);
	q1_1_2 = unwrap_atan(q1_1_2, q_now[0]);
	q1_2_1 = unwrap_atan(q1_2_1, q_now[0]);
	q1_2_2 = unwrap_atan(q1_2_2, q_now[0]);

	q3_1_1 = unwrap_atan(q3_1_1, q_now[2]);
	q3_1_2 = unwrap_atan(q3_1_2, q_now[2]);
	q3_2_1 = unwrap_atan(q3_2_1, q_now[2]);
	q3_2_2 = unwrap_atan(q3_2_2, q_now[2]);

	q5_1_1 = unwrap_atan(q5_1_1, q_now[4]);
	q5_1_2 = unwrap_atan(q5_1_2, q_now[4]);
	q5_2_1 = unwrap_atan(q5_2_1, q_now[4]);
	q5_2_2 = unwrap_atan(q5_2_2, q_now[4]);

	q7_1_1 = unwrap_atan(q7_1_1, q_now[6]);
	q7_1_2 = unwrap_atan(q7_1_2, q_now[6]);
	q7_2_1 = unwrap_atan(q7_2_1, q_now[6]);
	q7_2_2 = unwrap_atan(q7_2_2, q_now[6]);

	q_all << q1_1_1, q2_1_2, q3_1_1, q4_1, q5_1_1, q6_1_2, q7_1_1,
		q1_1_1, q2_1_2, q3_1_1, q4_1, q5_1_2, q6_1_1, q7_1_2,
		q1_1_2, q2_1_1, q3_1_2, q4_1, q5_1_1, q6_1_2, q7_1_1,
		q1_1_2, q2_1_1, q3_1_2, q4_1, q5_1_2, q6_1_1, q7_1_2,
		q1_2_1, q2_2_2, q3_2_2, q4_2, q5_2_2, q6_2_2, q7_2_1,
		q1_2_1, q2_2_2, q3_2_2, q4_2, q5_2_1, q6_2_1, q7_2_2,
		q1_2_2, q2_2_1, q3_2_1, q4_2, q5_2_2, q6_2_2, q7_2_1,
		q1_2_2, q2_2_1, q3_2_1, q4_2, q5_2_1, q6_2_1, q7_2_2;

	for (int i = 0; i < 8; i++)
	{
		Eigen::Matrix<double, 1, 7> curQ = q_all.row(i);
		bool withinLimits = true;
		for (int j = 0; j < 7; ++j)
		{
			if (std::isnan(curQ(j)) || std::isinf(curQ(j)) || curQ(j) < joint_min[j] || curQ(j) > joint_max[j])
			{
				withinLimits = false;
				break;
			}
		}
		if (withinLimits)
		{
			valid_q_all.push_back(curQ);
		}
	}

	if (valid_q_all.empty())
	{
		// 处理无解情况，例如将当前角度拷贝回去并返回 false
		for (int i = 0; i < 7; i++)
		{
			q_end[i] = q_now[i];
		}
		std::cout << "No valid inverse kinematics solution found." << std::endl;
		return false;
	}

	res = valid_q_all[0];
	variationAngle = abs(qPrev(0) - valid_q_all[0](0)) + abs(qPrev(1) - valid_q_all[0](1)) + abs(qPrev(2) - valid_q_all[0](2)) + abs(qPrev(3) - valid_q_all[0](3)) + abs(qPrev(4) - valid_q_all[0](4)) + abs(qPrev(5) - valid_q_all[0](5)) + abs(qPrev(6) - valid_q_all[0](6));

	for (size_t i = 1; i < valid_q_all.size(); i++)
	{
		curVariationAngleCur = abs(qPrev(0) - valid_q_all[i](0)) + abs(qPrev(1) - valid_q_all[i](1)) + abs(qPrev(2) - valid_q_all[i](2)) + abs(qPrev(3) - valid_q_all[i](3)) + abs(qPrev(4) - valid_q_all[i](4)) + abs(qPrev(5) - valid_q_all[i](5)) + abs(qPrev(6) - valid_q_all[i](6));
		if (curVariationAngleCur < variationAngle)
		{
			variationAngle = curVariationAngleCur;
			res = valid_q_all[i];
		}
	}

	for (int i = 0; i < 7; ++i)
	{
		q_end[i] = res(0, i);
	};
	return true;
}

Matrix4d tf_body_baseL, tf_body_baseR;
Matrix4d tf_baseL_flangeL, tf_baseR_flangeR;
Matrix4d tf_flangeL_gripperL, tf_flangeR_gripperR;
Matrix4d tf_body_gripperL, tf_body_gripperR;

Matrix4d get_tf_base_flange(Matrix4d &tf_body_gripper, bool arm_side)
{
	if (arm_side)
	{
		tf_body_baseR = getRotXTransform(deg2rad(90));
		tf_flangeR_gripperR = getRotXTransform(deg2rad(-90)) * getRotZTransform(deg2rad(-90));
		tf_baseR_flangeR = (tf_body_baseR.inverse() * tf_body_gripper) * tf_flangeR_gripperR.inverse();
		// tf_baseR_flangeR = tf_body_baseR.inverse() * tf_body_gripper;
		return tf_baseR_flangeR;
	}
	else
	{
		tf_body_baseL = getRotZTransform(deg2rad(90)) * getRotXTransform(deg2rad(90)) * getRotYTransform(deg2rad(90));
		tf_flangeL_gripperL = getRotXTransform(deg2rad(-90)) * getRotZTransform(deg2rad(-90));
		tf_baseL_flangeL = (tf_body_baseL.inverse() * tf_body_gripper) * tf_flangeL_gripperL.inverse();
		// tf_baseL_flangeL = tf_body_baseL.inverse() * tf_body_gripper;
		return tf_baseL_flangeL;
	}
}

/**
 * @brief 自适应步长控制
 * @param iteration: 当前迭代次数
 * @param error: 当前误差
 * @param base_alpha: 基础步长
 * @return alpha: 调整后的步长
 */
double adaptStepSize(int iteration,
					 double error, double base_alpha)
{
	double alpha = base_alpha;

	// 基于误差的步长调整
	if (error > 0.1)
	{
		alpha = base_alpha * 0.5; // 大误差时保守步长
	}
	else if (error < 0.001)
	{
		alpha = base_alpha * 2.0; // 小误差时大胆步长
	}

	// 基于迭代次数的退火
	alpha = alpha * std::exp(-iteration / 100.0);

	// 确保步长在合理范围内
	alpha = std::max(0.01, std::min(0.5, alpha));

	return alpha;
}

/**
 * @brief 计算7自由度SRS机械臂的几何雅可比矩阵
 * @param q: 7个关节角度的数组（弧度）
 * @return T_Jacobian: 6x7几何雅可比矩阵
 */
MatrixXd getGeoJacobian(const double q[7])
{
	// Central-difference geometric Jacobian based on getFwdKineT_rokae().
	// This guarantees FK and IK use exactly the same kinematic model.
	MatrixXd J(6, kRokaeDof);
	const double h = kJacobianDiffStepRad;

	for (int i = 0; i < kRokaeDof; ++i)
	{
		double q_plus[7];
		double q_minus[7];
		for (int j = 0; j < kRokaeDof; ++j)
		{
			q_plus[j] = q[j];
			q_minus[j] = q[j];
		}
		q_plus[i] += h;
		q_minus[i] -= h;

		Matrix4d T_plus = getFwdKineT_rokae(q_plus, false);
		Matrix4d T_minus = getFwdKineT_rokae(q_minus, false);

		Vector3d dp = (T_plus.block<3, 1>(0, 3) - T_minus.block<3, 1>(0, 3)) / (2.0 * h);
		Matrix3d R_delta = T_plus.block<3, 3>(0, 0) * T_minus.block<3, 3>(0, 0).transpose();
		Vector3d dw = so3Log(R_delta) / (2.0 * h);

		J.block<3, 1>(0, i) = dp;
		J.block<3, 1>(3, i) = dw;
	}
	return J;
}

/**
 * @brief 关节角度限位处理
 * @param q: 7个关节角度的数组(弧度
 * @param q_limited: 限位后的关节角度数组，弧度
 */
void enforceJointLimits(const double q[7],
						double q_limited[7])
{
	for (int i = 0; i < 7; ++i)
	{
		q_limited[i] = std::max(joint_min[i],
								std::min(joint_max[i], q[i]));
	}

	// 处理关节周期性问题
	int continuous_joints[] = {0, 2, 4, 6}; // 连续旋转关节索引
	for (int i = 0; i < 4; ++i)
	{
		int idx = continuous_joints[i];
		if (std::abs(q_limited[idx] - M_PI) < 0.1)
		{
			q_limited[idx] = M_PI;
		}
		else if (std::abs(q_limited[idx] + M_PI) < 0.1)
		{
			q_limited[idx] = -M_PI;
		}
	}
}

/**
 * @brief 计算位姿误差
 * @param T_desired: 4x4期望位姿
 * @param T_current: 4x4当前位姿
 * @param pos_error: 3x1位置误差
 * @param rot_error: 3x1姿态误差
 */
void getPoseError(const Matrix4d &T_desired,
				  const Matrix4d &T_current,
				  Vector3d &pos_error,
				  Vector3d &rot_error)
{
	Vector3d p_desired = T_desired.block<3, 1>(0, 3);
	Vector3d p_current = T_current.block<3, 1>(0, 3);
	pos_error = p_desired - p_current; // mm

	Matrix3d R_desired = projectToSO3(T_desired.block<3, 3>(0, 0));
	Matrix3d R_current = projectToSO3(T_current.block<3, 3>(0, 0));
	rot_error = so3Log(R_desired * R_current.transpose()); // rad
}

/**
 * @brief 判断两个位姿是否接近
 * @param T_desired: 4x4期望位姿
 * @param T_current: 4x4当前位姿
 * @param pos_threshold: 位置误差阈值
 * @param rot_threshold: 姿态误差阈值
 * @return 是否接近
 */
bool arePosesClose(const Matrix4d &T_desired, const Matrix4d &T_current)
{
	Vector3d pos_error, rot_error;
	getPoseError(T_desired, T_current, pos_error, rot_error);
	return (pos_error.norm() <= kIkPositionTolMm && rot_error.norm() <= kIkRotationTolRad);
}

/**
 * @brief 快速数值逆运动学求解器
 * @param T_desired: 4x4目标位姿矩阵
 * @param q_init: 7个关节角度的数组
 * @param q_solution: 输出7个关节角度的数组
 * @param options: 求解选项
 * @return 是否收敛
 */
bool srsNumericalIK(const Matrix4d &T_desired,
					const double q_init[7],
					double q_solution[7],
					bool arm_side)
{
	// Pure numerical IK for the pure Rokae FK above.
	// Position unit is mm. Target precision is 0.0001 mm when the target is reachable.
	(void)arm_side;

	if (!isFiniteMatrix4d(T_desired))
	{
		for (int i = 0; i < kRokaeDof; ++i) q_solution[i] = q_init[i];
		std::cout << "Rokae numeric IK failed: target matrix contains NaN/Inf" << std::endl;
		return false;
	}

	bool global_success = false;
	double best_q[7];
	for (int i = 0; i < kRokaeDof; ++i) best_q[i] = q_init[i];
	double best_pos = std::numeric_limits<double>::infinity();
	double best_rot = std::numeric_limits<double>::infinity();
	double best_cost = std::numeric_limits<double>::infinity();

	for (int restart = 0; restart < kRestartCount; ++restart)
	{
		double q[7];
		makeRestartSeed(restart, q_init, q);
		enforceJointLimits(q, q);

		for (int iter = 0; iter < kMaxIkIterations; ++iter)
		{
			Matrix4d T_current = getFwdKineT_rokae(q, false);
			Vector3d pos_error, rot_error;
			getPoseError(T_desired, T_current, pos_error, rot_error);

			const double pos_norm = pos_error.norm();
			const double rot_norm = rot_error.norm();
			const double cur_cost = pos_norm * pos_norm + (kRotWeightMm * rot_norm) * (kRotWeightMm * rot_norm);

			if (cur_cost < best_cost)
			{
				best_cost = cur_cost;
				best_pos = pos_norm;
				best_rot = rot_norm;
				for (int i = 0; i < kRokaeDof; ++i) best_q[i] = q[i];
			}

			if (pos_norm <= kIkPositionTolMm && rot_norm <= kIkRotationTolRad)
			{
				for (int i = 0; i < kRokaeDof; ++i) q_solution[i] = q[i];
				unwrapArrayNearSeed(q_init, q_solution);
				return true;
			}

			VectorXd e(6);
			e.segment<3>(0) = pos_error;
			e.segment<3>(3) = kRotWeightMm * rot_error;

			MatrixXd J = getGeoJacobian(q);
			MatrixXd Jw = J;
			Jw.block(3, 0, 3, kRokaeDof) *= kRotWeightMm;

			Vector7d q_vec = arrayToVector7dLocal(q);
			Vector7d q_seed = arrayToVector7dLocal(q_init);

			const double lambda = 1e-3 + 1e-2 * std::min(1.0, std::sqrt(cur_cost) / 10.0);
			const double reg = 1e-8;
			Matrix<double, 7, 7> A = Jw.transpose() * Jw;
			A += (lambda * lambda + reg) * Matrix<double, 7, 7>::Identity();
			Vector7d b = Jw.transpose() * e + reg * (q_seed - q_vec);

			Vector7d dq = A.ldlt().solve(b);
			if (!dq.allFinite()) break;

			const double max_abs_step = dq.cwiseAbs().maxCoeff();
			if (max_abs_step > kMaxIkStepRad) dq *= (kMaxIkStepRad / max_abs_step);

			bool accepted = false;
			double step_scale = 1.0;
			for (int ls = 0; ls < 12; ++ls)
			{
				double q_try[7];
				for (int i = 0; i < kRokaeDof; ++i) q_try[i] = q[i] + step_scale * dq(i);
				enforceJointLimits(q_try, q_try);

				double try_pos = 0.0, try_rot = 0.0;
				double try_cost = poseCost(T_desired, getFwdKineT_rokae(q_try, false), &try_pos, &try_rot);
				if (try_cost < cur_cost || try_pos <= kIkPositionTolMm)
				{
					for (int i = 0; i < kRokaeDof; ++i) q[i] = q_try[i];
					accepted = true;
					break;
				}
				step_scale *= 0.5;
			}
			if (!accepted) break;
		}

		if (best_pos <= kIkPositionTolMm && best_rot <= kIkRotationTolRad)
		{
			global_success = true;
			break;
		}
	}

	for (int i = 0; i < kRokaeDof; ++i) q_solution[i] = best_q[i];
	unwrapArrayNearSeed(q_init, q_solution);
	if (!global_success)
	{
		std::cout << "Rokae numeric IK not fully converged. best_pos_mm=" << best_pos
				  << ", best_rot_rad=" << best_rot << std::endl;
	}
	return global_success;
}

/**
 * @brief 7自由度SRS机械臂正向运动学
 * @param q: 7个关节角度的数组
 * @return T: 4x4齐次变换矩阵
 */
Matrix4d srsFK(const double q[7])
{
	return getFwdKineT_rokae(q, false);
}

// 将角度归一化至[-pi, pi]
double wrapToPi_local(double a)
{
	return atan2(sin(a), cos(a));
}

VectorXd wrapToPi_local(const VectorXd &v)
{
	VectorXd res = v;
	for (int i = 0; i < v.size(); ++i)
	{
		res(i) = wrapToPi_local(v(i));
	}
	return res;
}

// 快速计算
Matrix3d rotz_rotx_fast(double theta, int alphaCode)
{
	double c = cos(theta), s = sin(theta);
	Vector3d A1(c, s, 0);
	Vector3d A2(-s, c, 0);
	Vector3d A3(0, 0, 1);

	Matrix3d R;
	if (alphaCode == 0)
	{
		R << A1, A2, A3;
	}
	else if (alphaCode > 0)
	{
		R << A1, A3, -A2; // Rx(+pi/2)
	}
	else
	{
		R << A1, -A3, A2; // Rx(-pi/2)
	}
	return R;
}

pair<Matrix3d, Vector3d> R03_p03_fast(double th1, double th2, double th3, double d1, double d3)
{
	Matrix3d R = Matrix3d::Identity();
	Vector3d p = Vector3d::Zero();

	// i=1: p += R*z*d1
	p += R.col(2) * d1;
	R = R * rotz_rotx_fast(th1, -1);

	// i=2: d2=0
	R = R * rotz_rotx_fast(th2, +1);

	// i=3: p += R*z*d3 (R=R02)
	p += R.col(2) * d3;
	R = R * rotz_rotx_fast(th3, -1);

	return {R, p};
}

// 快速计算7正运动学
Matrix4d fk7_fast(const Vector7d &q, double d1, double d3, double d5, double d7)
{
	// Compatibility wrapper. Keep the old function name, but use the same pure MDH
	// convention as getFwdKineT_rokae().
	Matrix4d T = Matrix4d::Identity();
	for (int i = 0; i < kRokaeDof; ++i)
	{
		double d = dh_rokae.d[i];
		if (i == 0) d = d1;
		if (i == 2) d = d3;
		if (i == 4) d = d5;
		if (i == 6) d = d7;
		const double alpha = deg2rad(dh_rokae.alpha[i]);
		const double a = dh_rokae.a[i];
		const double theta = q(i) + deg2rad(dh_rokae.joint_homeoff[i]);
		T = T * getMDHTransform(alpha, a, d, theta);
	}
	return T;
}

/**
 * @brief 计算两个3x3旋转矩阵的旋转误差（弧度）
 * @param Ra 参考旋转矩阵（合法正交旋转矩阵）
 * @param Rb 待比较的旋转矩阵（合法正交旋转矩阵）
 * @return 旋转误差，范围[0, π]弧度
 */
double rotation_error(const Eigen::Matrix3d &Ra, const Eigen::Matrix3d &Rb)
{
	// 计算Ra到Rb的相对旋转矩阵
	Eigen::Matrix3d R = Ra.transpose() * Rb;

	// 由旋转矩阵迹推导cosθ
	double c = (R.trace() - 1.0) / 2.0;

	// 钳位避免acos因数值误差返回NaN
	c = std::max(std::min(c, 1.0), -1.0);

	// 计算旋转角度（误差）
	return acos(c);
}

/**
 * @brief 计算7维关节角度的归一化平方距离
 * @param q 当前关节角度数组（7维，弧度）
 * @param q_prev 参考关节角度数组（7维，弧度）
 * @return 归一化后的关节角度平方距离和
 */
double joint_distance(const double q[7], const double q_prev[7])
{
	double distance_squared = 0.0;
	// 遍历7个关节计算归一化平方差
	for (int i = 0; i < 7; ++i)
	{
		double dq_wrapped = wrapToPi_local(q[i] - q_prev[i]);	 // 角度差归一化到[-π, π]
		distance_squared += dq_wrapped * dq_wrapped; // 累加平方值
	}

	return distance_squared;
}

double joint_distance(const Vector7d &q, const Vector7d &q_prev)
{
	Vector7d dq = wrapToPi_local(q - q_prev);
	return dq.squaredNorm();
}


double joint_movement_distance(const Vector7d &q, const Vector7d &q_prev)
{
    double distance = 0.0;
    for (int i = 0; i < 7; ++i)
    {
        double diff = q(i) - q_prev(i);
        // 考虑周期性的最短路径
        if (diff > M_PI) {
            diff = diff - 2*M_PI;
        } else if (diff < -M_PI) {
            diff = diff + 2*M_PI;
        }
        distance += fabs(diff);
    }
    return distance;
}

/**
 * @brief 求解肩关节(th1/th2/th3)的两组运动学解（分支）
 * @param R03_des 期望的从关节0到关节3的旋转矩阵
 * @return 包含两组解的向量，每组解是3个关节角度(th1/th2/th3)的三维向量（弧度）
 */
vector<Vector3d> solve_shoulder_two_branches(
	const Matrix3d &R03_des)
{
	// 计算关节2的z轴向量（从期望旋转矩阵提取并取反）
	Vector3d z2 = -R03_des.col(1);
	// 归一化z轴向量
	z2.normalize();

	// 计算关节角度th1（绕z轴旋转角）、th2（绕y轴旋转角）、th3（绕x轴旋转角）
	double th1 = atan2(z2(1), z2(0));
	double th2 = atan2(hypot(z2(0), z2(1)), z2(2));
	double th3 = atan2(R03_des(2, 2), -R03_des(2, 0));

	// 构造两组关节角度解
	Vector3d sol1, sol2;
	sol1 << th1, th2, th3;
	sol2 << th1 + M_PI, -th2, th3 + M_PI;

	// 将角度归一化到[-π, π]
	sol1 = wrapToPi_local(sol1);
	sol2 = wrapToPi_local(sol2);

	return {sol1, sol2};
}

/**
 * @brief 计算肩部psi角度
 * @param R03_des 期望的从关节0到关节3的旋转矩阵
 * @param c2_sign c2的符号值，用于区分theta2≈0或theta2≈pi两种场景
 * @return 包裹到[-pi, pi]范围内的肩部psi角度
 */
double compute_shoulder_psi_from_R03(
	const Matrix3d &R03_des,
	int c2_sign)
{
	// 提取旋转矩阵R03_des的x轴（第0列）作为x3向量
	Vector3d x3 = R03_des.col(0);
	double psi_sh; // 待计算的肩部psi角度

	// 根据c2_sign符号选择不同的atan2计算逻辑
	if (c2_sign >= 0)
	{
		// c2_sign非负：theta2≈0，x3 = [cos(psi); sin(psi); 0]
		psi_sh = atan2(x3(1), x3(0));
	}
	else
	{
		// c2_sign为负：theta2≈pi，x3 = [-cos(phi); sin(phi); 0]
		psi_sh = atan2(x3(1), -x3(0));
	}

	// 将角度归一化到[-π, π]
	return wrapToPi_local(psi_sh);
}

/**
 * @brief 基于前一帧肩部关节角度，投影计算新的肩部关节角度
 * @param psi_sh 目标肩部姿态角
 * @param c2_sign 关节c2的符号标识（>=0走分支1，<0走分支2）
 * @param q_prev_sh 前一帧肩部关节角度向量 [th1_prev, -, th3_prev]
 * @param th2_fixed 关节th2的固定值（不参与计算，直接赋值）
 * @return 新的肩部关节角度向量 [th1, th2_fixed, th3]（角度已包裹到[-π, π]）
 */
Vector3d shoulder_project_from_prev(
	double psi_sh,
	int c2_sign,
	const Vector3d &q_prev_sh,
	double th2_fixed)
{
	// 提取前一帧的th1和th3角度（th2不参与计算，忽略）
	double th1_prev = q_prev_sh(0);
	double th3_prev = q_prev_sh(2);

	// 将所有角度包裹到[-π, π]范围，避免角度溢出
	psi_sh = wrapToPi_local(psi_sh);
	th1_prev = wrapToPi_local(th1_prev);
	th3_prev = wrapToPi_local(th3_prev);

	double th1, th3;
	// 根据c2_sign符号，分分支计算新的th1和th3
	if (c2_sign >= 0)
	{
		th1 = 0.5 * (th1_prev + psi_sh - th3_prev);
		th3 = psi_sh - th1;
	}
	else
	{
		th1 = 0.5 * (th1_prev + th3_prev + psi_sh);
		th3 = th1 - psi_sh;
	}

	// 构造新的肩部关节角度向量，th2使用固定值
	Vector3d q_sh;
	q_sh << th1, th2_fixed, th3;
	// 对最终角度向量做归一化，返回[-π, π]范围内的结果
	return wrapToPi_local(q_sh);
}

/**
 * @brief 求解腕关节(th5/th6/th7)的所有逆解
 * @param R47 从关节4到关节7的旋转矩阵
 * @param singThresh 奇异位形判断阈值
 * @return 腕部关节解算结果（包含解集合、奇异标志、奇异位形参数）
 */
WristSolutions solve_wrist_all(
	const Matrix3d &R47,
	double singThresh)
{
	WristSolutions res;							 // 解算结果结构体
	double c6 = R47(2, 2);						 // cos(th6)，从R47矩阵提取
	double s6_abs = hypot(R47(0, 2), R47(1, 2)); // |sin(th6)|，计算模长

	// 非奇异位形：|sin(th6)| > 阈值，存在两个独立解
	if (s6_abs > singThresh)
	{
		res.isSing = false;
		res.psi = NAN;
		res.th6_sing = NAN;

		// 计算th6的两个可能值（正负分支）
		double th6a = atan2(s6_abs, c6);
		double th6b = atan2(-s6_abs, c6);

		// 分支A：th6=th6a时，计算th5/th6/th7
		double s6_a = sin(th6a);
		Vector3d sol1;
		sol1 << atan2(R47(1, 2) / s6_a, R47(0, 2) / s6_a), th6a, atan2(R47(2, 1) / s6_a, -R47(2, 0) / s6_a);

		// 分支B：th6=th6b时，计算th5/th6/th7
		double s6_b = sin(th6b);
		Vector3d sol2;
		sol2 << atan2(R47(1, 2) / s6_b, R47(0, 2) / s6_b), th6b, atan2(R47(2, 1) / s6_b, -R47(2, 0) / s6_b);

		sol1 = wrapToPi_local(sol1);
		sol2 = wrapToPi_local(sol2);
		res.sols = {sol1, sol2};
	}
	// 奇异位形：|sin(th6)| ≤ 阈值，th6固定，psi为冗余角度
	else
	{
		res.isSing = true;
		// 根据cos(th6)符号确定th6的奇异值
		if (c6 >= 0)
		{
			res.th6_sing = 0;
			res.psi = atan2(R47(1, 0), R47(0, 0));
		}
		else
		{
			res.th6_sing = M_PI;
			res.psi = atan2(-R47(1, 0), -R47(0, 0));
		}
		res.psi = wrapToPi_local(res.psi); // psi角度归一化

		// 奇异位形下的占位解（上层逻辑会覆盖）
		Vector3d sol1, sol2;
		sol1 << res.psi, res.th6_sing, 0;
		sol2 << 0, res.th6_sing, res.psi;
		sol1 = wrapToPi_local(sol1);
		sol2 = wrapToPi_local(sol2);
		res.sols = {sol1, sol2};
	}
	return res;
}

/**
 * @brief 基于前一时刻腕部关节角度计算新的腕部关节角度
 * @param psi 目标角度参数（已归一化到[-π, π]）
 * @param th6_sing 第6轴关节角（奇异位形值）
 * @param q_prev_wrist 前一时刻腕部关节角 [th5_prev, -, th7_prev]
 * @return 新的腕部关节角 [th5, th6_sing, th7]（角度归一化到[-π, π]）
 */
Vector3d wrist_project_from_prev(double psi, double th6_sing, const Vector3d &q_prev_wrist)
{
	// 提取前一时刻的th5和th7关节角（th6不参与计算）
	double th5_prev = q_prev_wrist(0);
	double th7_prev = q_prev_wrist(2);

	psi = wrapToPi_local(psi);
	th5_prev = wrapToPi_local(th5_prev);
	th7_prev = wrapToPi_local(th7_prev);

	// 基于前值和psi计算新的th5、th7关节角
	double th5 = 0.5 * (th5_prev + psi - th7_prev);
	double th7 = psi - th5;

	// 组装新的腕部关节角向量（th6使用传入的奇异位形值）
	Vector3d q_wrist;
	q_wrist << th5, th6_sing, th7;

	// 归一化后返回最终的腕部关节角
	return wrapToPi_local(q_wrist);
}

/**
 * @brief 对由VectorXd组成的"矩阵行集合"进行去重，保持行的首次出现顺序（stable）
 * @param mat 输入的行向量集合（模拟矩阵，每个元素是一行）
 * @param tol 浮点数容差：两个行向量量化后相等则视为"相同行"
 * @return 去重后的行向量集合，保持原始顺序
 * @note 核心逻辑：通过round(row/tol)*tol量化行向量，避免浮点数精确相等的误差问题
 */
vector<Vector7d> unique_rows_stable(const vector<Vector7d> &mat, double tol)
{
	vector<Vector7d> unique_mat;
	vector<Vector7d> keys;

	for (const auto &row : mat)
	{
		// 生成量化key（对应Matlab round(Q/ut)*ut）
		Vector7d key = row / tol;
		for (int i = 0; i < 7; ++i)
		{ // 固定7维，无需动态获取size
			key(i) = round(key(i));
		}
		key *= tol;

		// 检查是否已存在
		bool exists = false;
		for (const auto &k : keys)
		{
			if ((key - k).norm() < 1e-12)
			{
				exists = true;
				break;
			}
		}
		if (!exists)
		{
			unique_mat.push_back(row);
			keys.push_back(key);
		}
	}
	return unique_mat;
}

Matrix4d calcST(double theta, double d, double a, double alpha)
{
	double ct = cos(theta), st = sin(theta);
	double ca = cos(alpha), sa = sin(alpha);

	Matrix4d T;
	T << ct, -st * ca, st * sa, a * ct,
		st, ct * ca, -ct * sa, a * st,
		0, sa, ca, d,
		0, 0, 0, 1;
	return T;
}

double compute_arm_angle_from_q(const Vector7d &q)
{
	VectorXd alpha(7), a(7), d(7);
	alpha << 0, -M_PI / 2, M_PI / 2, -M_PI / 2, M_PI / 2, -M_PI / 2, -M_PI / 2;
	a << 0, 0, 0, 10.0 , -10, 0, 0;
	d << 174.5, 0, 314.0, 0, 272, 0, 0; // 毫米

	double d1 = d(0), d3 = d(2), d5 = d(4), d7 = d(6);

	// 计算T03，得到肘点E
	Matrix4d T = Matrix4d::Identity();
	for (int i = 0; i < 3; ++i)
	{
		T = T * calcST(q(i), d(i), a(i), alpha(i));
	}
	Vector3d E = T.block<3, 1>(0, 3);

	// 计算T07
	for (int i = 3; i < 7; ++i)
	{
		T = T * calcST(q(i), d(i), a(i), alpha(i));
	}
	Matrix3d R07 = T.block<3, 3>(0, 0);
	Vector3d p07 = T.block<3, 1>(0, 3);
	Vector3d z7 = R07.col(2);

	// 几何点S, W
	Vector3d S(0, 0, d1);
	Vector3d W = p07 - d7 * z7;
	Vector3d SW = W - S;
	double L = SW.norm();
	Vector3d uSW = SW / L;

	// 肘圆参数
	double ell = (d3 * d3 - d5 * d5 + L * L) / (2 * L);
	double r2 = d3 * d3 - ell * ell;
	double r = sqrt(std::max(r2, 0.0));
	Vector3d C = S + ell * uSW;

	if (r < 1e-10)
		return 0;

	// 参考方向u1, u2
	Vector3d x0(1, 0, 0), y0(0, 1, 0), z0(0, 0, 1);
	Vector3d u1t = x0 - (x0.dot(uSW)) * uSW;
	if (u1t.norm() < 1e-9)
	{
		u1t = y0 - (y0.dot(uSW)) * uSW;
		if (u1t.norm() < 1e-9)
		{
			u1t = z0 - (z0.dot(uSW)) * uSW;
		}
	}
	Vector3d u1 = u1t / u1t.norm();
	Vector3d u2 = uSW.cross(u1);

	// 计算臂角phi
	Vector3d u_phi = (E - C) / r;
	double cph = u_phi.dot(u1);
	double sph = u_phi.dot(u2);
	return atan2(sph, cph);
}


IKSolution ik7dof_analytic_continuous(const Matrix4d &T07, double phi, const Vector7d &q_prev)
{
	IKSolution result;
	// 参数检查
	if (T07.rows() != 4 || T07.cols() != 4)
	{
		result.err_msg = "T07 不是4*4齐次矩阵";
		result.q_end = q_prev;
		return result;
	}
	// -------------------------- 初始化DH参数 --------------------------
	VectorXd alpha(7), a(7), d(7);
	alpha << 0, -M_PI / 2, M_PI / 2, -M_PI / 2, M_PI / 2, -M_PI / 2, -M_PI / 2;
	a << 0, 0, 0, 10.0 , -10, 0, 0;
	d << 174.5, 0, 314.0, 0, 272, 0, 0; // 毫米

	IKParams params(d(0), d(2), d(4), d(6));
	params.phiMode = "plane";
	params.posTol = 1e-4;
	params.verifyFK = false;
	params.uniqueTol = 1e-8;
	params.wristSingThresh = 1e-4;
	params.shoulderSingThresh = 1e-4;
	params.elbowSingThresh = 1e-4;

	double d1 = 174.5, d3 = params.d3, d5 = params.d5, d7 = params.d7;
	double posTol = params.posTol;
	double uniqueTol = params.uniqueTol;
	double wristSingThresh = params.wristSingThresh;
	double shoulderSingThresh = params.shoulderSingThresh;
	double elbowSingThresh = params.elbowSingThresh;
	double tol = 1e-12;

	// 分解T07
	Matrix3d R07 = T07.block<3, 3>(0, 0);
	Vector3d p07 = T07.block<3, 1>(0, 3);

	// 几何点S和W
	Vector3d S(0, 0, d1);
	Vector3d z7 = R07.col(2);
	Vector3d W = p07 - d7 * z7;
	Vector3d SW = W - S;
	double L = SW.norm();

	// 检查W与S是否退化
	if (L < tol)
	{
		result.err_msg = "W腕部 与 S肩部的距离过近（几何退化）";
		result.q_end = q_prev;
		return result;
	}

	// 可达性检查（两球相交）
	if (L > (d3 + d5) + 1e-9 || L < abs(d3 - d5) - 1e-9)
	{
		result.err_msg = "目标位置超出工作空间";
		result.q_end = q_prev;
		return result;

	}

	// 肘圆参数
	Vector3d uSW = SW / L;
	double ell = (d3 * d3 - d5 * d5 + L * L) / (2 * L);
	double r2 = d3 * d3 - ell * ell;
	double r = sqrt(std::max(r2, 0.0));
	Vector3d C = S + ell * uSW;

	// 肘奇异/边界检查
	if (r < elbowSingThresh)
	{
		result.err_msg = "肘部奇异";
		result.q_end = q_prev;
		return result;
	}

	// 参考方向u1, u2
	Vector3d x0(1, 0, 0), y0(0, 1, 0), z0(0, 0, 1);
	Vector3d u1t = x0 - (x0.dot(uSW)) * uSW;
	if (u1t.norm() < 1e-9)
	{
		u1t = y0 - (y0.dot(uSW)) * uSW;
		if (u1t.norm() < 1e-9)
		{
			u1t = z0 - (z0.dot(uSW)) * uSW;
		}
	}
	Vector3d u1 = u1t / u1t.norm();
	Vector3d u2 = uSW.cross(u1);

	// 臂角方向u_phi
	double cph = cos(phi), sph = sin(phi);
	Vector3d u_phi = cph * u1 + sph * u2;

	// E候选点
	vector<Vector3d> E_candidates;
	if (params.phiMode == "circle")
	{
		E_candidates.push_back(C + r * u_phi);
	}
	else
	{
		E_candidates.push_back(C + r * u_phi);
		E_candidates.push_back(C - r * u_phi);
	}

	// 解缓存
	for (const auto &E : E_candidates)
	{
		// 构造R03_des
		Vector3d y3 = S - E;
		double ny = y3.norm();
		if (ny < tol)
			continue;
		y3.normalize();

		std::vector<int> x_dir_cases = {1, -1};

		for (int x_dir : x_dir_cases)
		{
			// 核心修改：xe = x_dir * (C - E)
			Vector3d xe = x_dir * (C - E);

			if (xe.norm() < 1e-10)
			{
				xe = u_phi - (u_phi.dot(y3)) * y3;
			}
			else
			{
				xe = xe - (xe.dot(y3)) * y3;
			}
			double nx = xe.norm();
			if (nx < tol)
				continue;
			xe.normalize();

			Vector3d z3 = xe.cross(y3);
			double nz = z3.norm();
			if (nz < tol)
				continue;
			z3.normalize();
			Vector3d x3 = y3.cross(z3); // 正交化

			Matrix3d R03_des;
			R03_des << x3, y3, z3;

			// 肩部奇异判断
			double s2_geom = hypot(y3(0), y3(1));
			double c2_geom = -y3(2);
			bool isShoulderSingGeom = (s2_geom < shoulderSingThresh);
			int c2_sign = (c2_geom >= 0) ? 1 : -1;

			// 肩部解集
			vector<Vector3d> shoulderSols = solve_shoulder_two_branches(R03_des);
			vector<Vector3d> shoulderCandidates;

			if (isShoulderSingGeom)
			{
				double psi_sh = compute_shoulder_psi_from_R03(R03_des, c2_sign);
				double th2_fixed = shoulderSols[0](1);

				Vector3d q_sh;
				if (!std::isnan(q_prev(0)))
				{
					Vector3d q_prev_sh = q_prev.head(3);
					q_sh = shoulder_project_from_prev(psi_sh, c2_sign, q_prev_sh, th2_fixed);
				}
				else
				{
					double th1, th3;
					if (c2_sign >= 0)
					{
						th1 = 0;
						th3 = psi_sh;
					}
					else
					{
						th1 = 0;
						th3 = -psi_sh;
					}
					q_sh << th1, th2_fixed, th3;
					q_sh = wrapToPi_local(q_sh);
				}
				shoulderCandidates.push_back(q_sh);
			}
			else
			{
				for (const auto &sol : shoulderSols)
				{
					shoulderCandidates.push_back(sol.head(3));
				}
			}

			// 遍历肩部候选
			for (const auto &sh : shoulderCandidates)
			{
				double th1 = sh(0), th2 = sh(1), th3 = sh(2);
				auto [R03, p03] = R03_p03_fast(th1, th2, th3, d1, d3);

				// 肩部位置一致性检查
				if ((p03 - E).norm() > 1e-5)
					continue;

				// 解theta4
				if (d5 < tol)
					continue;
				Vector3d z4_base = (W - E) / d5;
				double zn = z4_base.norm();
				if (zn < tol)
					continue;
				z4_base.normalize();

				Vector3d z4_3 = R03.transpose() * z4_base;
				if (abs(z4_3(2)) > 1e-6)
					continue;
				double th4 = atan2(z4_3(0), -z4_3(1));

				// 肘部一致性检查
				if ((E + d5 * z4_base - W).norm() > posTol)
					continue;

				// 计算R04和R47
				Matrix3d R34 = rotz_rotx_fast(th4, +1);
				Matrix3d R04 = R03 * R34;
				Matrix3d R47 = R04.transpose() * R07;

				// 腕部解
				WristSolutions wristSol = solve_wrist_all(R47, wristSingThresh);

				if (!wristSol.isSing)
				{
					for (const auto &ws : wristSol.sols)
					{
						double th5 = ws(0), th6 = ws(1), th7 = ws(2);
						Vector7d q;
						q << th1, th2, th3, th4, th5, th6, th7;
						q = wrapToPi_local(q);

						// FK验证（可选）
						if (params.verifyFK)
						{
							Matrix4d T_fk = fk7_fast(q, d1, d3, d5, d7);
							double posErr = (T_fk.block<3, 1>(0, 3) - p07).norm();
							double rotErr = rotation_error(T_fk.block<3, 3>(0, 0), R07);
							if (posErr > params.posTol || rotErr > params.rotTol)
							{
								continue;
							}
						}

						result.q_all.push_back(q);
					}
				}
				else
				{
					Vector3d q_wrist;
					if (!std::isnan(q_prev(0)))
					{
						Vector3d q_prev_wrist = q_prev.tail(3);
						q_wrist = wrist_project_from_prev(wristSol.psi, wristSol.th6_sing, q_prev_wrist);
					}
					else
					{
						q_wrist << wristSol.psi, wristSol.th6_sing, 0;
						q_wrist = wrapToPi_local(q_wrist);
					}

					Vector7d q;
					q << th1, th2, th3, th4, q_wrist(0), q_wrist(1), q_wrist(2);
					q = wrapToPi_local(q);

					// FK验证（可选）
					if (params.verifyFK)
					{
						Matrix4d T_fk = fk7_fast(q, d1, d3, d5, d7);
						double posErr = (T_fk.block<3, 1>(0, 3) - p07).norm();
						double rotErr = rotation_error(T_fk.block<3, 3>(0, 0), R07);
						if (posErr > params.posTol || rotErr > params.rotTol)
						{
							continue;
						}
					}
					// if (q(3) < 0)	
					// {
						result.q_all.push_back(q);
					// }
				}
			}
		}
	}

	// 去重
	vector<Vector7d> Q = unique_rows_stable(result.q_all, uniqueTol);
	if (Q.empty())
	{		
		result.err_msg = "没有逆解";
		result.q_end = q_prev;
		return result;
	}

	// 选择最优解（离q_prev最近）
	if (std::isnan(q_prev(0)))
	{
		result.q_end = Q[0];
	}
	else
	{
		double min_cost = INFINITY;
		int best_idx = 0;
		for (int i = 0; i < Q.size(); ++i)
		{
			double cost = joint_distance(Q[i], q_prev);
			if (cost < min_cost)
			{
				min_cost = cost;
				best_idx = i;
			}
		}
		result.q_end = Q[best_idx];
		result.ik_success = true;
	}

	return result;
}

Vector7d double_to_vector(const double arr[7])
{
	if (arr == nullptr)
	{
		throw std::invalid_argument("Input array cannot be null!");
	}
	return Eigen::Map<const Vector7d>(arr);
}

void vector_to_double(const Vector7d &vec, double arr[7])
{
	if (arr == nullptr)
	{
		throw std::invalid_argument("Output array cannot be null!");
	}
	for (int i = 0; i < 7; ++i)
	{
		arr[i] = vec(i);
	}
}

void vector_unwrapping(Vector7d &q_end, const Vector7d &q_now)
{
    for (int i = 0; i < 7; ++i)
    {
        double diff = q_end(i) - q_now(i);
        // 将角度差调整到[-π, π]区间
        while (diff > M_PI) {
            diff -= 2*M_PI;
            q_end(i) -= 2*M_PI;
        }
        while (diff < -M_PI) {
            diff += 2*M_PI;
            q_end(i) += 2*M_PI;
        }
        
        if (fabs(diff) > M_PI) {
            if (diff > 0) {
                q_end(i) -= 2*M_PI;
            } else {
                q_end(i) += 2*M_PI;
            }
        }
    }
}

void double_unwrapping(double &q_end, const double &q_now)
{
    
        double diff = q_end - q_now;
        // 将角度差调整到[-π, π]区间
        while (diff > M_PI) {
            diff -= 2*M_PI;
            q_end -= 2*M_PI;
        }
        while (diff < -M_PI) {
            diff += 2*M_PI;
            q_end += 2*M_PI;
        }
        
        if (fabs(diff) > M_PI) {
            if (diff > 0) {
                q_end -= 2*M_PI;
            } else {
                q_end += 2*M_PI;
            }
        }
}

void double_unwrapping_360(double &q, const double &q_ref)
{
    double diff = q - q_ref;
    // 核心：增量最小（优先±2π内），且最终角度不超出±360°（[-2π, 2π]）
    while (diff > 2 * M_PI) {
        q -= 2 * M_PI;
        diff = q - q_ref;
    }
    while (diff < -2 * M_PI) {
        q += 2 * M_PI;
        diff = q - q_ref;
    }
    // 若增量超过π，调整为最小增量（比如diff=3π→减2π，diff=-3π→加2π）
    if (diff > M_PI) {
        q -= 2 * M_PI;
    } else if (diff < -M_PI) {
        q += 2 * M_PI;
    }
}

// 四元数缩放函数（将旋转角度缩放指定系数）
void scaleQuaternion(double *quat, double scale)
{
	// 将四元数转换为轴角表示
	double w = quat[0], x = quat[1], y = quat[2], z = quat[3];

	// 计算旋转角度
	double angle = 2.0 * acos(w);

	// 计算旋转轴
	double axis_norm = sqrt(x * x + y * y + z * z);
	if (axis_norm < 1e-12)
	{
		// 无旋转，直接返回
		return;
	}

	double axis_x = x / axis_norm;
	double axis_y = y / axis_norm;
	double axis_z = z / axis_norm;

	// 缩放旋转角度
	double scaled_angle = angle * scale;

	// 将缩放后的轴角转换回四元数
	quat[0] = cos(scaled_angle / 2.0);          // w
	quat[1] = axis_x * sin(scaled_angle / 2.0); // x
	quat[2] = axis_y * sin(scaled_angle / 2.0); // y
	quat[3] = axis_z * sin(scaled_angle / 2.0); // z
}

Vector7d apply_angle_offset(Vector7d origin_angle, Vector7d offset, int sign) 
{
	// Pure kinematics mode: do not apply artificial right-arm or joint offsets here.
	(void)offset;
	(void)sign;
	return origin_angle;
}

void clamp_joint_limits(Vector7d &q) {
    for (int i = 0; i < 7; ++i) {
        q(i) = std::max(joint_min[i], std::min(q(i), joint_max[i]));
    }
}

IKSolution ik7dof_slover(const Matrix4d &T07, const Vector7d &q_prev, bool arm_side)
{
	// Keep the original method name for compatibility.
	// Pure solver: no offset_right, no target-frame compensation, no arm_side correction.
	(void)arm_side;

	IKSolution sol;
	double q_init_arr[7];
	double q_sol_arr[7];
	for (int i = 0; i < kRokaeDof; ++i)
	{
		q_init_arr[i] = q_prev(i);
		q_sol_arr[i] = q_prev(i);
	}

	sol.ik_success = srsNumericalIK(T07, q_init_arr, q_sol_arr, false);
	sol.q_end = double_to_vector(q_sol_arr);
	vector_unwrapping(sol.q_end, q_prev);
	clamp_joint_limits(sol.q_end);

	sol.q_all.clear();
	sol.q_all.push_back(sol.q_end);
	if (!sol.ik_success)
	{
		sol.err_msg = "pure numeric IK did not reach 0.0001 mm / 1e-8 rad tolerance; q_end is the best numerical result";
	}
	return sol;
}
