/*=========== ***doc description @ yyp*** ===========
This is part of Nabo (Naughty Boy, 小炮), an open project for the control of biped robot,
Copyright (C) 2024 YYP, Shanghai Jiao Tong University, under MIT License.
Feel free to use in any purpose, and cite Nabo or 小炮 in any style, to contribut to the advancement
of the community. <https://github.com/tryingfly/nabo>
<https://www.zhihu.com/column/c_1746480685987373057>

简化Eigen类名, 以及常用函数
// #include "loong_utility/eigen.h"
=====================================================*/
#pragma once
#include <eigen3/Eigen/Dense>

#include "algorithms.h"

#define vec2d Eigen::Vector2d
#define vec3d Eigen::Vector3d
#define vec6d Eigen::Matrix<double, 6, 1>
#define vec7d Eigen::Matrix<double, 7, 1>
#define vecXd Eigen::VectorXd
#define vecNd(r) Eigen::Matrix<double, r, 1>

#define vec2f Eigen::Vector2f
#define vec3f Eigen::Vector3f
#define vec4f Eigen::Vector4f
#define vec6f Eigen::Matrix<float, 6, 1>
#define vec7f Eigen::Matrix<float, 7, 1>
#define vec8f Eigen::Matrix<float, 8, 1>
#define vecXf Eigen::VectorXf
#define vecNf(r) Eigen::Matrix<float, r, 1>

#define vecXi Eigen::VectorXi
#define vecNi(r) Eigen::Matrix<int, r, 1>
#define vecXs Eigen::VectorX<short>
#define vecNs(r) Eigen::Matrix<short, r, 1>
#define vecXc Eigen::VectorX<char>
#define vecNc(r) Eigen::Matrix<char, r, 1>

#define vec2(T) Eigen::Vector2<T>
#define vec3(T) Eigen::Vector3<T>
#define vec6(T) Eigen::Matrix<T, 6, 1>
#define vec7(T) Eigen::Matrix<T, 7, 1>
#define vecX(T) Eigen::VectorX<T>
#define vecN(T, r) Eigen::Matrix<T, r, 1>

#define mat2d Eigen::Matrix2d
#define mat3d Eigen::Matrix3d
#define mat4d Eigen::Matrix4d
#define matXd Eigen::MatrixXd
#define matNd(r, c) Eigen::Matrix<double, r, c>

#define mat2f Eigen::Matrix2f
#define mat3f Eigen::Matrix3f
#define mat4f Eigen::Matrix4f
#define matXf Eigen::MatrixXf
#define matNf(r, c) Eigen::Matrix<float, r, c>

#define mat2(T) Eigen::Matrix2<T>
#define mat3(T) Eigen::Matrix3<T>
#define mat4(T) Eigen::Matrix4<T>
#define matX(T) Eigen::MatrixX<T>
#define matN(T, r, c) Eigen::Matrix<T, r, c>

#define quat4d Eigen::Quaterniond
#define quat4f Eigen::Quaternionf
#define quat4(T) Eigen::Quaternion<T>

#define aAxid Eigen::AngleAxisd
#define aAxiXd(rol) Eigen::AngleAxisd(rol, Eigen::Vector3d::UnitX())
#define aAxiYd(pit) Eigen::AngleAxisd(pit, Eigen::Vector3d::UnitY())
#define aAxiZd(yaw) Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())

#define aAxif Eigen::AngleAxisf
#define aAxiXf(rol) Eigen::AngleAxisf(rol, Eigen::Vector3f::UnitX())
#define aAxiYf(pit) Eigen::AngleAxisf(pit, Eigen::Vector3f::UnitY())
#define aAxiZf(yaw) Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ())

#define aAxi(T) Eigen::AngleAxis<T>
#define aAxiX(T, rol) Eigen::AngleAxis<T>(rol, Eigen::Vector3<T>::UnitX())
#define aAxiY(T, pit) Eigen::AngleAxis<T>(pit, Eigen::Vector3<T>::UnitY())
#define aAxiZ(T, yaw) Eigen::AngleAxis<T>(yaw, Eigen::Vector3<T>::UnitZ())

namespace Ei {
//==上下限区间==========
inline void clip(vec3d& x, const vec3d& a, const vec3d& b) {
  double* xx = x.data();
  const double* aa = a.data();
  const double* bb = b.data();
  For3 { Alg::clip(xx[i], aa[i], bb[i]); }
}
inline void clip(vec3d& x, double lim) {
  if (lim < 0) {
    lim = -lim;
  }
  For3 {
    if (x[i] > lim) {
      x[i] = lim;
    } else if (x[i] < -lim) {
      x[i] = -lim;
    }
  }
}
inline void clip(vec3d& x, double a, double b) {
  if (a < b) {
    For3 {
      if (x[i] > b) {
        x[i] = b;
      } else if (x[i] < a) {
        x[i] = a;
      }
    }
  } else {
    For3 {
      if (x[i] > a) {
        x[i] = a;
      } else if (x[i] < b) {
        x[i] = b;
      }
    }
  }
}
//==阀值=============
inline void thresh(vec3d& x, double threshold) {
  if (threshold < 0) {
    threshold = -threshold;
  }
  For3 {
    if (x[i] > threshold) {
      x[i] -= threshold;
    } else if (x[i] < -threshold) {
      x[i] += threshold;
    } else {
      x[i] = 0;
    }
  }
}
inline vec3d threshed(vec3d& x, double threshold) {
  if (threshold < 0) {
    threshold = -threshold;
  }
  For3 {
    if (x[i] > threshold) {
      x[i] -= threshold;
    } else if (x[i] < -threshold) {
      x[i] += threshold;
    } else {
      x[i] = 0;
    }
  }
  return x;
}
//==递增函数=============当cmd=tgt时return 1
inline bool cmd2out1step(const vec3d& cmd, vec3d& tgt, const double& step) {
  const double* c = cmd.data();
  double* t = tgt.data();
  bool isDone(1);
  for (int i = 0; i < 3; ++i) {
    isDone &= Alg::cmd2out1step(c[i], t[i], step);
  }
  return isDone;
}
inline bool cmd2out1step(const mat3d& R1, mat3d& R, double step) {
  aAxid tmp(R1 * R.transpose());
  double ang = tmp.angle();
  if (step < 0) {
    step = -step;
  }
  if (ang > step) {
    ang = step;
  }
  if (ang < -step) {
    ang = -step;
  } else {
    R = R1;
    return 1;
  }
  R = aAxid(ang, tmp.axis()) * R;
  return 0;
}
//==反对称矩阵===============
inline mat3d skew(const vec3d& v) {
  mat3d M;
  M << .0, -v[2], v[1], v[2], .0, -v[0], -v[1], v[0], .0;
  return M;
};
inline void skew(const vec3d& v, mat3d& M) {
  M << .0, -v[2], v[1], v[2], .0, -v[0], -v[1], v[0], .0;
};
//==四元数转矩阵=================================================
// 输入：位姿7维向量 [x,y,z,qw,qx,qy,qz]，输出：4×4齐次矩阵
template <typename T>
inline mat4(T) quat2mat(const vec7(T)& pose) {
  Eigen::Quaternion<T> q(pose[3], pose[4], pose[5], pose[6]);
  if (q.squaredNorm() > static_cast<T>(0)) {
    q.normalize();
  } else {
    q = Eigen::Quaternion<T>::Identity();
  }
  mat4(T) T_mat = mat4(T)::Identity();
  T_mat.template block<3, 3>(0, 0) = q.toRotationMatrix();
  T_mat.template block<3, 1>(0, 3) = pose.template head<3>();
  return T_mat;
}

// ==矩阵转四元数（4×4齐次矩阵→位姿7维数组）===============
// 输入：4×4齐次矩阵，输出：7维向量 [x,y,z,qw,qx,qy,qz]
inline vec7f mat2quat(const mat4f& T_mat) {
    vec7f result;
    result[0] = T_mat(0, 3);
    result[1] = T_mat(1, 3);
    result[2] = T_mat(2, 3);
    
    mat3f R = T_mat.block<3, 3>(0, 0);
    Eigen::Quaternionf q(R);
    q.normalize();
    
    result[3] = q.w();
    result[4] = q.x();
    result[5] = q.y();
    result[6] = q.z();
    
    return result;
}
//==四元数转rpy==============
template <typename T1, typename T2>
inline void wxyz2rpy(T1 (&q)[4], T2 (&rpy)[3]) {
  rpy[0] = atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
  rpy[1] = asin(2 * (q[0] * q[2] - q[3] * q[1]));
  rpy[2] = atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
//==rpy转R==============
// eigen自带需要轴角乘3次, 重写
template<typename T>
inline mat3(T) rpy2R(const T& rol, const T& pit, const T& yaw) {
  mat3(T) R;
  T cx = cos(rol), cy = cos(pit), cz = cos(yaw);
  T sx = sin(rol), sy = sin(pit), sz = sin(yaw);
  R << cz * cy, -sz * cx + cz * sy * sx, sz * sx + cz * sy * cx, sz * cy, cz * cx + sz * sy * sx,
      -cz * sx + sz * sy * cx, -sy, cy * sx, cy * cx;
  return R;
}
inline mat3d rpy2R(const vec3d& rpy) { return rpy2R(rpy[0], rpy[1], rpy[2]); }
inline mat3f rpy2Rf(const vec3f& rpy) {  // double、float重载无法适配segment
  return rpy2R(rpy[0], rpy[1], rpy[2]);
}
template<typename T>
inline mat3(T) rpy2R(T (&rpy)[3]) {
  return rpy2R(rpy[0], rpy[1], rpy[2]);
}
template<typename T>
inline mat3(T) Rx(const T& rol) {
  mat3(T) R;
  T c = cos(rol), s = sin(rol);
  R << 1, 0, 0, 0, c, -s, 0, s, c;
  return R;
}
template<typename T>
inline mat3(T) Ry(const T& pit) {
  mat3(T) R;
  T c = cos(pit), s = sin(pit);
  R << c, 0, s, 0, 1, 0, -s, 0, c;
  return R;
}
template<typename T>
inline mat3(T) Rz(const T& yaw) {
  mat3(T) R;
  T c = cos(yaw), s = sin(yaw);
  R << c, -s, 0, s, c, 0, 0, 0, 1;
  return R;
}
//==2维==============
inline mat2d Rz2d(const double& yaw) {
  mat2d R;
  double c = cos(yaw), s = sin(yaw);
  R << c, -s, s, c;
  return R;
}
//==R转rpy==============
// eigen自带欧拉角范围不对, 重写
template<typename T>
inline void R2rpy(const mat3(T) & R, T rpy[3]) {
  rpy[0] = atan2(R(2, 1), R(2, 2));
  rpy[1] = asin(-R(2, 0));
  rpy[2] = atan2(R(1, 0), R(0, 0));
}
template<typename T>
inline void R2rpy(const mat3(T) & R, vec3(T) & rpy) {
  rpy[0] = atan2(R(2, 1), R(2, 2));
  rpy[1] = asin(-R(2, 0));
  rpy[2] = atan2(R(1, 0), R(0, 0));
}
template<typename T>
inline vec3(T) R2rpy(const mat3(T) & R) {
  vec3(T) rpy;
  rpy[0] = atan2(R(2, 1), R(2, 2));
  rpy[1] = asin(-R(2, 0));
  rpy[2] = atan2(R(1, 0), R(0, 0));
  return rpy;
}
//==四元数转矩阵（位姿→4×4齐次矩阵）===============
template<typename MatT = float, typename T>
inline mat4(MatT) qua2Mat(const T& x, const T& y, const T& z, 
                          const T& qw, const T& qx, const T& qy, const T& qz) {
    // 1. 将输入类型转为浮点类型（确保计算精度）
    using FloatT = typename std::conditional<std::is_floating_point<T>::value, T, double>::type;
    const FloatT tx = static_cast<FloatT>(x);
    const FloatT ty = static_cast<FloatT>(y);
    const FloatT tz = static_cast<FloatT>(z);
    const FloatT qw_f = static_cast<FloatT>(qw);
    const FloatT qx_f = static_cast<FloatT>(qx);
    const FloatT qy_f = static_cast<FloatT>(qy);
    const FloatT qz_f = static_cast<FloatT>(qz);

    // 2. 四元数归一化（避免非单位四元数导致旋转矩阵缩放）
    const FloatT q_sq_sum = qw_f*qw_f + qx_f*qx_f + qy_f*qy_f + qz_f*qz_f;
    const FloatT q_norm = sqrt(q_sq_sum);
    const FloatT inv_norm = (q_norm < 1e-8) ? FloatT(1.0) : FloatT(1.0) / q_norm;
    const FloatT w = qw_f * inv_norm;
    const FloatT qx_norm = qx_f * inv_norm;
    const FloatT qy_norm = qy_f * inv_norm;
    const FloatT qz_norm = qz_f * inv_norm;

    // 3. 四元数转3×3旋转矩阵（标准公式）
    mat3(MatT) R;
    R(0,0) = static_cast<MatT>(1) - static_cast<MatT>(2)*qy_norm*qy_norm - static_cast<MatT>(2)*qz_norm*qz_norm;
    R(0,1) = static_cast<MatT>(2)*qx_norm*qy_norm - static_cast<MatT>(2)*qz_norm*w;
    R(0,2) = static_cast<MatT>(2)*qx_norm*qz_norm + static_cast<MatT>(2)*qy_norm*w;
    R(1,0) = static_cast<MatT>(2)*qx_norm*qy_norm + static_cast<MatT>(2)*qz_norm*w;
    R(1,1) = static_cast<MatT>(1) - static_cast<MatT>(2)*qx_norm*qx_norm - static_cast<MatT>(2)*qz_norm*qz_norm;
    R(1,2) = static_cast<MatT>(2)*qy_norm*qz_norm - static_cast<MatT>(2)*qx_norm*w;
    R(2,0) = static_cast<MatT>(2)*qx_norm*qz_norm - static_cast<MatT>(2)*qy_norm*w;
    R(2,1) = static_cast<MatT>(2)*qy_norm*qz_norm + static_cast<MatT>(2)*qx_norm*w;
    R(2,2) = static_cast<MatT>(1) - static_cast<MatT>(2)*qx_norm*qx_norm - static_cast<MatT>(2)*qy_norm*qy_norm;

    // 4. 构造4×4齐次变换矩阵
    mat4(MatT) T_mat;
    T_mat.setIdentity();          // 初始化为单位矩阵
    T_mat.block(0, 0, 3, 3) = R;    // 填充旋转部分（3x3）
    T_mat(0,3) = static_cast<MatT>(tx);  // 平移x
    T_mat(1,3) = static_cast<MatT>(ty);  // 平移y
    T_mat(2,3) = static_cast<MatT>(tz);  // 平移z

    return T_mat;
}

//==伪逆===============
//(伪逆独立在pInv.h)

//==一阶滤波============
class filterOneClass {
 public:
  filterOneClass() {};
  filterOneClass(double cutF) {
    k = cutF * dt;
    Alg::clip(k, 0, 1);
    ks = k / 50;
  };
  void init(double dt, double cutF, double ki = 0, vec3d y0 = vec3d::Zero()) {
    this->dt = dt;
    y = y0;
    setCutF(cutF, ki);
  };
  // 默认50
  void setCutF(double cutF, double ki = 0) {
    // k=cutF*dt;
    k = 1 / (1 + 1 / (Pi2 * cutF * dt));
    Alg::clip(k, 0, 1);
    Alg::clip(ki, 0, 1);
    ks = ki * k / 50;
  };
  const vec3d& filt(const vec3d& x) {
    y += k * (x - y) - ks * ySum;
    ySum += y - x;
    return y;
  };

 private:
  vec3d y = vec3d::Zero(), ySum = vec3d::Zero();
  double dt = 0.001, k = 50 * dt, ks = k / 50;
};

/// @brief 将四元数位姿转换为 xyz+rpy 位姿
/// @param quat_pose 输入位姿，顺序为 [x, y, z, qw, qx, qy, qz]，xyz 单位与输入保持一致
/// @param xyzrpy_pose 输出位姿，顺序为 [x, y, z, roll, pitch, yaw]
/// @note 输出姿态固定为 rpy，角度单位为 rad
template<typename T>
inline void quatPose2xyzrpy(const T (&quat_pose)[7], T (&xyzrpy_pose)[6]) {
  const Eigen::Map<const vec7(T)> pose_quat(quat_pose);
  const mat4(T) transform = quat2mat<T>(pose_quat);
  const mat3(T) rotation = transform.template block<3, 3>(0, 0);
  const vec3(T) rpy = R2rpy(rotation);

  xyzrpy_pose[0] = quat_pose[0];
  xyzrpy_pose[1] = quat_pose[1];
  xyzrpy_pose[2] = quat_pose[2];
  xyzrpy_pose[3] = rpy[0];
  xyzrpy_pose[4] = rpy[1];
  xyzrpy_pose[5] = rpy[2];
}

/// @brief 将 xyz+rpy 位姿转换为四元数位姿
/// @param xyzrpy_pose 输入位姿，顺序为 [x, y, z, roll, pitch, yaw]，角度单位为 rad
/// @param quat_pose 输出位姿，顺序为 [x, y, z, qw, qx, qy, qz]
template<typename T>
inline void xyzrpyPose2quatPose(const T (&xyzrpy_pose)[6], T (&quat_pose)[7]) {
  mat4(T) transform = mat4(T)::Identity();
  transform.template block<3, 3>(0, 0) =
    rpy2R(xyzrpy_pose[3], xyzrpy_pose[4], xyzrpy_pose[5]);
  transform(0, 3) = xyzrpy_pose[0];
  transform(1, 3) = xyzrpy_pose[1];
  transform(2, 3) = xyzrpy_pose[2];

  const vec7f quat_pose_f = mat2quat(transform.template cast<float>());
  for (int i = 0; i < 7; ++i) {
    quat_pose[i] = static_cast<T>(quat_pose_f[i]);
  }
}
}  // namespace Ei
