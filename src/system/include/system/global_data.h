#ifndef GLOBAL_DATA_H
#define GLOBAL_DATA_H

#include <cmath>

#define ARM_DDF 7
#define LEFT 0
#define RIGHT 1
#define DUAL -1

typedef int BOOL;	 //布尔类型

constexpr double rad2deg(double rad) {
    return rad * 180.0 / M_PI;
}

constexpr double deg2rad(double deg) {
    return deg * M_PI / 180.0;
}

/**
* @brief DH参数数据类型
*/
typedef struct
{
	double alpha[ARM_DDF];
	double a[ARM_DDF];
	double d[ARM_DDF];
	double homeoff[ARM_DDF];
} SDHParam;

/**
 *@brief 笛卡尔空间位姿类型
 */
typedef struct
{
	double x; ///< x轴坐标，单位mm
	double y; ///< y轴坐标，单位mm
	double z; ///< z轴坐标，单位mm
    double rx; ///< 绕固定轴X旋转角度，单位：rad
	double ry; ///< 绕固定轴Y旋转角度，单位：rad
	double rz; ///< 绕固定轴Z旋转角度，单位：rad
} CartesianSpace;

/**
* @brief 旋转顺序枚举类型
*/
typedef enum {
    XYZ, ///<  绕固定轴 X -> Y -> Z 旋转,jaka机器人
    ZYX  ///<  绕固定轴 Z -> Y -> X 旋转
} RotationOrder; 

/**
* @brief 运动模式枚举类型
*/
typedef enum
{
	ABS = 0, ///< 绝对运动
	INCR,	 ///< 增量运动
	CONTINUE ///< 连续运动
} MotionMode;

/**
* @brief 坐标系选择枚举类型
*/
typedef enum
{
	COORD_BASE,	 ///< 基坐标系（世界坐标系）
	COORD_JOINT, ///< 关节空间
	COORD_TOOL	 ///< 工具坐标系
} CoordType;

/**
* @brief 程序运行状态枚举类型
*/
typedef enum
{
	PROGRAM_EXIT,	 ///< 程序停止运行
	PROGRAM_RUNNING, ///< 程序正在运行
	PROGRAM_PAUSED	 ///< 程序暂停
} ProgramStatus;

/**
* @brief 机器人状态数据
*/
typedef struct
{
	BOOL isEmergencyStopped;	   ///< 是否急停
	BOOL isPowerOn;	   ///< 是否打开电源
	BOOL isServoEnabled ///< 是否伺服使能
} RobotStatus;


#endif