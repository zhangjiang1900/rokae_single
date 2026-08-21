/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
Thanks for the open biped control project Nabo: https://github.com/tryingfly/nabo

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.

============ ***doc description @ yyp*** ============
=====================================================
Based on the original data structure, 
this version was revised by Lizihan and is applicable to the Wheelloong robot.
=====================================================

共享内存数据中心：
在不同线程获取不同实例、以及相对应的成员，
成员状态计数互相独立，但所需的交互的数据指向同一片共享内存。

共享数据的两种用法：
  对于不连续数据结构：继承baseStruct，内含共享内存实例，通过vector手动处理不连续
  对于连续数据结构：平行定义数据类和相应共享内存
=====================================================*/
#pragma once
#include "share_mem.h"
#include "loong_utility/eigen.h"
#include "data_base.h"
#include <cstdint>
#include <sstream>

namespace Data{
using namespace std;

// 继承baseStruct的数据能力，添加共享内存支持
struct shmBaseDataStruct:baseDataStruct{
	virtual void setToShmDirectly(void*data)final{shm.set(data);};//不清楚数据结构就不要用！外部数据data一步到位
	virtual int  getFromShmDirectly(void*data, bool enforce=0)final{return shm.get(data,enforce);};//不清楚数据结构就不要用！外部数据data一步到位
	virtual void setToShm()final{shm.set(datas,sizes);};
	virtual int  getFromShm(bool enforce=0)final{return shm.get(datas,sizes,enforce);}
protected:
	Mem::shareMemClass shm;
	virtual int shmCreat(int &mark)final;
};

// ==存在浅拷贝风险、不连续数据结构，需调用shm的vector相关接口================

// NOTE(min.wu): 请各个模块将单位统一：rad，mm

// 关节电机反馈数据结构体
struct jntSensStruct:shmBaseDataStruct{ 
	// [头部俯仰，头部转动，腰部俯仰，腰部升降]
	vecXf j,w,t,c;
	vecXs enable;
	vecXs state,errCode,temperature;
	int init(int &mark, int jntNum);
};
// 下发给关节电机的数据结构体
struct jntCtrlStruct:shmBaseDataStruct{
	vecXf j,w,t,kp,kd,maxTorFwd;
	int init(int &mark, int jntNum);
};
// 手臂关节电机反馈数据结构体
struct armSensStruct:shmBaseDataStruct{
	// rad for j
	vecXf j[2],w[2],t[2];
	vecXs enable[2];
	vecXs state[2],errCode[2],temperature[2];
	int init(int &mark,int armDof); 
};

// 下发给手臂关节电机的数据结构体
struct armCtrlStruct:shmBaseDataStruct{
	vecXf j[2],w[2],t[2],kp[2],kd[2],maxTorFwd[2];
	int init(int &mark, int armDof);
};

// 末端执行器反馈数据结构体
struct effectorSensStruct:shmBaseDataStruct{
	vecXf j[2],w[2];	// j：0~1表示最大行程的百分比，最大行程见 effector_config.yaml
	int init(int &mark, int effectorDof);
};
// 下发给末端执行器数据结构体
struct effectorCtrlStruct:shmBaseDataStruct{
	vecXf j[2],w[2];	// j：0~1表示最大行程的百分比，最大行程见  effector_config.yaml
	int init(int &mark, int effectorDof);
};

struct driverCtrlStruct:shmBaseDataStruct{
	vecXs arm_enable[2];
	vecXs arm_mode[2];	// 0: 关闭机械臂关节伺服下发, 1: 开启机械臂关节伺服下发
	vecXs jnt_enable;
	vecXs jnt_mode;		// 0: 关闭电机控制下发, 1: 开启电机控制下发
	vecXs effector_enable[2];
	vecXs effector_mode[2];
	int init(int &mark,int armDof, int jntNum, int effectorDof); 
};


// ==普通数据结构，直接给shm传指针===============================
struct imuStruct{
	vec3f rpy,gyr,acc;
};

struct armStruct
{
	double left_arm_joints[7], right_arm_joints[7];
	double left_arm_cart[6], right_arm_cart[6];
	double elbow_left, elbow_right;
	bool elbow_left_enabled, elbow_right_enabled;
};

struct waistStruct
{
	double velocity[2];
	double position[2];
};

struct gripperStruct
{
	double gripper[2];
};

// mani反馈
struct maniInfoStruct{
	int planKey;		// 当前所在plan之key
	char planName[16];	// 当前所在plan之name
	short state[2];		// 运行状态，任务状态
	int refCoordinate;	// 当前使用坐标系
						// 0 不使用直接跳过
	                    // 1-分离式(末端和手臂分别以左右肩部法兰为基坐标系，颈、腰、底盘以各自关节零位为基坐标系)
						// 2-半身式(不考虑底盘的情况下,末端、手臂、颈、腰以身体坐标系为基坐标系，
						//         身体坐标系定义在两肩法兰中点，x轴指向前方，y轴指向左方，z轴指向上方)
						// 3-全身式(末端、手臂、颈、腰以底盘坐标系为基坐标系，
						//         底盘坐标系定义在底盘中心，x轴指向前方，y轴指向左方，z轴指向上方)
						// 4-自定义式(末端、手臂、颈、腰以motion_config中指定的坐标系为基坐标系)
	// char toolType[16];		// 当前使用的工具类型	
	float realEffector[2][7]; // 工具末端实际值 x,y,z,w,qw,qy,qz， xyz:mm
	float expEffector[2][7];  // 工具末端期望值 x,y,z,w,qw,qy,qz
	float errorNeck[2];       // 颈部误差
	float errorLumbar[2];     // 腰部误差
	float errorChassis[2];    // 底盘误差
};
// 下发给mani数据结构体
struct maniCtrlStruct{
	short filtLevel;	// 滤波等级0~5，0最大滤波，>=5不滤波
	int useCoordinate;	// 控制坐标系，见maniInfoStruct.refCoordinate

	char armBasePosUsed[16];		// 手臂变换参考坐标系 控制用 body2shoulder的固定变换
	char armBasePosDisplay[16];	    // 参考坐标系 显示用
	char toolLocalPosUsed[16];		// 末端工具类型 控制用
	char toolLocalPosDisplay[16];	// 末端工具类型 显示用

	short armMode[2];	// 0无，2笛卡尔系，3关节轴控, 4非透传模式
	short neckMode;		// 0无，2笛卡尔系，3关节轴控
	short lumbarMode;	// 0无，2笛卡尔系，3关节轴控
	short chassisMode;	// 0无，2: 4T4D; 3:横移

	vec7f armCmd[2];	// 7维度 armMode=2: 法兰xyz+qwqxqyqz。 armMode=3: 轴控。
	vec6f armFM[2];		// 前馈，3力+3扭，armMode=2、3时生效
	vec2f neckCmd;		// neckDof, [rotate俯仰, spin转动]
	vec2f lumbarCmd;	// lumbarDof, [rotate俯仰, lift升降]
	vec2f effectorCmd;	// effectorDof, 废弃，不用
	vec2f armAngleCmd;	// 臂型角，预留接口，当前不使用
	vec3f chassisCmd;	// x,y,z，z为旋转角速度
};
struct chassisInfoStruct{
	int fbGear;		 // 档位: 6: 4T4D; 8:横移
	float fbXLinear;  // m/s
	float fbYLinear;  // m/s
	float fbZAngular; // rad/s
	bool fbChargeState;		 // 充电状态
	float fbRemainingCapacity;  // 电池剩余电量
	bool fbEStop;			 // 急停
};
struct chassisCtrlStruct{
	int cmdGear;		 // 档位: 6: 4T4D; 8:横移 
	float cmdXLinear;  // m/s
	float cmdYLinear;  // m/s
	float cmdZAngular; // rad/s
};
struct IoCtrlStruct {
	bool do_enable;
	int32_t do_index;	// 10路继电器控制输出，0～9对应继电器RLY1~RLY10
	int32_t do_value;	// 设置成1或0，1继电器闭合，0继电器断开
	bool go_enable;
	int32_t go_index;	// 目前只支持0
	int32_t go_value;	// 0: 停止， 1: 正转， 2: 反转， 3: 刹车
};
struct IoSenseStruct {
	bool di_values[10];
	bool do_values[10]; // 继电器输出状态
	uint8_t gi[5];	// 5路急停信号输入，1-急停信号产生 0-无急停信号产生
	uint8_t go[5];	// 电推杆控制IO输出状态
	float ai[7];	// 采样输入，[0]-通道1热电偶测温值，[1]-通道2热电偶测温值 [2]-PCB测温值，[3]-角度传感器输入，[4]-MOT_IS输入，[5]-光强传感器输入
	float ao[7];	// 预留
};
//=========================================
class dataCenterClass{
public:
	static dataCenterClass& instance();
	int drvNums;
	int armDof;//单臂
	int effectorDof;//单臂
	int lumbarDof;
	int neckDof;

	// 不连续数据结构，struct内部自定义shm分段接口，调用自身shm相关函数即可
	// 威龙拆分arm和joints，因为使用的是不同的驱动
	jntSensStruct jntSens;				// driver输出
	jntCtrlStruct jntCtrl;				// motion->driver
	armSensStruct armSens;				// armDriver输出
	armCtrlStruct armCtrl;				// motion->armDriver
	effectorSensStruct effectorSens;	// driver输出
	effectorCtrlStruct effectorCtrl;	// motion->driver
	driverCtrlStruct driverCtrl;		//
	imuStruct imu;						// driver输出
	maniInfoStruct maniInfo;			// motion输出
	maniCtrlStruct maniCtrl;			// system->motion
	chassisInfoStruct chassisInfo;		// driver输出
	chassisCtrlStruct chassisCtrl;		// motion->driver
	IoCtrlStruct ioCtrl;				// system->io
	IoSenseStruct ioSense;				// io输出

	// Compatibility fields for legacy arm/system nodes that still exchange
	// fixed-size arm/waist/gripper structs through shared memory.
	armStruct armIn{}, armOut{};
	waistStruct waistIn{}, waistOut{};
	gripperStruct gripperIn{}, gripperOut{};


	// 连续数据结构，shm直接搭配即可
	Mem::shareMemClass  shmImu,
						shmArmIn,
						shmArmOut,
						shmWaistIn,
						shmWaistOut,
						shmGripperIn,
						shmGripperOut,
						shmManiInfo,
						shmManiCtrl,
						shmChassisInfo,
						shmChassisCtrl,
						shmIoCtrl,
						shmIoSense;
private:
	dataCenterClass();
	dataCenterClass(const dataCenterClass&)=delete;
	dataCenterClass & operator=(const dataCenterClass&)=delete;
};

}//namespace
