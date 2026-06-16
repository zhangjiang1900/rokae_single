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
关节顺序：左臂7*2 头2 腰2 左右手指1*2
原点：urdf原点
=====================================================*/
#pragma once
#include "loong_utility/eigen.h"

namespace Nabo
{
	using namespace std;
	//==传入组====
	struct cmdStruct
	{
		int key = -1; //-1=掉线，0=未更新，>0=按键值
		float vx, vy, wz, zOff;
		int naviTap = -1; //-1：不导航，0：导航不踏步，1：导航踏步
	};

	struct maniCtrlStruct
	{
		short filtLevel = 0; // 滤波等级0~5，0最大滤波，>=5不滤波
		short armMode=3;	  // 0无，1回正，2下肢命令透传，3关节轴控，4笛卡尔身体系
		short fingerMode; // 0无，1回正，2下肢命令透传，3关节轴控，4伸直
		short neckMode;	  // 0无，1回正，2下肢命令透传，3关节轴控，4导航随动，5看左手，6看右手，7看双手中间
		short lumbarMode; // 0无，1回正，2下肢命令透传，3关节轴控，4姿态控制
		vecXf armCmd[2];	// armMode=2: xyz+rpy+臂型角。armMode=3: 轴控。至少6维，至多armDof
		vec6f armFM[2];		// 前馈，3力+3扭，armMode=2、3时生效
		vecXf fingerCmd[2]; // fingerDof
		vecXf neckCmd;		// neckDof
		vecXf lumbarCmd;	// lumbarDof
		void init(int armDof, int fingerDofLeft, int fingerDofRight, int neckDof, int lumbarDof)
		{
			armCmd[0].setZero(max(6, armDof));
			armCmd[1].setZero(max(6, armDof));
			armCmd[0] << 2.131407, -1.278819, -1.725697, -1.735625, 0.269077, -0.418919, 1.107209;
			armCmd[1] << -2.132268, -1.247601, 1.681080, -1.717928, -0.115959, 0.436891, -1.021990;
			fingerCmd[0].setZero(fingerDofLeft);
			fingerCmd[1].setZero(fingerDofRight);
			neckCmd.setZero(neckDof);
			lumbarCmd.setZero(lumbarDof);
		}
	};

	struct sensorStruct
	{
		int cnt;
		vec3f rpy, gyr, acc;
		vecXf j, w, t;
		vecXs state;
		vecXf fingerJ[2], fingerW[2], fingerT[2];
		void init(int jntNum, int fingerDofLeft, int fingerDofRight)
		{
			j.setZero(jntNum);
			w.setZero(jntNum);
			t.setZero(jntNum);
			state.setZero(jntNum);
			fingerJ[0].setZero(fingerDofLeft);
			fingerJ[1].setZero(fingerDofRight);
			fingerW[0].setZero(fingerDofLeft);
			fingerW[1].setZero(fingerDofRight);
			fingerT[0].setZero(fingerDofLeft);
			fingerT[1].setZero(fingerDofRight);
		}
	};
	//==传出组=====
	struct ctrlStruct
	{
		bool enFlag = 0;
		bool inCharge = 1;
		vecXf j, w, t;
		vecXf fingerJ[2], fingerW[2], fingerT[2];
		void init(int jntNum, int fingerDofLeft, int fingerDofRight)
		{
			j.setZero(jntNum);
			w.setZero(jntNum);
			t.setZero(jntNum);
			fingerJ[0].setZero(fingerDofLeft);
			fingerJ[1].setZero(fingerDofRight);
			fingerW[0].setZero(fingerDofLeft);
			fingerW[1].setZero(fingerDofRight);
			fingerT[0].setZero(fingerDofLeft);
			fingerT[1].setZero(fingerDofRight);
		}
	};
	struct paramStruct
	{
		vecXf kp, kd, maxTorFwd;
		float fingerMaxT;
		void init(int jntNum)
		{
			kp.setZero(jntNum);
			kd.setZero(jntNum);
			maxTorFwd.setZero(jntNum);
		}
	};
	struct infoStruct
	{
		int planKey;										 // 当前所在plan之key
		char planName[16];									 // 当前所在plan之name
		short state[2];										 // 运行状态，任务状态
		vec6f actTipPRpy2B[2], actTipVW2B[2], actTipFM2B[2]; // 实际末端(tip)的pos、rpy to B系(body)； vel、omega； force、moment
		vec6f tgtTipPRpy2B[2], tgtTipVW2B[2], tgtTipFM2B[2]; // 目标末端(tip)的pos、rpy to B系(body)； vel、omega； force、moment
	};

	//==透传结构========================================
	struct appStruct
	{
		// data不是每个plan都会用，自定义数据流，直接透传，用户自己解析。data字段务必添加特有验证信息，以免不同用户误用
		int dataLen = 0;
		char data[256]{};
	};

	//==最终封装=========================================
	struct inputStruct
	{
		cmdStruct cmd;
		maniCtrlStruct maniCtrl;
		sensorStruct sens;
		appStruct app;
	};
	struct outputStruct
	{
		ctrlStruct ctrl;
		paramStruct param;
		infoStruct info;
		appStruct app;
	};

} // namespace