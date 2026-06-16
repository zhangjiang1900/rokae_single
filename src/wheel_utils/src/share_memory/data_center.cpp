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
成员状态计数互相独立，但所需的交互的数据指向同一片内存。
=====================================================*/

#include "share_memory/data_center.h"

#include "loong_utility/iopack.h"
#include <ament_index_cpp/get_package_share_directory.hpp>

using namespace std;

namespace Data {
int shmBaseDataStruct::shmCreat(int& mark) {
  if (datas.size() != sizes.size()) {
    stringstream ss;
    ss << "data center内datas与sizes不匹配，添加shm目标mark=" << mark;
    throw runtime_error(ss.str());
    exit(-1);
  }
  dataSizePrivate = 0;
  for (auto& it : sizes) {
    dataSizePrivate += it;
  }
  shm.creat(mark, dataSizePrivate);
  return dataSizePrivate;
}
// =============================
	int jntSensStruct::init(int &mark, int jntNum){
		j.setZero(jntNum);
		w.setZero(jntNum);
		t.setZero(jntNum);
		c.setZero(jntNum);
		enable.setZero(jntNum);
		state.setZero(jntNum);
		errCode.setZero(jntNum);
		temperature.setZero(jntNum);

		datas.emplace_back(j.data());
		datas.emplace_back(w.data());
		datas.emplace_back(t.data());
		datas.emplace_back(c.data());
		datas.emplace_back(enable.data());
		datas.emplace_back(state.data());
		datas.emplace_back(errCode.data());
		datas.emplace_back(temperature.data());

		sizes.emplace_back(sizeof(j.value())*jntNum);
		sizes.emplace_back(sizeof(w.value())*jntNum);
		sizes.emplace_back(sizeof(t.value())*jntNum);
		sizes.emplace_back(sizeof(c.value())*jntNum);
		sizes.emplace_back(sizeof(enable.value())*jntNum);
		sizes.emplace_back(sizeof(state.value())*jntNum);
		sizes.emplace_back(sizeof(errCode.value())*jntNum);
		sizes.emplace_back(sizeof(temperature.value())*jntNum);
		return shmCreat(mark);
	}
	int jntCtrlStruct::init(int &mark, int jntNum){
		j.setZero(jntNum);
		w.setZero(jntNum);
		t.setZero(jntNum);
		kp.setZero(jntNum);
		kd.setZero(jntNum);
		maxTorFwd.setZero(jntNum);

		datas.emplace_back(j.data());
		datas.emplace_back(w.data());
		datas.emplace_back(t.data());
		datas.emplace_back(kp.data());
		datas.emplace_back(kd.data());
		datas.emplace_back(maxTorFwd.data());

		sizes.emplace_back(sizeof(j.value())*jntNum);
		sizes.emplace_back(sizeof(w.value())*jntNum);
		sizes.emplace_back(sizeof(t.value())*jntNum);
		sizes.emplace_back(sizeof(kp.value())*jntNum);
		sizes.emplace_back(sizeof(kd.value())*jntNum);
		sizes.emplace_back(sizeof(maxTorFwd.value())*jntNum);
		return shmCreat(mark);
	}
	int armSensStruct::init(int &mark,int armDof){
		j[0].setZero(armDof);
		j[1].setZero(armDof);
		w[0].setZero(armDof);
		w[1].setZero(armDof);
		t[0].setZero(armDof);
		t[1].setZero(armDof);
		enable[0].setZero(armDof);
		enable[1].setZero(armDof);
		state[0].setZero(armDof);
		state[1].setZero(armDof);
		errCode[0].setZero(armDof);
		errCode[1].setZero(armDof);
		temperature[0].setZero(armDof);
		temperature[1].setZero(armDof);

		datas.emplace_back(j[0].data());
		datas.emplace_back(j[1].data());
		datas.emplace_back(w[0].data());
		datas.emplace_back(w[1].data());
		datas.emplace_back(t[0].data());
		datas.emplace_back(t[1].data());
		datas.emplace_back(enable[0].data());
		datas.emplace_back(enable[1].data());
		datas.emplace_back(state[0].data());
		datas.emplace_back(state[1].data());
		datas.emplace_back(errCode[0].data());
		datas.emplace_back(errCode[1].data());
		datas.emplace_back(temperature[0].data());
		datas.emplace_back(temperature[1].data());

		sizes.emplace_back(sizeof(j[0].value())*(armDof));
		sizes.emplace_back(sizeof(j[1].value())*(armDof));
		sizes.emplace_back(sizeof(w[0].value())*(armDof));
		sizes.emplace_back(sizeof(w[1].value())*(armDof));
		sizes.emplace_back(sizeof(t[0].value())*(armDof));
		sizes.emplace_back(sizeof(t[1].value())*(armDof));
		sizes.emplace_back(sizeof(enable[0].value())*(armDof));
		sizes.emplace_back(sizeof(enable[1].value())*(armDof));
		sizes.emplace_back(sizeof(state[0].value())*(armDof));
		sizes.emplace_back(sizeof(state[1].value())*(armDof));
		sizes.emplace_back(sizeof(errCode[0].value())*(armDof));
		sizes.emplace_back(sizeof(errCode[1].value())*(armDof));
		sizes.emplace_back(sizeof(temperature[0].value())*(armDof));
		sizes.emplace_back(sizeof(temperature[1].value())*(armDof));
		return shmCreat(mark);
	}
	int armCtrlStruct::init(int &mark, int armDof){
		j[0].setZero(armDof);
		j[1].setZero(armDof);
		w[0].setZero(armDof);
		w[1].setZero(armDof);
		t[0].setZero(armDof);
		t[1].setZero(armDof);
		kp[0].setZero(armDof);
		kp[1].setZero(armDof);
		kd[0].setZero(armDof);
		kd[1].setZero(armDof);
		maxTorFwd[0].setZero(armDof);
		maxTorFwd[1].setZero(armDof);

		datas.emplace_back(j[0].data());
		datas.emplace_back(j[1].data());
		datas.emplace_back(w[0].data());
		datas.emplace_back(w[1].data());
		datas.emplace_back(t[0].data());
		datas.emplace_back(t[1].data());
		datas.emplace_back(kp[0].data());
		datas.emplace_back(kp[1].data());
		datas.emplace_back(kd[0].data());
		datas.emplace_back(kd[1].data());
		datas.emplace_back(maxTorFwd[0].data());
		datas.emplace_back(maxTorFwd[1].data());

		sizes.emplace_back(sizeof(j[0].value())*(armDof));
		sizes.emplace_back(sizeof(j[1].value())*(armDof));
		sizes.emplace_back(sizeof(w[0].value())*(armDof));
		sizes.emplace_back(sizeof(w[1].value())*(armDof));
		sizes.emplace_back(sizeof(t[0].value())*(armDof));
		sizes.emplace_back(sizeof(t[1].value())*(armDof));
		sizes.emplace_back(sizeof(kp[0].value())*(armDof));
		sizes.emplace_back(sizeof(kp[1].value())*(armDof));
		sizes.emplace_back(sizeof(kd[0].value())*(armDof));
		sizes.emplace_back(sizeof(kd[1].value())*(armDof));
		sizes.emplace_back(sizeof(maxTorFwd[0].value())*(armDof));
		sizes.emplace_back(sizeof(maxTorFwd[1].value())*(armDof));
		return shmCreat(mark);
	}
	int effectorSensStruct::init(int &mark, int effectorDof){//双手区分
		j[0].setZero(effectorDof);
		j[1].setZero(effectorDof);
		w[0].setZero(effectorDof);
		w[1].setZero(effectorDof);

		datas.emplace_back(j[0].data());
		datas.emplace_back(j[1].data());
		datas.emplace_back(w[0].data());
		datas.emplace_back(w[1].data());

		sizes.emplace_back(sizeof(j[0].value())*(effectorDof));
		sizes.emplace_back(sizeof(j[1].value())*(effectorDof));
		sizes.emplace_back(sizeof(w[0].value())*(effectorDof));
		sizes.emplace_back(sizeof(w[1].value())*(effectorDof));
		return shmCreat(mark);
	}
	int effectorCtrlStruct::init(int &mark, int effectorDof){//双手区分
		j[0].setZero(effectorDof);
		j[1].setZero(effectorDof);
		w[0].setZero(effectorDof);
		w[1].setZero(effectorDof);

		datas.emplace_back(j[0].data());
		datas.emplace_back(j[1].data());
		datas.emplace_back(w[0].data());
		datas.emplace_back(w[1].data());

		sizes.emplace_back(sizeof(j[0].value())*(effectorDof));
		sizes.emplace_back(sizeof(j[1].value()) * (effectorDof));
		sizes.emplace_back(sizeof(w[0].value())*(effectorDof));
		sizes.emplace_back(sizeof(w[1].value()) * (effectorDof));
		return shmCreat(mark);
	}
	int driverCtrlStruct::init(int &mark,int armDof, int jntNum, int effectorDof){
		arm_enable[0].setZero(armDof);
		arm_enable[1].setZero(armDof);
		arm_mode[0].setZero(armDof);
		arm_mode[1].setZero(armDof);
		jnt_enable.setZero(jntNum);
		jnt_mode.setZero(jntNum);
		effector_enable[0].setZero(effectorDof);
		effector_enable[1].setZero(effectorDof);
		effector_mode[0].setZero(effectorDof);
		effector_mode[1].setZero(effectorDof);

		datas.emplace_back(arm_enable[0].data());
		datas.emplace_back(arm_enable[1].data());
		datas.emplace_back(arm_mode[0].data());
		datas.emplace_back(arm_mode[1].data());
		datas.emplace_back(jnt_enable.data());
		datas.emplace_back(jnt_mode.data());
		datas.emplace_back(effector_enable[0].data());
		datas.emplace_back(effector_enable[1].data());
		datas.emplace_back(effector_mode[0].data());
		datas.emplace_back(effector_mode[1].data());

		sizes.emplace_back(sizeof(arm_enable[0].value()) * armDof);
		sizes.emplace_back(sizeof(arm_enable[1].value()) * armDof);
		sizes.emplace_back(sizeof(arm_mode[0].value()) * armDof);
		sizes.emplace_back(sizeof(arm_mode[1].value()) * armDof);
		sizes.emplace_back(sizeof(jnt_enable.value()) * jntNum);
		sizes.emplace_back(sizeof(jnt_mode.value()) * jntNum);
		sizes.emplace_back(sizeof(effector_enable[0].value()) * effectorDof);
		sizes.emplace_back(sizeof(effector_enable[1].value()) * effectorDof);
		sizes.emplace_back(sizeof(effector_mode[0].value()) * effectorDof);
		sizes.emplace_back(sizeof(effector_mode[1].value()) * effectorDof);
		return shmCreat(mark);
	}

// =================================================
	dataCenterClass::dataCenterClass(){
		std::string driverIniPath = ament_index_cpp::get_package_share_directory("wheel_utils") + "/config/driver.ini";
		Ini::iniClass iniDrv(driverIniPath);
		neckDof=iniDrv["neckDof"];
		lumbarDof=iniDrv["lumbarDof"];
		armDof=iniDrv["armDof"];
		effectorDof=iniDrv["effectorDof"];

		int mark=2178;//随机初值，减小和其他程序冲突
		jntSens.init(mark, neckDof +lumbarDof);
		jntCtrl.init(mark, neckDof +lumbarDof);
		armSens.init(mark, armDof);
		armCtrl.init(mark, armDof);
		effectorSens.init(mark, effectorDof);
		effectorCtrl.init(mark, effectorDof);
		driverCtrl.init(mark, armDof, neckDof +lumbarDof, effectorDof);

		shmImu.creat(mark, sizeof(imuStruct));
		shmChassisInfo.creat(mark, sizeof(chassisInfoStruct));
		shmChassisCtrl.creat(mark, sizeof(chassisCtrlStruct));
		shmManiInfo.creat(mark, sizeof(maniInfoStruct));
		shmManiCtrl.creat(mark, sizeof(maniCtrlStruct));
		shmIoCtrl.creat(mark, sizeof(IoCtrlStruct));
		shmIoSense.creat(mark, sizeof(IoSenseStruct));

		// Legacy compatibility segments for the current arm/system nodes.
		// Keep them on keys after the newer wheel_utils layout so we don't
		// collide with older 2178+ simple-layout segments and trigger
		// shmget(..., size, IPC_CREAT) EINVAL due to size mismatch.
		shmArmIn.creat(mark, sizeof(armStruct));
		shmArmOut.creat(mark, sizeof(armStruct));
		shmWaistIn.creat(mark, sizeof(waistStruct));
		shmWaistOut.creat(mark, sizeof(waistStruct));
		shmGripperIn.creat(mark, sizeof(gripperStruct));
		shmGripperOut.creat(mark, sizeof(gripperStruct));
	}
	dataCenterClass& dataCenterClass::instance(){
		static dataCenterClass singtn;
		return singtn;
	}
}//namespace
