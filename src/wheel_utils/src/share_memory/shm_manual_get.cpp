#include "share_memory/data_center.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <type_traits>

namespace {

template <typename Derived>
void print_matrix(const std::string& name, const Eigen::MatrixBase<Derived>& v) {
    std::cout << name << ": [";
    for (int i = 0; i < v.size(); ++i) {
        if (i != 0) {
            std::cout << ", ";
        }
        std::cout << v[i];
    }
    std::cout << "]" << std::endl;
}

// void print_array8(const std::string& name, const float values[2][8]) {
//     std::cout << name << ":" << std::endl;
//     for (int bank = 0; bank < 2; ++bank) {
//         std::cout << "  [" << bank << "] [";
//         for (int i = 0; i < 8; ++i) {
//             if (i != 0) {
//                 std::cout << ", ";
//             }
//             std::cout << values[bank][i];
//         }
//         std::cout << "]" << std::endl;
//     }
// }

void print_array7(const std::string& name, const float values[2][7]) {
    std::cout << name << ":" << std::endl;
    for (int bank = 0; bank < 2; ++bank) {
        std::cout << "  [" << bank << "] [";
        for (int i = 0; i < 7; ++i) {
            if (i != 0) {
                std::cout << ", ";
            }
            std::cout << values[bank][i];
        }
        std::cout << "]" << std::endl;
    }
}

template <typename T, std::size_t N>
void print_array(const std::string& name, const T (&values)[N]) {
    std::cout << name << ": [";
    for (std::size_t i = 0; i < N; ++i) {
        if (i != 0) {
            std::cout << ", ";
        }
        if constexpr (std::is_same_v<T, bool>) {
            std::cout << std::boolalpha << values[i];
        } else if constexpr (std::is_same_v<T, uint8_t>) {
            std::cout << static_cast<int>(values[i]);
        } else {
            std::cout << values[i];
        }
    }
    if constexpr (std::is_same_v<T, bool>) {
        std::cout << std::noboolalpha;
    }
    std::cout << "]" << std::endl;
}

void print_jnt_sens(const Data::jntSensStruct& data) {
    std::cout << "jntSens" << std::endl;
    print_matrix("  j", data.j);
    print_matrix("  w", data.w);
    print_matrix("  t", data.t);
    print_matrix("  c", data.c);
    print_matrix("  enable", data.enable);
    print_matrix("  state", data.state);
    print_matrix("  errCode", data.errCode);
    print_matrix("  temperature", data.temperature);
}

void print_jnt_ctrl(const Data::jntCtrlStruct& data) {
    std::cout << "jntCtrl" << std::endl;
    print_matrix("  j", data.j);
    print_matrix("  w", data.w);
    print_matrix("  t", data.t);
    print_matrix("  kp", data.kp);
    print_matrix("  kd", data.kd);
    print_matrix("  maxTorFwd", data.maxTorFwd);
}

void print_arm_sens(const Data::armSensStruct& data) {
    std::cout << "armSens" << std::endl;
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  j[" + std::to_string(bank) + "]", data.j[bank]);
        print_matrix("  w[" + std::to_string(bank) + "]", data.w[bank]);
        print_matrix("  t[" + std::to_string(bank) + "]", data.t[bank]);
        print_matrix("  enable[" + std::to_string(bank) + "]", data.enable[bank]);
        print_matrix("  state[" + std::to_string(bank) + "]", data.state[bank]);
        print_matrix("  errCode[" + std::to_string(bank) + "]", data.errCode[bank]);
        print_matrix("  temperature[" + std::to_string(bank) + "]", data.temperature[bank]);
    }
}

void print_arm_ctrl(const Data::armCtrlStruct& data) {
    std::cout << "armCtrl" << std::endl;
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  j[" + std::to_string(bank) + "]", data.j[bank]);
        print_matrix("  w[" + std::to_string(bank) + "]", data.w[bank]);
        print_matrix("  t[" + std::to_string(bank) + "]", data.t[bank]);
        print_matrix("  kp[" + std::to_string(bank) + "]", data.kp[bank]);
        print_matrix("  kd[" + std::to_string(bank) + "]", data.kd[bank]);
        print_matrix("  maxTorFwd[" + std::to_string(bank) + "]", data.maxTorFwd[bank]);
    }
}

void print_effector_sens(const Data::effectorSensStruct& data) {
    std::cout << "effectorSens" << std::endl;
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  j[" + std::to_string(bank) + "]", data.j[bank]);
        print_matrix("  w[" + std::to_string(bank) + "]", data.w[bank]);
    }
}

void print_effector_ctrl(const Data::effectorCtrlStruct& data) {
    std::cout << "effectorCtrl" << std::endl;
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  j[" + std::to_string(bank) + "]", data.j[bank]);
        print_matrix("  w[" + std::to_string(bank) + "]", data.w[bank]);
    }
}

void print_driver_ctrl(const Data::driverCtrlStruct& data) {
    std::cout << "driverCtrl" << std::endl;
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  arm_enable[" + std::to_string(bank) + "]", data.arm_enable[bank]);
    }
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  arm_mode[" + std::to_string(bank) + "]", data.arm_mode[bank]);
    }
    print_matrix("  jnt_enable", data.jnt_enable);
    print_matrix("  jnt_mode", data.jnt_mode);
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  effector_enable[" + std::to_string(bank) + "]", data.effector_enable[bank]);
    }
    for (int bank = 0; bank < 2; ++bank) {
        print_matrix("  effector_mode[" + std::to_string(bank) + "]", data.effector_mode[bank]);
    }
}

void print_imu(const Data::imuStruct& data) {
    std::cout << "shmImu" << std::endl;
    print_matrix("  rpy", data.rpy);
    print_matrix("  gyr", data.gyr);
    print_matrix("  acc", data.acc);
}

void print_chassis_info(const Data::chassisInfoStruct& data) {
    std::cout << "shmChassisInfo" << std::endl;
    std::cout << "  fbGear: " << data.fbGear << std::endl;
    std::cout << "  fbXLinear: " << data.fbXLinear << std::endl;
    std::cout << "  fbYLinear: " << data.fbYLinear << std::endl;
    std::cout << "  fbZAngular: " << data.fbZAngular << std::endl;
    std::cout << "  fbChargeState: " << data.fbChargeState << std::endl;
    std::cout << "  fbRemainingCapacity: " << data.fbRemainingCapacity << std::endl;
    std::cout << "  fbEStop: " << data.fbEStop << std::endl;
}

void print_chassis_ctrl(const Data::chassisCtrlStruct& data) {
    std::cout << "shmChassisCtrl" << std::endl;
    std::cout << "  cmdGear: " << data.cmdGear << std::endl;
    std::cout << "  cmdXLinear: " << data.cmdXLinear << std::endl;
    std::cout << "  cmdYLinear: " << data.cmdYLinear << std::endl;
    std::cout << "  cmdZAngular: " << data.cmdZAngular << std::endl;
}

void print_io_ctrl(const Data::IoCtrlStruct& data) {
    std::cout << "shmIoCtrl" << std::endl;
    std::cout << "  do_enable: " << data.do_enable << std::endl;
    std::cout << "  do_index: " << data.do_index << std::endl;
    std::cout << "  do_value: " << data.do_value << std::endl;
    std::cout << "  go_enable: " << data.go_enable << std::endl;
    std::cout << "  go_index: " << data.go_index << std::endl;
    std::cout << "  go_value: " << data.go_value << std::endl;
}

void print_io_sense(const Data::IoSenseStruct& data) {
    std::cout << "shmIoSense" << std::endl;
    print_array("  di_values", data.di_values);
    print_array("  do_values", data.do_values);
    print_array("  gi", data.gi);
    print_array("  go", data.go);
    print_array("  ai", data.ai);
    print_array("  ao", data.ao);
}

void print_mani_info(const Data::maniInfoStruct& data) {
    std::cout << "shmManiInfo" << std::endl;
    std::cout << "  planKey: " << data.planKey << std::endl;
    std::cout << "  planName: " << data.planName << std::endl;
    std::cout << "  state: [" << data.state[0] << ", " << data.state[1] << "]"
                        << std::endl;
    std::cout << "  refCoordinate: " << data.refCoordinate << std::endl;
    print_array7("  realEffector", data.realEffector);
    print_array7("  expEffector", data.expEffector);
    std::cout << "  errorNeck: [" << data.errorNeck[0] << ", " << data.errorNeck[1]
                        << "]" << std::endl;
    std::cout << "  errorLumbar: [" << data.errorLumbar[0] << ", " << data.errorLumbar[1]
                        << "]" << std::endl;
    std::cout << "  errorChassis: [" << data.errorChassis[0] << ", " << data.errorChassis[1]
                        << "]" << std::endl;
}

void print_mani_ctrl(const Data::maniCtrlStruct& data) {
    std::cout << "shmManiCtrl" << std::endl;
    std::cout << "  filtLevel: " << data.filtLevel << std::endl;
    std::cout << "  useCoordinate: " << data.useCoordinate << std::endl;
    std::cout << "  armBasePosUsed: " << data.armBasePosUsed << std::endl;
    std::cout << "  armBasePosDisplay: " << data.armBasePosDisplay << std::endl;
    std::cout << "  toolLocalPosUsed: " << data.toolLocalPosUsed << std::endl;
    std::cout << "  toolLocalPosDisplay: " << data.toolLocalPosDisplay << std::endl;
    std::cout << "  armMode: [" << data.armMode[0] << ", " << data.armMode[1]
                        << "]" << std::endl;
    std::cout << "  neckMode: " << data.neckMode << std::endl;
    std::cout << "  lumbarMode: " << data.lumbarMode << std::endl;
    std::cout << "  chassisMode: " << data.chassisMode << std::endl;
    print_matrix("  armCmd[0]", data.armCmd[0]);
    print_matrix("  armCmd[1]", data.armCmd[1]);
    print_matrix("  armFM[0]", data.armFM[0]);
    print_matrix("  armFM[1]", data.armFM[1]);
    print_matrix("  neckCmd", data.neckCmd);
    print_matrix("  lumbarCmd", data.lumbarCmd);
    print_matrix("  effectorCmd", data.effectorCmd);
    print_matrix("  armAngleCmd", data.armAngleCmd);
    print_matrix("  chassisCmd", data.chassisCmd);
}

}  // namespace

int main() {

    // TODO(min.wu): 这里建议不要用int，用uint_32t这种，方便移植
    std::cout << "sizeof(float) = " << sizeof(float) << std::endl;  // 4
    std::cout << "sizeof(int) = " << sizeof(int) << std::endl;  // 4
    std::cout << "sizeof(short) = " << sizeof(short) << std::endl;  // 2
    std::cout << "sizeof(bool) = " << sizeof(bool) << std::endl;  // 1
    std::cout << "sizeof(int32_t) = " << sizeof(int32_t) << std::endl;  // 4
    std::cout << "sizeof(uint8_t) = " << sizeof(uint8_t) << std::endl;  // 1
    std::cout << "sizeof(jntCtrlStruct) = " << sizeof(Data::jntCtrlStruct) << std::endl; // 168
    std::cout << "sizeof(driverCtrlStruct) = " << sizeof(Data::driverCtrlStruct) << std::endl; // 200
    std::cout << "sizeof(imuStruct) = " << sizeof(Data::imuStruct) << std::endl; // 36
    std::cout << "sizeof(chassisInfoStruct) = " << sizeof(Data::chassisInfoStruct) << std::endl; // 28
    std::cout << offsetof(Data::chassisInfoStruct, fbGear) << std::endl; // 0
    std::cout << offsetof(Data::chassisInfoStruct, fbXLinear) << std::endl; // 4
    std::cout << offsetof(Data::chassisInfoStruct, fbYLinear) << std::endl; // 8
    std::cout << offsetof(Data::chassisInfoStruct, fbZAngular) << std::endl; // 12
    std::cout << offsetof(Data::chassisInfoStruct, fbChargeState) << std::endl; // 16
    std::cout << offsetof(Data::chassisInfoStruct, fbRemainingCapacity) << std::endl; // 20
    std::cout << offsetof(Data::chassisInfoStruct, fbEStop) << std::endl; // 24
    std::cout << "---" << std::endl;
    std::cout << "sizeof(chassisCtrlStruct) = " << sizeof(Data::chassisCtrlStruct) << std::endl; // 16
    std::cout << "sizeof(IoCtrlStruct) = " << sizeof(Data::IoCtrlStruct) << std::endl; // 24
    std::cout << offsetof(Data::IoCtrlStruct, do_enable) << std::endl; // 0
    std::cout << offsetof(Data::IoCtrlStruct, do_index) << std::endl; // 4
    std::cout << offsetof(Data::IoCtrlStruct, do_value) << std::endl; // 8
    std::cout << offsetof(Data::IoCtrlStruct, go_enable) << std::endl; // 12
    std::cout << offsetof(Data::IoCtrlStruct, go_index) << std::endl; // 16
    std::cout << offsetof(Data::IoCtrlStruct, go_value) << std::endl; // 20
    std::cout << "sizeof(IoSenseStruct) = " << sizeof(Data::IoSenseStruct) << std::endl; // 88
    std::cout << offsetof(Data::IoSenseStruct, di_values) << std::endl; // 0
    std::cout << offsetof(Data::IoSenseStruct, do_values) << std::endl; // 10
    std::cout << offsetof(Data::IoSenseStruct, gi) << std::endl; // 20
    std::cout << offsetof(Data::IoSenseStruct, go) << std::endl; // 25
    std::cout << offsetof(Data::IoSenseStruct, ai) << std::endl; // 32
    std::cout << offsetof(Data::IoSenseStruct, ao) << std::endl; // 60
    std::cout << "---" << std::endl;
    // NOTE: 这里有内存对齐情况要处理，基本出现在(奇数个)short和int等切换的地方
    std::cout << "sizeof(maniCtrlStruct) = " << sizeof(Data::maniCtrlStruct) << std::endl; // 232
    std::cout << offsetof(Data::maniCtrlStruct, filtLevel) << std::endl; // 0
    std::cout << offsetof(Data::maniCtrlStruct, useCoordinate) << std::endl; // 4
    std::cout << offsetof(Data::maniCtrlStruct, armBasePosUsed) << std::endl; // 8
    std::cout << offsetof(Data::maniCtrlStruct, armBasePosDisplay) << std::endl; // 24
    std::cout << offsetof(Data::maniCtrlStruct, toolLocalPosUsed) << std::endl; // 40
    std::cout << offsetof(Data::maniCtrlStruct, toolLocalPosDisplay) << std::endl; // 56 
    std::cout << offsetof(Data::maniCtrlStruct, armMode) << std::endl; // 72
    std::cout << offsetof(Data::maniCtrlStruct, neckMode) << std::endl; // 76
    std::cout << offsetof(Data::maniCtrlStruct, lumbarMode) << std::endl; // 78
    std::cout << offsetof(Data::maniCtrlStruct, chassisMode) << std::endl; // 80
    std::cout << offsetof(Data::maniCtrlStruct, armCmd) << std::endl; // 84
    std::cout << offsetof(Data::maniCtrlStruct, armFM) << std::endl; // 140
    std::cout << offsetof(Data::maniCtrlStruct, neckCmd) << std::endl; // 188
    std::cout << offsetof(Data::maniCtrlStruct, lumbarCmd) << std::endl; // 196
    std::cout << offsetof(Data::maniCtrlStruct, effectorCmd) << std::endl; // 204
    std::cout << offsetof(Data::maniCtrlStruct, armAngleCmd) << std::endl; // 212
    std::cout << offsetof(Data::maniCtrlStruct, chassisCmd) << std::endl; // 220
    std::cout << "---" << std::endl;
    std::cout << "sizeof(maniInfoStruct) = " << sizeof(Data::maniInfoStruct) << std::endl; // 164
    std::cout << offsetof(Data::maniInfoStruct, planKey) << std::endl; // 0
    std::cout << offsetof(Data::maniInfoStruct, planName) << std::endl; // 4
    std::cout << offsetof(Data::maniInfoStruct, state) << std::endl; // 20
    std::cout << offsetof(Data::maniInfoStruct, refCoordinate) << std::endl; // 24
    std::cout << offsetof(Data::maniInfoStruct, realEffector) << std::endl; // 28
    std::cout << offsetof(Data::maniInfoStruct, expEffector) << std::endl; // 84
    std::cout << offsetof(Data::maniInfoStruct, errorNeck) << std::endl; // 140
    std::cout << offsetof(Data::maniInfoStruct, errorLumbar) << std::endl; // 148
    std::cout << offsetof(Data::maniInfoStruct, errorChassis) << std::endl; // 156
    std::cout << "---" << std::endl;
    std::cout << "sizeof(effectorCtrlStruct) = " << sizeof(Data::effectorCtrlStruct) << std::endl; //
    std::cout << "---" << std::endl;
    std::cout << "sizeof(driverCtrlStruct) = " << sizeof(Data::driverCtrlStruct) << std::endl; // 232
    std::cout << "---" << std::endl;


    Data::dataCenterClass& dc = Data::dataCenterClass::instance();

    dc.jntSens.getFromShm(true);
    dc.jntCtrl.getFromShm(true);
    dc.armSens.getFromShm(true);
    dc.armCtrl.getFromShm(true);
    dc.effectorSens.getFromShm(true);
    dc.effectorCtrl.getFromShm(true);
    dc.driverCtrl.getFromShm(true);
    dc.shmImu.get(&dc.imu, true);
    dc.shmChassisInfo.get(&dc.chassisInfo, true);
    dc.shmChassisCtrl.get(&dc.chassisCtrl, true);
    dc.shmIoCtrl.get(&dc.ioCtrl, true);
    dc.shmIoSense.get(&dc.ioSense, true);
    dc.shmManiInfo.get(&dc.maniInfo, true);
    dc.shmManiCtrl.get(&dc.maniCtrl, true);

    print_jnt_sens(dc.jntSens);
    print_jnt_ctrl(dc.jntCtrl);
    print_arm_sens(dc.armSens);
    print_arm_ctrl(dc.armCtrl);
    print_effector_sens(dc.effectorSens);
    print_effector_ctrl(dc.effectorCtrl);
    print_driver_ctrl(dc.driverCtrl);
    print_imu(dc.imu);
    print_chassis_info(dc.chassisInfo);
    print_chassis_ctrl(dc.chassisCtrl);
    print_io_ctrl(dc.ioCtrl);
    print_io_sense(dc.ioSense);
    print_mani_info(dc.maniInfo);
    print_mani_ctrl(dc.maniCtrl);

    return 0;
}
