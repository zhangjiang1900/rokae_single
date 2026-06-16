#include "share_memory/data_center.h"

#include <atomic>
#include <bitset>
#include <csignal>
#include <cstring>
#include <chrono>
#include <iostream>
#include <thread>

namespace {

std::atomic<bool> g_keep_running{true};

void handle_signal(int signal_number) {
    if (signal_number == SIGINT) {
        g_keep_running = false;
    }
}

void fill_float_vec(vecXf& vec, float start) {
    for (int i = 0; i < vec.size(); ++i) {
        vec[i] = start + 0.1f * static_cast<float>(i);
    }
}

void fill_short_vec(vecXs& vec, short start) {
    for (int i = 0; i < vec.size(); ++i) {
        vec[i] = static_cast<short>(start + i);
    }
}

void fill_jnt_sens(Data::jntSensStruct& data) {
    fill_float_vec(data.j, 1.0f);
    fill_float_vec(data.w, 11.0f);
    fill_float_vec(data.t, 21.0f);
    fill_float_vec(data.c, 31.0f);
    fill_short_vec(data.enable, 32);
    fill_short_vec(data.state, 41);
    fill_short_vec(data.errCode, 51);
    fill_short_vec(data.temperature, 61);
}

void fill_jnt_ctrl(Data::jntCtrlStruct& data) {
    fill_float_vec(data.j, 101.0f);
    fill_float_vec(data.w, 111.0f);
    fill_float_vec(data.t, 121.0f);
    fill_float_vec(data.kp, 131.0f);
    fill_float_vec(data.kd, 141.0f);
    fill_float_vec(data.maxTorFwd, 151.0f);
}

void fill_arm_sens(Data::armSensStruct& data) {
    for (int bank = 0; bank < 2; ++bank) {
        const float base = 200.0f + 100.0f * static_cast<float>(bank);
        fill_float_vec(data.j[bank], base + 1.0f);
        fill_float_vec(data.w[bank], base + 11.0f);
        fill_float_vec(data.t[bank], base + 21.0f);
        fill_short_vec(data.enable[bank], static_cast<short>(base + 31.0f));
        fill_short_vec(data.state[bank], static_cast<short>(base + 41.0f));
        fill_short_vec(data.errCode[bank], static_cast<short>(base + 51.0f));
        fill_short_vec(
            data.temperature[bank],
            static_cast<short>(base + 61.0f)
        );
    }
}

void fill_arm_ctrl(Data::armCtrlStruct& data) {
    for (int bank = 0; bank < 2; ++bank) {
        const float base = 400.0f + 100.0f * static_cast<float>(bank);
        fill_float_vec(data.j[bank], base + 1.0f);
        fill_float_vec(data.w[bank], base + 11.0f);
        fill_float_vec(data.t[bank], base + 21.0f);
        fill_float_vec(data.kp[bank], base + 31.0f);
        fill_float_vec(data.kd[bank], base + 41.0f);
        fill_float_vec(data.maxTorFwd[bank], base + 51.0f);
    }
}

void fill_effector_sens(Data::effectorSensStruct& data) {
    for (int bank = 0; bank < 2; ++bank) {
        const float base = 600.0f + 100.0f * static_cast<float>(bank);
        fill_float_vec(data.j[bank], base + 1.0f);
        fill_float_vec(data.w[bank], base + 11.0f);
    }
}

void fill_effector_ctrl(Data::effectorCtrlStruct& data) {
    for (int bank = 0; bank < 2; ++bank) {
        const float base = 800.0f + 100.0f * static_cast<float>(bank);
        fill_float_vec(data.j[bank], base + 1.0f);
        fill_float_vec(data.w[bank], base + 11.0f);
    }
}

void fill_driver_ctrl(Data::driverCtrlStruct& data) {
    for (int bank = 0; bank < 2; ++bank) {
        for (int i = 0; i < data.arm_enable[bank].size(); ++i) {
            data.arm_enable[bank][i] = static_cast<short>(bank * 10 + i);
            data.arm_mode[bank][i] = static_cast<short>(20 + bank * 10 + i);
        }

        for (int i = 0; i < data.effector_enable[bank].size(); ++i) {
            data.effector_enable[bank][i] = static_cast<short>(40 + bank * 10 + i);
            data.effector_mode[bank][i] = static_cast<short>(60 + bank * 10 + i);
        }
    }

    for (int i = 0; i < data.jnt_enable.size(); ++i) {
        data.jnt_enable[i] = static_cast<short>(80 + i);
        data.jnt_mode[i] = static_cast<short>(90 + i);
    }
}

void fill_imu(Data::imuStruct& data) {
    data.rpy << 1001.0f, 1001.1f, 1001.2f;
    data.gyr << 1011.0f, 1011.1f, 1011.2f;
    data.acc << 1021.0f, 1021.1f, 1021.2f;
}

void fill_chassis_info(Data::chassisInfoStruct& data) {
    data.fbGear = 6;
    data.fbXLinear = 1101.1f;
    data.fbYLinear = 1102.2f;
    data.fbZAngular = 10.3f;
    data.fbChargeState = true;
    data.fbRemainingCapacity = 87.0f;
    data.fbEStop = false;
}

void fill_chassis_ctrl(Data::chassisCtrlStruct& data) {
    data.cmdGear = 6;
    data.cmdXLinear = 1201.1f;
    data.cmdYLinear = 1202.2f;
    data.cmdZAngular = 12.3f;
}

void fill_io_ctrl(Data::IoCtrlStruct& data) {
    data.do_enable = true;
    data.do_index = 0b11'1111'1111;
    std::cout << "ioCtrl.do_index: 0b" << std::bitset<10>(data.do_index)
              << " (decimal: " << data.do_index << ")" << std::endl;
    data.do_value = 1;
    data.go_enable = false;
    data.go_index = 0;
    data.go_value = 2;
}

void fill_io_sense(Data::IoSenseStruct& data) {
    for (int i = 0; i < 10; ++i) {
        data.di_values[i] = i % 2 == 0;
        data.do_values[i] = i % 2 != 0;
    }
    for (int i = 0; i < 5; ++i) {
        data.gi[i] = static_cast<uint8_t>(i % 2);
        data.go[i] = static_cast<uint8_t>(i);
    }
    for (int i = 0; i < 7; ++i) {
        data.ai[i] = 3000.0f + 0.1f * static_cast<float>(i);
        data.ao[i] = 3010.0f + 0.1f * static_cast<float>(i);
    }
}

void fill_mani_info(Data::maniInfoStruct& data) {
    data.planKey = 1301;
    std::memset(data.planName, 0, sizeof(data.planName));
    std::strncpy(data.planName, "manual_test", sizeof(data.planName) - 1);
    data.state[0] = 2;
    data.state[1] = 3;
    data.refCoordinate = 2;

    const float real_effector[2][7] = {
        {1400.0f, 1400.1f, 1400.2f, 1400.3f, 1400.4f, 1400.5f, 1400.6f},
        {1500.0f, 1500.1f, 1500.2f, 1500.3f, 1500.4f, 1500.5f, 1500.6f},
    };
    const float exp_effector[2][7] = {
        {1600.0f, 1600.1f, 1600.2f, 1600.3f, 1600.4f, 1600.5f, 1600.6f},
        {1700.0f, 1700.1f, 1700.2f, 1700.3f, 1700.4f, 1700.5f, 1700.6f},
    };
    const float error_neck[2] = {0.1f, 0.2f};
    const float error_lumbar[2] = {0.3f, 0.4f};
    const float error_chassis[2] = {0.5f, 0.6f};

    std::memcpy(data.realEffector, real_effector, sizeof(real_effector));
    std::memcpy(data.expEffector, exp_effector, sizeof(exp_effector));
    std::memcpy(data.errorNeck, error_neck, sizeof(error_neck));
    std::memcpy(data.errorLumbar, error_lumbar, sizeof(error_lumbar));
    std::memcpy(data.errorChassis, error_chassis, sizeof(error_chassis));
}

void fill_mani_ctrl(Data::maniCtrlStruct& data) {
    data.filtLevel = 3;
    data.useCoordinate = 2;
    std::memset(data.armBasePosUsed, 0, sizeof(data.armBasePosUsed));
    std::strncpy(data.armBasePosUsed, "ref_pose", sizeof(data.armBasePosUsed) - 1);

    std::memset(data.armBasePosDisplay, 0, sizeof(data.armBasePosDisplay));
    std::strncpy(data.armBasePosDisplay, "ref_display", sizeof(data.armBasePosDisplay) - 1);

    std::memset(data.toolLocalPosUsed, 0, sizeof(data.toolLocalPosUsed));
    std::strncpy(data.toolLocalPosUsed, "tool_used", sizeof(data.toolLocalPosUsed) - 1);

    std::memset(data.toolLocalPosDisplay, 0, sizeof(data.toolLocalPosDisplay));
    std::strncpy(data.toolLocalPosDisplay, "tool_display", sizeof(data.toolLocalPosDisplay) - 1);

    data.armMode[0] = 2;
    data.armMode[1] = 3;
    data.neckMode = 2;
    data.lumbarMode = 3;
    data.chassisMode = 2;

    data.armCmd[0] << 2000.0f, 2000.1f, 2000.2f, 2000.3f, 2000.4f, 2000.5f,
        2000.6f;
    data.armCmd[1] << 2100.0f, 2100.1f, 2100.2f, 2100.3f, 2100.4f, 2100.5f,
        2100.6f;
    data.armFM[0] << 2200.0f, 2200.1f, 2200.2f, 2200.3f, 2200.4f, 2200.5f;
    data.armFM[1] << 2300.0f, 2300.1f, 2300.2f, 2300.3f, 2300.4f, 2300.5f;
    data.neckCmd << 2400.0f, 2400.1f;
    data.lumbarCmd << 2410.0f, 2410.1f;
    data.effectorCmd << 2420.0f, 2420.1f;
    data.armAngleCmd << 2430.0f, 2430.1f;
    data.chassisCmd << 2440.0f, 2440.1f, 2440.2f;
}

}  // namespace

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv) {

    // NOTE(min.wu): 通过信号让底下的while循环优雅退出，进而触发dataCenterClass析构函数，释放共享内存
    // 没有信号直接用死循环，强行Ctrl+C杀死，不一定会保证共享内存被正确析构
    std::signal(SIGINT, handle_signal);

    Data::dataCenterClass& dc = Data::dataCenterClass::instance();

    fill_jnt_sens(dc.jntSens);
    fill_jnt_ctrl(dc.jntCtrl);
    fill_arm_sens(dc.armSens);
    fill_arm_ctrl(dc.armCtrl);
    fill_effector_sens(dc.effectorSens);
    fill_effector_ctrl(dc.effectorCtrl);
    fill_driver_ctrl(dc.driverCtrl);
    fill_imu(dc.imu);
    fill_chassis_info(dc.chassisInfo);
    fill_chassis_ctrl(dc.chassisCtrl);
    fill_io_ctrl(dc.ioCtrl);
    fill_io_sense(dc.ioSense);
    fill_mani_info(dc.maniInfo);
    fill_mani_ctrl(dc.maniCtrl);

    dc.jntSens.setToShm();
    dc.jntCtrl.setToShm();
    dc.armSens.setToShm();
    dc.armCtrl.setToShm();
    dc.effectorSens.setToShm();
    dc.effectorCtrl.setToShm();
    dc.driverCtrl.setToShm();
    dc.shmImu.set(&dc.imu);
    dc.shmChassisInfo.set(&dc.chassisInfo);
    dc.shmChassisCtrl.set(&dc.chassisCtrl);
    dc.shmIoCtrl.set(&dc.ioCtrl);
    dc.shmIoSense.set(&dc.ioSense);
    dc.shmManiInfo.set(&dc.maniInfo);
    dc.shmManiCtrl.set(&dc.maniCtrl);

    std::cout << "stop with Ctrl+C" << std::endl;
    // 如果直接退出，则可能会因为析构导致共享内存被删除，不方便测试
    while (g_keep_running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    return 0;
}
