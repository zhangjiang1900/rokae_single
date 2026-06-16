#include "share_memory/data_center.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <iomanip>
int main()
{
    try
    {
        // 获取数据中心单例实例
        Data::dataCenterClass &dc = Data::dataCenterClass::instance();

        // 循环读取共享内存中的armIn数据
        while (true)
        {
            // get方法返回值：最后一次数据更新后调用get的【负】次数
            int getCount = dc.shmArmIn.get(&dc.armIn);
            dc.shmArmOut.get(&dc.armOut);
            dc.shmGripperIn.get(&dc.gripperIn);
            dc.shmGripperOut.get(&dc.gripperOut);
            dc.shmWaistIn.get(&dc.waistIn);
            dc.shmWaistOut.get(&dc.waistOut);
            std::cout << "*************************************************************************" << std::endl;
            std::cout << "Gripper期望值: " << dc.gripperIn.gripper[0] << ", " << dc.gripperIn.gripper[1] << std::endl;
            std::cout << "Gripper当前值: " << dc.gripperOut.gripper[0] << ", " << dc.gripperOut.gripper[1] << std::endl;
            std::cout << "Waist期望值: " << dc.waistIn.position[0] << ", " << dc.waistIn.position[1] << std::endl;
            std::cout << "Waist当前值: " << dc.waistOut.position[0] << ", " << dc.waistOut.position[1] << std::endl;
            std::cout << "Waist速度期望值: " << dc.waistIn.velocity[0] << ", " << dc.waistIn.velocity[1] << std::endl;
            std::cout << "Waist速度当前值: " << dc.waistOut.velocity[0] << ", " << dc.waistOut.velocity[1] << std::endl;

            // 打印读取到的数据
            std::cout << "读取Arm输入数据：" << std::endl;

            // 打印左手所有7个关节值
            std::cout << "  左手当前关节：";
            for (int i = 0; i < 7; ++i)
            {
                std::cout << dc.armOut.left_arm_joints[i];
                if (i < 6)
                    std::cout << ", "; // 最后一个元素后不加逗号
            }
            std::cout << std::endl;
            // 打印左手所有7个关节值
            std::cout << "  左手下发关节：";
            std::cout << std::fixed << std::setprecision(5);
            for (int i = 0; i < 7; ++i)
            {
                std::cout << dc.armIn.left_arm_joints[i];
                if (i < 6)
                    std::cout << ", "; // 最后一个元素后不加逗号
            }
            std::cout << std::endl;

            // 打印右手所有7个关节值
            std::cout << "  右手当前关节：";
            for (int i = 0; i < 7; ++i)
            {
                std::cout << dc.armOut.right_arm_joints[i];
                if (i < 6)
                    std::cout << ", "; // 最后一个元素后不加逗号
            }
            std::cout << std::endl;

            // 打印右手所有7个关节值
            std::cout << "  右手下发关节：";
            for (int i = 0; i < 7; ++i)
            {
                std::cout << dc.armIn.right_arm_joints[i];
                if (i < 6)
                    std::cout << ", "; // 最后一个元素后不加逗号
            }
            std::cout << std::endl;
            std::cout << "  数据更新计数（负）：" << getCount << std::endl;

            // 每隔100ms读取一次（模拟实时读取）
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    catch (const std::runtime_error &e)
    {
        // 捕获共享内存操作可能抛出的异常
        std::cerr << "读取共享内存出错：" << e.what() << std::endl;
        return -1;
    }

    return 0;
}
