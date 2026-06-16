#include "share_memory/data_center.h"
#include <iostream>
#include <thread>
#include <chrono>
#include <iomanip>
#include <string>

using namespace std;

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
            cout << "*************************************************************************" << endl;
            cout << "Gripper期望值: " << dc.gripperIn.gripper[0] << ", " << dc.gripperIn.gripper[1] << endl;
            cout << "Gripper当前值: " << dc.gripperOut.gripper[0] << ", " << dc.gripperOut.gripper[1] << endl;
            cout << "Waist期望值: " << dc.waistIn.position[0] << ", " << dc.waistIn.position[1] << endl;
            cout << "Waist当前值: " << dc.waistOut.position[0] << ", " << dc.waistOut.position[1] << endl;
            cout << "Waist速度期望值: " << dc.waistIn.velocity[0] << ", " << dc.waistIn.velocity[1] << endl;
            cout << "Waist速度当前值: " << dc.waistOut.velocity[0] << ", " << dc.waistOut.velocity[1] << endl;

            // 打印读取到的数据
            cout << "读取Arm输入数据：" << endl;

            // 打印左手所有7个关节值
            cout << "  左手当前关节：";
            for (int i = 0; i < 7; ++i)
            {
                cout << dc.armOut.left_arm_joints[i];
                if (i < 6)
                    cout << ", "; // 最后一个元素后不加逗号
            }
            cout << endl;
            // 打印左手所有7个关节值
            cout << "  左手下发关节：";
            cout << fixed << setprecision(5);
            for (int i = 0; i < 7; ++i)
            {
                cout << dc.armIn.left_arm_joints[i];
                if (i < 6)
                    cout << ", "; // 最后一个元素后不加逗号
            }
            cout << endl;

            // 打印右手所有7个关节值
            cout << "  右手当前关节：";
            for (int i = 0; i < 7; ++i)
            {
                cout << dc.armOut.right_arm_joints[i];
                if (i < 6)
                    cout << ", "; // 最后一个元素后不加逗号
            }
            cout << endl;

            // 打印右手所有7个关节值
            cout << "  右手下发关节：";
            for (int i = 0; i < 7; ++i)
            {
                cout << dc.armIn.right_arm_joints[i];
                if (i < 6)
                    cout << ", "; // 最后一个元素后不加逗号
            }
            cout << endl;
            cout << "  数据更新计数（负）：" << getCount << endl;
            cout << "=========手动写入数据到共享内存 键入1: 俯仰 2: 升降 >>>";
            string input_j;
            cin >> input_j;
            try
            {
                int j = stoi(input_j);
                cout << "当前输入腰部关节: " << j << "键入位姿>>>";
                string input_p;
                cin >> input_p;
                double p = stod(input_p);
                if (j == 1)
                {
                    dc.waistIn.position[0] = p;
                }
                else if (j == 2)
                {
                    dc.waistIn.position[1] = p;
                }
                dc.waistIn.velocity[0] = 10;
                dc.waistIn.velocity[1] = 500;
                cout << "下发期腰部: " << j << " 期望值: " << dc.waistIn.position[0] << "," << dc.waistIn.position[1] << endl;
                dc.shmWaistIn.set(&dc.waistIn);
            }
            catch (const std::exception &e)
            {
                std::cerr << e.what() << '\n';
            }

            // 每隔100ms读取一次（模拟实时读取）
            this_thread::sleep_for(chrono::milliseconds(1000));
        }
    }
    catch (const runtime_error &e)
    {
        // 捕获共享内存操作可能抛出的异常
        cerr << "读取共享内存出错：" << e.what() << endl;
        return -1;
    }

    return 0;
}
