# rokae_arm

基于 `/home/zj/rokae/xCoreSDK_Cpp-v0.5.1.ar_10` 和
`/home/zj/rokae/xCore_SDK_C++使用手册V3.0_A.pdf` 实现的单臂 7 轴
ROKAE 兼容层，目标是用尽量接近现有 `JAKA` 封装的方式封装
`xMateErProRobot`。

当前工程刻意不直接改动 `q_wheel`，而是先在 `/home/zj/rokae/arm`
做一个可编译、可复用的独立兼容库。后续若要接到 ROS2 节点，
直接在这层之上适配即可。

## 当前实现

- 连接/断开：`xMateErProRobot::connectToRobot`
- 上电与模式：`setOperateMode`、`setPowerState`、`setMotionControlMode`
- 非实时关节运动：`MoveAbsJCommand`
- 非实时笛卡尔直线：`MoveLCommand`
- 非实时圆弧：`MoveCCommand`
- 实时关节伺服：`setServoJoint + startMove(jointPosition) + sendCommand`
- 清错：`clearServoAlarm`，急停恢复用 `recoverState(1)`，实时错误恢复用 `automaticErrorRecovery`
- 状态读取：`jointPos`、`posture(endInRef)`、`powerState`、`operateMode`、`operationState`

## 重要约束

- 当前封装选型是 `rokae::xMateErProRobot`。
  原因：它是 7 轴协作机器人，和现有 JAKA 封装的 7 轴语义最接近。
- 公开兼容接口中的笛卡尔位置沿用 JAKA 风格：`mm + rad`。
  但 xCore SDK 原生位姿是 `m + rad`，内部已经做了单位换算。
- `setSpeed()` 不能原样映射 JAKA 的绝对加速度语义。
  这里严格按手册落到 xCore 已公开的能力：
  - `vel_cart[0]` -> `setDefaultSpeed(mm/s)`
  - `vel_joint[0]` -> `MoveAbsJCommand::jointSpeed`，要求范围 `[0,1]`
  - `acc_joint[0]` -> `adjustAcceleration(acc)`，要求范围 `[0.2,1.5]`
  - `acc_cart[0]` -> `adjustAcceleration(jerk)`，要求范围 `[0.1,2.0]`

## 目录

- `include/rokae_arm/rokae_arm_driver.h`
  JAKA 风格兼容层头文件
- `src/rokae_arm_driver.cpp`
  兼容层实现
- `include/rokae_arm/arm_lowfilter.h`
  从 JAKA 方案保留的低通滤波器
- `src/demo_main.cpp`
  简单命令行示例
- `docs/xcore_sdk_arm_api_quickref.md`
  JAKA <-> ROKAE API 映射和关键页摘要
- `docs/xcore_sdk_manual_v3.0_A.md`
  从 PDF 提取出的 Markdown 缓存
- `scripts/extract_xcore_manual.py`
  重新从 PDF 生成 Markdown 缓存的脚本

## 构建

```bash
cd /home/zj/rokae/arm
cmake -S . -B build
cmake --build build -j
```

## 示例

```bash
/home/zj/rokae/arm/build/rokae_arm_demo 192.168.0.160 192.168.0.100 status
/home/zj/rokae/arm/build/rokae_arm_demo 192.168.0.160 192.168.0.100 enable
/home/zj/rokae/arm/build/rokae_arm_demo 192.168.0.160 192.168.0.100 joint 0 0.5 0 1.0 0 1.57 0
```
