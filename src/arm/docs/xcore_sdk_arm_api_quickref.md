# xCore SDK Arm Quick Reference

## 选型结论

- 本工程当前按 `rokae::xMateErProRobot` 设计。
- 原因：它是官方 7 轴协作机器人类，和现有 JAKA 7 轴封装最接近。

## 单位

- xCore SDK 原生笛卡尔位姿：`m + rad`
- 本兼容层公开笛卡尔位姿：`mm + rad`
- 关节角：`rad`
- 非实时速度：`mm/s`

## JAKA 到 ROKAE 映射

| 兼容层语义 | ROKAE 官方接口 |
| --- | --- |
| 连接 | `connectToRobot(remoteIP, localIP)` |
| 上电/下电 | `setPowerState(true/false)` |
| 自动/手动 | `setOperateMode(automatic/manual)` |
| 非实时模式 | `setMotionControlMode(NrtCommand)` |
| 实时模式 | `setMotionControlMode(RtCommand)` |
| 关节运动 | `MoveAbsJCommand` + `executeCommand()` |
| 笛卡尔直线 | `MoveLCommand` + `executeCommand()` |
| 圆弧运动 | `MoveCCommand` + `executeCommand()` |
| 暂停/停止 | `stop()`，必要时再 `moveReset()` |
| 关节伺服 | `setServoJoint()` + `startMove(jointPosition)` + `sendCommand()` |
| 清伺服报警 | `clearServoAlarm()` |
| 急停恢复 | `recoverState(1)` |
| 实时错误恢复 | `automaticErrorRecovery()` |
| 当前关节 | `jointPos()` |
| 当前末端位姿 | `posture(endInRef)` |
| 电源/急停状态 | `powerState()` |
| 运行状态 | `operationState()` |

## 手册关键页

- 第 17-19 页：类和接口总览
- 第 45 页：`clearServoAlarm()`、`recoverState()`
- 第 53 页：实时 `MoveJ()` / `MoveL()`
- 第 60 页：`automaticErrorRecovery()`

## 已知 SDK 语义差异

- JAKA 的绝对关节速度/绝对加速度接口，xCore SDK 没有一一对应的公开 API。
- 因此本兼容层对 `setSpeed()` 的处理是“严格映射官方公开能力”，不是伪造一个不存在的绝对加速度接口。
- 急停恢复只看到官方明确文档化的 `recoverState(1)`，没有继续使用仓库里旧实验代码中的 `recoverState(0)`。

## 实时伺服顺序

1. `setOperateMode(automatic)`
2. `setPowerState(true)`
3. `setRtNetworkTolerance(...)`
4. `setMotionControlMode(RtCommand)`
5. `getRtMotionController()`
6. `startReceiveRobotState(1ms, {jointPos_m})`
7. `setServoJoint(T, lookahead, kp)`
8. `startMove(jointPosition)`
9. 周期调用 `sendCommand(JointPosition)`
10. 停止时 `stopServoJoint()`、`stopMove()`，再回到 `NrtCommand`
