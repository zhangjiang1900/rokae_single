# RL Demo v8 全动作保留与逻辑重定时设计

## 1. 目标

修正当前 RL Demo 转换对 `demo_hz` 的错误理解。新合同中，
`demo_hz` 表示每个相邻动作的逻辑执行频率，而不是从源 H5 抽取端点的
目标采样率。

给定源 H5 命令序列：

```text
C0, C1, C2, ..., C(N-1)
```

无论选择 10 Hz 还是 30 Hz，转换结果始终包含全部 `N-1` 个相邻动作：

```text
C0→C1, C1→C2, ..., C(N-2)→C(N-1)
```

10 Hz 与 30 Hz 之间只能存在时间合同差异，动作、观察、源帧和终点不得
不同。

## 2. 用户可见语义

### 2.1 30 Hz 转换

```text
C0 --33.333ms--> C1 --33.333ms--> C2 --33.333ms--> C3
```

### 2.2 10 Hz 转换

```text
C0 --100ms--> C1 --100ms--> C2 --100ms--> C3
```

10 Hz 是完整动作序列的三倍慢放，不是从 30 Hz 序列中每三帧选一帧。

若源序列有 `N` 个命令行，则两种转换均产生 `N-1` 个 transition。以
`11_01_35` 的 terminal 前数据为例，136 个命令行必须产生 135 个
transition：

| Demo 频率 | Transition 数 | 逻辑周期 | 逻辑总时长 |
|---|---:|---:|---:|
| 30 Hz | 135 | 1/30 s | 约 4.5 s |
| 10 Hz | 135 | 0.1 s | 13.5 s |

## 3. 转换合同

修改 `src/reinforcement_learning/rl_data_reward_classifer.py` 的 Demo 路径：

1. terminal 仍由所选 reward stage 的开始帧确定。
2. Demo 索引固定为 `range(terminal_index + 1)`。
3. 每个 action 由相邻绝对 `dc.armIn` 命令计算：
   `T_delta_eef = inverse(T_command[i]) @ T_command[i+1]`。
4. observation 和 next_observation 分别来自相邻源帧的原始 `dc.armOut`。
5. `source_frame_gap` 必须恒等于 1。
6. 原始 `source_timestamp_ns` 和 `next_source_timestamp_ns` 保留，仅作为
   provenance，不参与 v8 回放调度。
7. 每行 `transition_duration_s` 等于 `1 / demo_hz`。
8. 每行明确记录 `logical_timestamp_s = step / demo_hz` 和
   `next_logical_timestamp_s = (step + 1) / demo_hz`；两者之差必须等于
   `transition_duration_s`。
9. terminal、reward、mask、done 和夹爪合同保持不变。

`classifier_hz` 继续只控制 reward-classifier 图片样本密度。本次不改变
classifier 数据选择，因为它不是连续动作序列。

## 4. Manifest v8

此次变化是离线 Demo 时间合同变化，不是 EEF action 数学合同变化。
因此：

- manifest `schema_version` 升为 8；
- Cartesian action contract 继续使用当前 signed-rational EEF/body 版本；
- 不把在线 Actor/Learner action contract 无关地整体升级。

v8 manifest 明确记录：

```json
{
  "demo_hz": 10.0,
  "demo_transition_period_s": 0.1,
  "timing_semantics": "all_adjacent_source_transitions_retimed",
  "source_timestamps_role": "provenance_only"
}
```

计数必须满足：

```text
demo_transitions
= retained_adjacent_transitions
= raw_source_adjacent_transitions
```

v8 不再描述 Demo 为 `nearest source timestamp`、`selected endpoints` 或
其它抽样语义。旧 v7 manifest 和 PKL 保持不可变，其旧语义仍受回放器
兼容支持。

## 5. Replay v8

修改 `src/reinforcement_learning/replay_rl.py`：

1. v4-v7 保持现有读取和时间戳行为。
2. v8 仍逐条反解全部 PKL EEF delta，恢复绝对 Cartesian 命令。
3. v8 调度时间由转换后的逻辑周期累计得到，不使用原始 H5 时间戳。
4. 10 Hz v8 每 100 ms 下发下一条相邻命令；30 Hz v8 每 1/30 s 下发。
5. `--speed` 继续对逻辑时间做倍率缩放。
6. `--write-period-ms` 继续只控制伺服交接保持和 SE(3) Home-to-first-frame
   过渡，不得改变 Demo transition 周期。
7. 原始 H5 和 `control_profile.json` 继续用于绝对端点审计、profile 选择
   和伺服 service 选择。

回放器必须在 ROS、共享内存和机械臂准备之前验证：

- v8 每个 transition 的 `source_frame_gap == 1`；
- transition 连续且覆盖 terminal 前全部源帧；
- 每行逻辑周期有限、为正并与 manifest 一致；
- manifest transition 数与 PKL、源帧 provenance 一致；
- action frame、normalization、夹爪与 signed-rational 合同一致。

## 6. 兼容与迁移

- 现有 v7 数据不覆盖、不就地修改。
- v7 仍按 timestamp-selected endpoint 合同回放。
- 新转换写入新的时间戳输出目录并标记 schema v8。
- `2026-08-07_11-24-57` 继续视为旧 v7 数据；修复后重新生成 10 Hz 和/或
  30 Hz v8 数据集。
- 缺失 v8 时间字段、周期不一致、源帧不连续时 fail closed。

## 7. 测试与验收

### 7.1 合成转换测试

同一份 30 Hz H5 分别以 10 Hz 和 30 Hz 转换，验证：

- transition 数相同且等于全部相邻源帧数；
- action 数值逐项相同；
- observation/next_observation 源帧逐项相同；
- `source_frame_gap` 全部为 1；
- 10 Hz 周期严格为 0.1 s；
- 30 Hz 周期严格为 1/30 s；
- 两份数据只有逻辑时间合同和声明频率不同。

### 7.2 Replay 测试

- v8 重建的每个绝对命令与对应原始 H5 相邻命令一致；
- 10 Hz 与 30 Hz 都不跳过 PKL 行；
- 10 Hz 总时长是 30 Hz 的三倍；
- `--speed` 正确缩放 v8 逻辑周期；
- v7 回归测试继续通过；
- 无效 frame gap、周期和计数在运动准备前被拒绝。

### 7.3 真实数据离线验收

对 `11_01_35` 重新转换并 audit-only：

- 135 transitions；
- 10 Hz duration = 13.5 s；
- 30 Hz duration = 4.5 s；
- 无 translation/rotation clipping；
- 无 gripper mismatch；
- 全部绝对端点在现有容差内匹配源 H5。

真实机械臂回放只由操作者监督执行，不由自动验证触发。

## 8. 不在本次范围

- 不改变 Arm SDK 周期、lookahead、gain 或安全限制。
- 不改变 System 控制周期。
- 不改变 Home、ServoL 切换、滤波器、共享内存布局或 ROS service。
- 不改变 reward classifier 的采样策略。
- 不向 v7 稀疏 PKL 动态补造缺失的训练 transition。
- 不覆盖现有 derived 数据目录。
