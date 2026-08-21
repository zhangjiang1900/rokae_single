# Task Ledger: interactive-rokae-lerobot-training

## 0. Current Objective
以 `/home/zj/rokae_single/third/openpi` 的干净新版官方源码完成 Cartesian ROKAE LoRA 训练；在不启动机器人或写共享内存的前提下，审计现有 VLA executor 与新 checkpoint 的输入、输出、单位、伺服通道和停机语义，确定安全的 Cartesian 部署路径。

## 1. Success Criteria
- [x] User-visible behavior: 可交互选择或用 CLI 指定 `/home/zj/rokae_single/record_data/<date>`。
- [x] User-visible behavior: 只转换所选的 `*_align_joint.h5` 或 `*_align_camera.h5`。
- [x] User-visible behavior: 根目录 `language.txt` 被写为每帧 task/prompt。
- [x] User-visible behavior: 转换保留 H5 从第 0 行到最后一行，不按时间戳抽帧；FPS 完全由操作者指定。
- [x] User-visible behavior: 每行严格使用 `state[t] + action[t] + images[t]`，包括最后一行。
- [x] User-visible behavior: 输出为 `local/rokae_lerobot_v5`，在当前环境对应 `/mnt/data/hub/lerobot/local/rokae_lerobot_v5`。
- [x] Tests: dry-run 能发现 49 个有效 episode，并报告 prompt、参考/所选 FPS、输出目录。
- [x] Typecheck / lint: 脚本通过 `py_compile` 和目标文件 Ruff 检查。
- [x] Build: 不涉及 ROS 构建。
- [x] Must not change: 8 维字段布局（7 关节 + 1 夹爪）、训练时 delta action 变换、机器人控制和安全行为。
- [ ] Stability: v5 数据加载路径不再依赖已确认不稳定的 LeRobot 自定义 formatter；视频解码后端通过独立长回归。
- [ ] Regression: 真实 shuffle、三路视频、完整 transforms、JAX batch 和 `Observation.from_dict()` 至少连续 10,000 batch，无段错误、类型错乱或 RSS 持续增长。
- [ ] Training: 从 `/mnt/data/openpi_checkpoints/pi05_rokae_lora_v5/rokae_v5_pi05_lora/4000` 使用 `resume` 续训并跨过此前 step 4523 故障点。
- [ ] Cartesian v1: 新 repo_id，不覆盖 joint v5；state/action 来源明确为 recorded TCP + gripper。
- [ ] Cartesian v1: 四元数单位化并消除 `q/-q` 数值歧义，norm stats 只由新 Cartesian 数据计算。
- [ ] Cartesian v1: 不把四元数逐分量交给 `DeltaActions`。
- [ ] Cartesian v1: 使用新 checkpoint，禁止从 joint step 4000 恢复。
- [ ] Cartesian image v1: 三路相机以 LeRobot `image` feature 保存，不生成 MP4，metadata 中没有 video feature。
- [ ] Cartesian image v1: 使用独立 `local/rokae_lerobot_cartesian_image_v1`、独立 norm stats 和 checkpoint。
- [ ] Cartesian image v1: 真实 shuffle、三路 image、完整 transforms 和 JAX batch 连续 10,000 batch 无原生崩溃或 RSS 持续增长。
- [x] Clean official smoke: GPU1 单卡从 Pi0.5 base 完成 101 step，并成功写入可恢复的 step 100 checkpoint。
- [x] Clean official training: 从 step 100 恢复并至少稳定跨过 step 1000 checkpoint。
- [ ] Deployment: 新 Cartesian executor 与现有 joint v5 executor 分离，包含单位转换、四元数检查、workspace/step 限制和安全停机。

## 2. Scope
### In scope
- 重写 `openpi/make_meta_json_v5_lerobot_api.py` 的数据发现、选择、验证和逐行 LeRobot 写入流程。
- 更新 `openpi/train_scripts.sh`，把转换、统计、训练、续训、部署命令整理为明确的手工步骤。
- 修复 v5 训练数据的视频解码后端，执行长时间数据加载回归并重新启动训练。

### Out of scope
- 不修改机器人控制、部署 action 变换或 H5 生成逻辑。
- 不改 `.bashrc`；沿用已有 HF 缓存配置。
- 不通过关闭 jaxtyping 掩盖原生内存破坏，不改变 state/action、FPS、prompt 或 normalization 语义。

## 3. Plan
### Phase 1: Discovery
- [x] 检查仓库指令、旧转换器、v3 转换器、训练配置、样例 H5 和环境变量。

### Phase 2: Implementation
- [x] 实现安全的交互/CLI 转换器与 dry-run。
- [x] 更新分步训练脚本。

### Phase 3: Verification
- [x] 对 joint 和 camera 模式执行 dry-run。
- [x] 验证逐行帧数、CLI 帮助、编译和 Ruff。

### Phase 4: Cleanup / Handoff
- [x] 检查 diff，给出用户逐步操作与输出路径说明。

### Phase 5: Video decoder stability repair
- [x] 用默认 TorchCodec 和 PyAV 对真实数据路径做隔离复现。
- [x] 确认 LeRobot 自定义 `hf_transform_to_torch` 是一个独立触发点。
- [x] 用 HF 内置 torch formatter + 固定零图像，连续验证 10,000 个完整 batch。
- [ ] 若零图像路径通过，替换或隔离不稳定的视频解码路径并做真实三路视频长回归。
- [ ] 从 step 4000 checkpoint 使用 `resume` 续训。

### Phase 6: Cartesian training path
- [x] 确认 49/49 H5 的 recorded Cartesian action 有效。
- [x] 确认 quaternion 为单位 `wxyz`，并发现原始序列存在符号翻转。
- [x] 确认当前 ROKAE `DeltaActions(mask=7)` 是项目自定义配置，不是官方 ROKAE 语义。
- [x] 确认当前 v5 executor 只执行 joint action，不能复用到 Cartesian checkpoint。
- [x] 用户确认 absolute TCP 或 relative SE(3) action contract。
- [x] 实现独立 converter/config launcher/norm workflow，保持 OpenPI 官方核心代码不变。
- [ ] 实现离线 round-trip 与数据加载验证。
- [ ] 新训练通过后再单独实现 Cartesian executor。

### Phase 7: Decoder-free Cartesian image dataset
- [x] 转换器增加显式 `--media-type image|video`，image 使用独立 repo。
- [x] 增加独立 Cartesian image TrainConfig；launcher 的 `cartesian` 目标切换到 image config。
- [x] 小型数据集验证 image 写入、metadata、Parquet/PIL/torch round-trip。
- [x] 转换完整 49 episode image 数据。
- [x] 重新计算 image config norm stats。
- [ ] 完成真实 shuffle image loader 回归。

### Phase 8: Clean official baseline
- [x] 只在新版官方 backup 中新增 Cartesian ROKAE config 和 policy transform。
- [x] 保证 loader/model/train/uv.lock 与 official HEAD 完全一致。
- [x] 建立独立 `.venv`，复制已验证的 image norm stats。
- [x] 用官方 loader 完成短 CPU batch 验证。
- [x] GPU1 单卡执行 101-step smoke，并成功保存 step 100 checkpoint（Orbax `max_to_keep=1` 自动清理 step 50）。
- [ ] smoke 通过后从同一 experiment resume 到 50,000 steps。

### Phase 9: Cartesian deployment audit
- [x] 确认最终 step 49999 checkpoint 完整，训练进程已结束。
- [x] 静态审计 `execute_openpi_rokae_v3.py` 的 state/action、prompt、相机、伺服服务、限幅和停机路径。
- [x] 确认 v3 是 joint-only executor，禁止直接连接 Cartesian checkpoint。
- [ ] 新建独立 Cartesian executor，并先完成无电机 dry-run/record-only 验证。
- [ ] 经用户明确确认后，验证 Cartesian ServoL、workspace/step guard、超时 hold/disable 与正常停机。

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-28 | 新增 `local/rokae_lerobot_v5` 和 `pi05_rokae_lora_v5` | 新数据明确使用逐行 recorded action，避免与 `v3` 的 next-state action 混淆 | 复用 v3 名称容易误训旧数据 |
| 2026-07-28 | 每帧使用 H5 的 `state[t]` 和 `action[t]` | 用户明确要求取消 `action[t] = state[t+1]` 并严格按顺序配对 | next-state action 会丢最后一行且不符合指定语义 |
| 2026-07-28 | FPS 只由操作者填写，转换不抽帧 | 用户确认原始记录可能是 100 Hz 或 30 Hz，应保留 H5 全部行并由人判断数据集 FPS | 自动推断 FPS 或按时间戳重采样不符合实际工作流 |
| 2026-07-28 | 覆盖已有输出需要显式确认或 `--overwrite` | 防止误删已有 LeRobot 数据集 | 沿用旧脚本无条件删除风险过高 |
| 2026-07-29 | v5 真实视频读取显式使用 PyAV | 默认 TorchCodec 路径在 CPU-only 数据遍历中复现段错误及 Python frame 内存破坏；PyAV 完整 1,500 batch 和原始 2,500 sample 对照通过 | 关闭 jaxtyping 只会隐藏症状；`LEROBOT_VIDEO_BACKEND=opencv` 未被当前 LeRobot 读取 |
| 2026-07-30 | 撤回“PyAV 已稳定”的结论，训练恢复前继续隔离 | PyAV 完整路径在 2,750 batch 后出现不可能的 `np.pad` 形状错误；训练也在 step 4523 再次中断，2,000 batch 回归不足以证明稳定 | 直接从 checkpoint 续训只会延后再次崩溃 |
| 2026-07-30 | 先用 HF 内置 torch formatter + 固定零图像做 10,000-batch 测试 | 单独 HF 内置 formatter 已通过 100,000 次 action 查询；该组合能把视频 native decoder 从完整数据路径中彻底隔离 | 同时更换 Python 环境会混入多个变量，无法定位根因 |
| 2026-07-30 | 按用户要求停止并撤回本轮 OpenPI 修改 | 用户明确要求 OpenPI 本身不要修改，并优先核对数据是 Cartesian 还是 joint | 继续绕过 loader 会偏离用户当前判断方向 |
| 2026-07-30 | 现有 joint checkpoint 不迁移到 Cartesian | 输入/输出语义和 normalization 均变化，继续 step 4000 会混合两种 action space | 复用 checkpoint 会得到不可解释的训练状态 |
| 2026-07-30 | 四元数不能使用现有逐分量 `DeltaActions` | `q_action - q_state` 不是 SO(3) 旋转增量，且原始数据有 623/17056 个相邻符号翻转 | 直接沿用 joint mask 会制造假的大动作 |
| 2026-07-30 | 将 align 选择与 action-space 选择完全分离 | `align_joint/align_camera` 只代表时间对齐文件，H5 内两种文件都同时含 joint 与 Cartesian 字段 | 继续用 align 名称隐式推断 action space 会再次产生错误数据语义 |
| 2026-07-30 | Cartesian v1 使用 absolute TCP `[x,y,z,qw,qx,qy,qz,gripper]` | 用户明确希望训练 H5 的 end position/orientation，并坚持逐行 `state[t] + action[t]` | Relative SE(3) 尚需另定义坐标系和部署 composition |
| 2026-07-30 | Cartesian 使用独立 repo/config/experiment，禁用 joint delta | 保证 quantile stats 与 checkpoint 不和 joint 数据混用；四元数不能逐分量相减 | 覆盖 joint v5 或复用 step 4000 都会混合不兼容语义 |
| 2026-07-30 | Cartesian 训练不得直接重启，先移除 AV1 随机解码路径 | 训练 step 517 以 glibc mutex assertion abort；独立 CPU-only 同配置 loader 在约 400～500 batch 再次以 `std::bad_alloc` / exit 134 abort，当时 RSS 仅约 1.7 GiB | 修改 mask、norm、GPU 数或直接 resume 均未触及已复现的 native decoder 根因 |
| 2026-07-30 | Cartesian image v1 使用 LeRobot `image` feature 和独立 repo/config/checkpoint | 避免训练经过已复现 native abort 的 AV1/PyAV/TorchCodec 路径，同时保持 state/action 语义不变 | 重新录制 H5 没有必要；现有 H5 已含有效 JPEG |
| 2026-07-30 | image v1 normalization 从 Parquet 只读取 state/action 独立重算 | 三路图像不参与 normalization；避免官方统计无意义地解码 25,731 张图像，并可与同数值 AV1 数据 stats 交叉核对 | 直接复制旧 stats 缺少独立验证；完整图像统计需一小时以上 |
| 2026-07-31 | 以整个 `third/openpi` 新版官方仓库替换旧 dirty repo 作为训练基线 | 用户明确同意只保留 ROKAE config/policy，且 backup 是当前旧 commit 的干净新版后代 | 在旧 repo 中逐文件回退容易混合两个版本并破坏用户历史 |
| 2026-07-31 | 首次训练只使用非显示 GPU1、batch=1，并先保存 step 50/100 | kernel 已出现 bad page state 和 NULL pointer；GPU0 同时负责桌面显示，原双卡启动会放大驱动/内存风险 | 直接再次双卡跑 50k 可能重复整机崩溃且仍无 checkpoint |
| 2026-07-31 | 正式训练沿用 clean experiment，从 step 100 `resume`，继续只用 GPU1 | 101-step smoke、checkpoint finalize 和官方 loader 均已通过；避免覆盖已验证恢复点，也避免再次让显示 GPU0 进入高负载 | `overwrite` 会丢失恢复点；双卡仍有整机内核崩溃风险 |
| 2026-07-31 | 禁止用 `execute_openpi_rokae_v3.py` 执行 Cartesian checkpoint；后续新建独立 executor | v3 把前 7 维当关节弧度写入 joint ServoJ；新策略前 7 维实际是 m+wxyz，直接运行会产生危险命令 | 在 v3 上只改 checkpoint/prompt 不能修复 action contract，且容易破坏仍可能使用的 joint executor |

## 5. Important Context
- Relevant files:
  - `openpi/make_meta_json_v5_lerobot_api.py`
  - `openpi/convert_rokae_to_lerobot_v3.py`
  - `openpi/train_scripts.sh`
  - `openpi/src/openpi/training/config.py`
  - `record_data/2026-07-27/language.txt`
- Current environment:
  - `/home/zj/.bashrc`: `HF_HOME=/mnt/data/hub`
  - LeRobot resolves `HF_LEROBOT_HOME` to `/mnt/data/hub/lerobot`
- Sample data:
  - 49 `*_align_joint.h5`
  - 49 `*_align_camera.h5`
  - 当前样例约 30 FPS，但未来数据可能为 100 Hz 或其他采样率
- Known risks:
  - Full conversion deletes/replaces a dataset when repo_id is reused.
  - Video encoding is expensive; validation must use dry-run unless user runs the real conversion.
  - 当前 LeRobot 在安装 TorchCodec 时自动选择 `torchcodec`；三路视频持续创建 decoder 后会在本机破坏进程内存。
  - 修复前 `train_scripts.sh` 的 `LEROBOT_VIDEO_BACKEND=opencv` 不会影响 LeRobotDataset 的实际后端，现已移除。

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | 完成旧/新转换逻辑、H5 schema、HF 输出根和训练配置调查 | ledger only | H5 schema and env inspection passed |
| 2 | 实现日期目录、align 模式、人工 FPS、language prompt、覆盖确认和 dry-run | `make_meta_json_v5_lerobot_api.py` | joint/camera dry-run passed |
| 3 | 按用户确认改为 `state[t] + recorded action[t] + images[t]`，保留全部行 | `make_meta_json_v5_lerobot_api.py` | 165 行样例首尾 state/action 与 H5 精确相等 |
| 4 | 新增独立 v5 训练配置和逐阶段 shell 入口 | `src/openpi/training/config.py`, `train_scripts.sh` | config load, Bash syntax/help passed |
| 5 | 完成静态检查和可执行权限 | converter and shell scripts | Ruff, format, py_compile passed |
| 6 | 绕过 LeRobot 每个 action chunk 重建 HF Dataset metadata 的崩溃路径，并关闭 v5 DataLoader 子进程 | `src/openpi/training/data_loader.py`, `src/openpi/training/config.py` | 10000 action queries exact-match; 200 full video samples and 100 shuffled transformed batches passed |
| 7 | 隔离默认 TorchCodec 解码路径和 PyAV 对照路径 | no files changed | TorchCodec: 约 900 batch 段错误，另一次 150 batch 出现 Python frame 类型错乱；PyAV: 2500 sample、1500 full batch passed |
| 8 | `StableLeRobotDataset` 显式固定 PyAV，并移除未生效的 OpenCV 环境变量 | `src/openpi/training/data_loader.py`, `train_scripts.sh` | backend inspection=`pyav`; Ruff, Bash syntax, diff check passed |
| 9 | 对修复后的完整真实数据路径执行长时间回归 | no additional files changed | 2000/2000 shuffled batches passed in 134.5s; 3 videos, transforms, JAX arrays, shapes, finite values, Observation metadata all checked |
| 10 | 检查旧实验目录并覆盖启动全新训练；过滤 PyAV 每 batch 重复的单条 torchvision 弃用提示 | `train_scripts.sh` | 旧目录仅 8 KB wandb_id、无 checkpoint；tmux `rokae_v5_train` active；两张 RTX 4090 均 100%；Step 0 loss=1.1452，Step 30 loss=0.8048 |
| 11 | 调查后台训练和 tmux 会话同时消失 | ledger only | run `paf6wa52` 正常训练至约 step 495 后输出硬截断；无 traceback/CUDA OOM/正常退出，W&B state=`crashed`、末次 heartbeat=11:29:23；188 GiB RAM 中 159 GiB available，user cgroup `oom_kill=0`，无 checkpoint |
| 12 | 调查用户终端新训练停在 W&B 登录之后 | ledger only | PID 17684 卡在 `wandb.init()` 约 16 分钟；internal log 对 `https://api.wandb.ai/graphql` 持续报 EOF，15:26 被用户 Ctrl-C；本机 FlClash 代理 `127.0.0.1:7890` TLS timeout，绕过代理直连 W&B 成功 |
| 13 | 重建 step 4523 后故障窗口并拆分 formatter/decoder 路径 | `src/openpi/training/data_loader.py`, `train_scripts.sh` | seed=42 对应 batch 4524 `[1210, 1705]`；前后 22 索引重复 3 次均正常，排除固定坏样本。默认 TorchCodec 与 LeRobot 自定义 formatter 均可独立触发段错误；HF 内置 torch formatter 的 100,000 次随机 action 查询通过；HF formatter + PyAV 完整路径在 2,750 batch 后出现不可能的 shape 状态 |
| 14 | 完全绕过 native 视频解码，执行完整数据加载长回归 | test-only runtime monkeypatch; production files unchanged | HF 内置 torch formatter + 固定三路零图像通过 10,000/10,000 batch（20,000 samples，212.7s）；state/action/images shapes 与有限值均正常；RSS 最终稳定在约 1.62 GiB。剩余主要根因收敛到 PyAV/视频解码路径 |
| 15 | 用真实图像进一步隔离，并检查全新进程导入 | temporary OpenPI/cache changes later reverted | raw cache 单组件和单图 transforms 各自可通过 10,000 次，但完整组合仍在 batch 250/500 段错误；全新 Python 进程仅导入 PyArrow 也两次出现内部对象类型错乱，说明 Cartesian/joint 语义不是异常根因 |
| 16 | 核对实际 v5 数据字段并撤回本轮 OpenPI 改动 | ledger only; OpenPI current-turn edits removed | `rokae_conversion.json` 显示选择 `align_camera`；H5 与 LeRobot metadata 均显示 state/action 为 7 arm joint positions + 1 gripper。H5 的 Cartesian end position/orientation 存在但未被转换使用 |
| 17 | 审计 Cartesian H5 语义、四元数和部署链 | ledger only | 49/49 `primary_action_space=cartesian`，valid ratio=1.0；position 单位 m，quaternion 单位 wxyz；发现 623/17056 相邻符号翻转。当前 executor 将前 7 维写入 joint shm；Cartesian servo 接口使用 mm + RPY degrees |
| 18 | 转换器增加独立 `--action-space joint/cartesian`；Cartesian 新 repo、训练配置和 launcher，不修改 OpenPI loader/model/transforms | `/home/zj/openpi/make_meta_json_v5_lerobot_api.py`, `/home/zj/openpi/src/openpi/training/config.py`, `/home/zj/openpi/train_scripts.sh` | 四种 align/action-space 组合均通过 49 episode dry-run；joint 数值逐元素不变；Cartesian position/gripper 与 H5 精确匹配，四元数范数 `[0.99999994, 1.0]` 且符号 canonical；Pi0.5 两配置均 quantile，joint 有 1 个 DeltaActions、Cartesian 为 0 |
| 19 | 调查 Cartesian 首次训练在 step 517 的 glibc abort，并用纯 loader 复现 | ledger only; no code changed | run `4cuvldc4` 正确加载 Cartesian repo、新 quantile norm、`use_delta_joint_actions=False`；loss 从 0.9544 降至约 0.0689。无模型/GPU 的 CPU loader 同 seed 在约 400～500 batch 以 exit 134、`std::bad_alloc` abort，RSS 仅约 1.7 GiB；排除模型、mask、norm、W&B、GPU/OOM。147 个视频均为 AV1，当前读取强制 PyAV/FFmpeg |
| 20 | 增加 LeRobot `image` 媒体模式、独立 Cartesian image repo/config，并切换 launcher | `/home/zj/openpi/make_meta_json_v5_lerobot_api.py`, `/home/zj/openpi/src/openpi/training/config.py`, `/home/zj/openpi/train_scripts.sh` | 2 帧临时数据 round-trip：LeRobot `(3,480,640)`；OpenPI image `(2,224,224,3)`、state `(2,32)`、actions `(2,30,32)` |
| 21 | 完成 49 episode Cartesian image v1 全量转换 | dataset artifacts only | 8577 frames、8.1 GiB、49 Parquet、0 MP4；`total_videos=0`、`video_path=null`；首尾 state/action 与 H5 在四元数规范化后精确匹配 |
| 22 | 新增不解码图片的 ROKAE image norm 工具，并将 launcher 的 Cartesian stats 指向它 | `/home/zj/openpi/compute_rokae_image_norm_stats.py`, `/home/zj/openpi/train_scripts.sh` | 49 episodes、8577 frames；严格复现 horizon=30、episode-end clamp、8→32 padding、batch=2/drop-last；与旧 Cartesian stats 的 mean/std/q01/q99 全部 bit-identical；py_compile、Ruff、Bash syntax passed |
| 23 | 对真实 Cartesian image 数据执行 shuffle + 三路 image + 完整 transforms + JAX batch 回归 | `/home/zj/openpi/validate_rokae_image_loader.py` | 用户要求停止额外长跑前已观察 750/1000 batch（1500 samples）全部通过；跨过旧 AV1 路径约 400～500 batch abort 区间；shape/finite/image range 全检，RSS 从启动缓存增长后在约 9.5 GiB 平台化；进程已结束 |
| 24 | 只读调查首次 Cartesian image 双卡训练整机失去响应 | ledger only; no code changed | run `0ovuolhj` 正确加载 image repo/norm/三路 images，训练到 progress step 175，loss 0.9549→0.3440；进程 RSS 约 17.9 GiB、主机 available RAM 约 166 GiB，排除主机 OOM；GPU0/1 均 100%，显存占用约 94.2%/90.8%，GPU0 同时是 active display；18:07:33 训练输出硬截断，18:07:34 VS Code 报 PTY heartbeat 丢失，无 Python/CUDA traceback；系统在 2026-07-31 08:41 未清洁重启 |
| 25 | 对照当前 dirty OpenPI 与 `third/openpi` 官方备份 | ledger only; no code changed | 当前 repo 基于 `95aadc6` (2025-10)，备份是其干净后代 `15a9616` (2026-06)；当前有 15 个 tracked 文件被修改。JAX 热路径的实质本地改动主要为 `training/data_loader.py` 的 `StableLeRobotDataset`/action query；`model.py` 只增加启动期 checkpoint family 检查，`train.py`/`lora.py`/`pi0.py` 只是注释，PyTorch 文件不参与。锁文件的 JAX/JAXlib/Torch/PyArrow/LeRobot 版本均未变，仅 W&B 0.19.11→0.27.0 |
| 26 | 取得完整故障 kernel trace | ledger only; no code changed | 18:07:23 `BUG: Bad page state`，page metadata 损坏且仍 charge 到 cgroup；触发检测者为非训练 PID 的 `ThreadPoolForeg`。18:07:33 紧接 kernel NULL pointer dereference/Oops。该故障不是 Cartesian 数值或图片解码抛出的普通用户态异常，范围收敛到 kernel/NVIDIA UVM/物理内存稳定性 |
| 27 | 在干净新版官方 OpenPI 中完成最小 ROKAE 移植 | `/home/zj/rokae_single/third/openpi/src/openpi/training/config.py`, `/home/zj/rokae_single/third/openpi/src/openpi/policies/rokae_policy.py`, `/home/zj/rokae_single/train_rokae_cartesian_image.sh` | OpenPI repo 仅 config modified + policy untracked；loader/model/pi0/lora/train/uv.lock 均 zero diff；Ruff、py_compile、Bash syntax passed；独立官方 `.venv` 按 frozen lock 安装 |
| 28 | 复制已验证 norm 并用纯官方 loader 做 image 数据对照 | generated norm asset only | config 加载 repo/quantile/horizon=30/actions key 正确且无 DeltaActions；20 个 shuffle batch shape/finite 全通过，耗时 1.03s，RSS 1.086→1.152 GiB。旧自定义 loader 约 1.1s/batch、RSS 平台约 9.5 GiB，确认旧 action query 导致大量无意义图片解码/内存压力 |
| 29 | 在非显示 GPU1 上执行 clean 101-step smoke，并验证 checkpoint finalize | checkpoint artifact only | Step 0/50/100 loss=`1.0424/0.6184/0.4433`；编译后约 4 step/s；step 100 checkpoint 约 8.9 GiB，包含 params/train_state metadata，W&B run `cl0x0cpf` 正常结束 |
| 30 | 从 clean step 100 恢复正式训练并跨过历史故障区间 | ledger only; runtime checkpoint | tmux `rokae_clean_train`；只用非显示 GPU1、batch=1；checkpoint 在 3.93s 恢复，约 4 step/s；跨过 step 517，并于 09:40:49 finalize step 1000（8.9 GiB），随后继续到至少 step 1120，无 Python/CUDA/native 错误 |
| 31 | 只读审计最终 checkpoint 与 v3 推理执行链 | ledger only; no runtime launch | final checkpoint `49999` 完整、8.9 GiB；v3 syntax passed，但 state/action 是 joint `[q1..q7,g]`、写 `left_arm_joints`、调用 joint `/arm/switch_servo_vla`。新训练要求 `[x_m,y_m,z_m,qw,qx,qy,qz,g]`，驱动 Cartesian 输入为 `left_arm_cart=[mm,mm,mm,Rx_deg,Ry_deg,Rz_deg]` 且走 `/arm/switch_servo_rl`。另发现 prompt、home、gripper 注释和异常停机语义不一致 |

## 7. Validation Commands
```bash
cd /home/zj/rokae_single/openpi
uv run python make_meta_json_v5_lerobot_api.py \
  --input-dir /home/zj/rokae_single/record_data/2026-07-27 \
  --align joint --action-space joint --fps 30 --dry-run
uv run python make_meta_json_v5_lerobot_api.py \
  --input-dir /home/zj/rokae_single/record_data/2026-07-27 \
  --align camera --action-space cartesian --fps 100 --dry-run
uv run python -m py_compile make_meta_json_v5_lerobot_api.py
uv run ruff check make_meta_json_v5_lerobot_api.py
bash -n train_scripts.sh

# formatter/decoder 隔离回归（先固定零图像，再测试真实三路视频；不运行模型）
JAX_PLATFORMS=cpu uv run python <targeted 10000-batch loader smoke test>
```

## 8. Open Questions / Blockers
- [x] 当前 v5 是 joint-space 数据，不是 Cartesian：`observation.state` 与 `action` 都是 8 维（7 joints + gripper）。
- [x] Cartesian/joint 选择不会造成 `dict_keyiterator`、jaxtyping 解包错误或 Python 段错误。
- [x] 在不修改 OpenPI 核心源码的条件下，按官方 frozen lock 建立独立 Python 3.11 环境并通过 CPU/GPU 对照。
- [x] clean launcher 会清除异常 HTTP(S) proxy，W&B smoke 初始化和完成均正常。
- [x] Cartesian action contract 已确定为 absolute TCP:
  `[x_m,y_m,z_m,qw,qx,qy,qz,gripper]`，忠实使用同一行 recorded `dc.armIn`。
- [x] Cartesian 数据已转换，独立 quantile norm stats 已生成并被训练正确加载。
- [x] Cartesian 训练改用 LeRobot `image` feature，不再经过 AV1/PyAV/TorchCodec。
- [ ] 普通用户无权读取上一启动周期的 kernel journal；需要用户运行 `sudo journalctl -b -1 -k` 核对 NVIDIA Xid、watchdog/lockup 或 OOM。当前证据最符合 GPU0 同时负责桌面显示、被 JAX 90% 预分配并 100% 计算占用后发生显示/驱动级卡死。
- [ ] 用户筛选日志在准确故障时刻 `18:07:23` 捕获到 `Modules linked in:` 的中间行，说明很可能存在 kernel call trace；grep 已丢失 header/RIP/Call Trace，需读取 18:07:15～18:07:30 完整 kernel journal。

## 9. Next Step
等待用户确认后，新建独立 `execute_openpi_rokae_cartesian_v1.py`；不得运行现有 v3。先实现 checkpoint contract、TCP state 的 mm/RPY→m/wxyz 转换、policy action 的 m/wxyz→mm/RPY 转换、Cartesian ServoL、workspace/step/quaternion guard、超时 hold/disable、正常退出 disable，以及 record-only dry-run。
