# 手眼标定结果说明(eye-in-hand / D405 头相机)

本目录是 Rokae AR5 单臂「眼在手上」手眼标定的数据与结果。
脚本:`src/calibration/hand_eye_calibrate/rokae_eye_on_hand_calibrator.py`
自检:`python3 src/calibration/verify_handeye.py`

## calibration_results.json 里 `hand_eye_result` 是什么

`hand_eye_result` 是一个 **4×4 齐次变换矩阵 `X = T_flange←camera`**:

- **含义**:相机坐标系在**法兰(末端 flange)坐标系**里的位姿。
  把相机系下的一个点 `p_cam` 变到法兰系:`p_flange = X · p_cam`。
- **它是固定不变的**(相机刚性装在臂上),除非相机被拆/撞/换镜头/改分辨率。
- **不是「相机相对 base」**:相机随臂动,相机→base 不是常量。
- 平移列 `X[:3,3]` = 相机光心在法兰系里的位置(单位 **米**)。本次 ≈ `[-0.112, 0.010, 0.032] m`(离法兰 ~117mm)。

坐标系约定:
- `base`   : 机器人基座系。
- `flange` : 末端法兰系。其在 base 中的实时位姿来自 `/arm/get_info` 的 `pose_left`。
- `camera` : D405 彩色光学系(标定时用的就是 `/head/color/image_raw/compressed` 这路图)。

## 怎么用它(相机点 → base)

相机→base 不是固定值,要用**当前**法兰位姿实时合成:
```
p_base = T_base←flange(实时)  ·  X  ·  p_cam
```
- `T_base←flange` 由 `/arm/get_info` 的 `pose_left` 构造,**注意单位**:
  `pose_left = [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]`,
  组矩阵前要 `xyz/1000`(mm→m)、角度 `deg→rad`;欧拉是**静态 xyz** = `Rz·Ry·Rx`
  (与标定脚本 `pose_to_homogeneous_matrix` / `euler_angles_to_rotation_matrix` 一致)。
- `X` = 本文件最后一组的 `hand_eye_result`。

## 用哪一组

`calibration_results.json` 是个**列表**,每按一次 `r`/`c` 重算就**追加一组**。
**永远用最后一组**(样本最多)。每组字段:

| 字段 | 含义 |
|---|---|
| `group` | 本组实际参与手眼解算的样本数(已剔除离群) |
| `n_total` | valid 样本总数 |
| `dropped` | 被自动剔除的离群样本(板在 base 系偏差过大) |
| `reproj_px` | 相机内参重投影误差(像素),健康 <0.5、可用 <1.0 |
| `trans_std_mm` | 平移自洽 std(板在 base 系应不动的离散度),合格 <3mm |
| `rot_std_deg` | 旋转自洽 std |
| `pass` | 是否同时满足 reproj<1px 且 trans_std<3mm |
| `hand_eye_result` | 标定结果 `X = T_flange←camera`(4×4,米) |

**本次合格结果**:`pass=true`,`trans_std≈2.03mm`,`reproj≈0.11px`,剔除 `01/02`。

## 备份

`backup_<时间戳>/` 是历次「重新标定」前自动归档的旧数据(脚本 `RESET_ON_START=True` 时)。
确认当前结果无误后可删。
