int32 error
#arm
bool arm_online

# 笛卡尔位置（欧拉角姿态）
# 顺序: 静态xyz
# 单位：mm;rad
float64[7] arm_pose_left
float64[7] arm_pose_left_exp
float64[7] arm_pose_right
float64[7] arm_pose_right_exp

# 笛卡尔位置（四元数姿态）
# 顺序：wxyz
# 单位：mm 
float64[7] arm_quat_left
float64[7] arm_quat_left_exp
float64[7] arm_quat_right
float64[7] arm_quat_right_exp

# 关节位置
# 顺序：从Base 1~7
# 单位：rad
float64[7] arm_joints_left
float64[7] arm_joints_left_exp
float64[7] arm_joints_right
float64[7] arm_joints_right_exp

float64[2] waist
float64[2] waist_exp
bool[3] camera_online 
# gripper
gripper_common/GripperInfo gripper
float64 gripper_left_exp # unit: 0~1, 1表示最大行程，目前最大行程90mm
float64 gripper_right_exp # unit: 0~1, 1表示最大行程，目前最大行程90mm
# chassis
chassis_common/ChassisInfo chassis
chassis_common/ChassisCtrl chassis_ctrl
# vision
vision_common/VisionInfo vision
# io
io_common/IoInfo io
# remote
remote_common/RemoteInfo remote
task_common/TaskInfo task
# sys
int32 step
string msg
int32 running_mode # 1:启动 2:暂停 3:停止   //系统运行状态 task+自身
int32 task_running_mode # 1:启动 2:暂停 3:停止  //发布给task使用告知task切换运行状态
int32 ctrl_mode    # 1:手动 2:自动 99:空闲
ErrorPair[] error_list
bool enable
