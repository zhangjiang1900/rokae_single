#ArmInfo.msg
bool online
bool enable
int32 error_code_l
int32 error_code_r
int32 arm_mode  #当前控制模式1:非透传 2:透传

#当前关节角度值
float64[7] joints_left
float64[7] joints_right

#当前笛卡尔坐标，欧拉角形式，顺序为xyz,静态rx ry rz
float64[6] pose_left
float64[6] pose_right

#当前笛卡尔坐标，四元数形式，顺序为xyz，wxyz
float64[7] pose_quat_left
float64[7] pose_quat_right

#命令关节角度值
float64[7] command_joints_left
float64[7] command_joints_right

#命令笛卡尔坐标，四元数形式，顺序为xyz，wxyz
float64[7] command_pose_quat_left
float64[7] command_pose_quat_right

bool emergency_stop_l
bool emergency_stop_r


