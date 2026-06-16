#GripperInfo.msg
bool[2] online
int32[2] error_code
float64[2] exp_pose  #gripper[0]：左臂夹爪期望位置，gripper[1]：右臂夹爪期望位置  
float64[2] cur_pose  #gripper[0]：左臂夹爪当前位置，gripper[1]：右臂夹爪当前位置  
bool[2] cur_state   #当前开合状态
bool cur_mode #当前mode
