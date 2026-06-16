# ChassisInfo.msg
bool online
int32 error_code
float64[3] speed  # 0: 角速度(deg/s) 1: x方向线速度(m/s) 2: y方向线速度(m/s)
float64[3] pose #0:角度 1:x 2:y
string cur_task
int32 ctrl_mode # 1 -task; 2 -speed
int32 battery
