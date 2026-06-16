#BridgeInfo.msg
bool online
int32 error_code
float64[2] chassis_move # [vel ,ang]
float64[7] set_left_cart
float64[7] set_right_cart
float64[7] set_left_joints
float64[7] set_right_joints
int32 arm_mode # 0: None, 1: cart,  2: joint
float64[2] set_waist
#VR
remote_common/RemoteInfo remote
