import numpy as np

def matrix_to_euler(matrix, is_degree=True):
    """
    将3x3或4x4旋转矩阵转换为欧拉角(Z-Y-X顺序)
    
    参数:
        matrix: 3x3或4x4的旋转矩阵
        is_degree: 是否返回角度（True）还是弧度（False）
    
    返回:
        欧拉角元组 (roll, pitch, yaw)
    """
    # 提取3x3旋转矩阵
    if matrix.shape == (4, 4):
        r = matrix[:3, :3]
    elif matrix.shape == (3, 3):
        r = matrix
    else:
        raise ValueError("矩阵必须是3x3或4x4的形状")
    
    # 计算欧拉角 (Z-Y-X顺序)
    sy = np.sqrt(r[0,0] **2 + r[1,0]** 2)
    singular = sy < 1e-6
    
    if not singular:
        x = np.arctan2(r[2,1], r[2,2])
        y = np.arctan2(-r[2,0], sy)
        z = np.arctan2(r[1,0], r[0,0])
    else:
        x = np.arctan2(-r[1,2], r[1,1])
        y = np.arctan2(-r[2,0], sy)
        z = 0
    
    # 转换为角度（如果需要）
    if is_degree:
        x = np.rad2deg(x)
        y = np.rad2deg(y)
        z = np.rad2deg(z)
    
    # 返回 (roll, pitch, yaw)
    return (x, y, z)

# tf_head_mark
# matrix = np.array([
#     [  0.99207,    0.025961,  -0.122975,  63.549369],
#     [  0.049768,  -0.9796,     0.194696, -84.932778],
#     [ -0.115412,  -0.199272,  -0.973124, 564.638439],
#     [  0.0,        0.0,         0.0,       1.0      ]
# ])

## tf_body_mark
# # matrix = np.array( 
#     [[ -0.121836  ,  0.291451  , -0.948796,  537.20527 ],
#     [  -0.991683  ,  0.004192  ,  0.128632,  -67.599689],
#     [   0.041467  ,  0.956577  ,  0.288517, -192.068726],
#     [   0.        ,  0.        ,  0.      ,    1.0      ]
# ])

matrix = np.array([
            [0.0033742007766457416, -0.4762960241213492, 0.879278517976707, 0.06299043489569137],
            [-0.9995293364620905, -0.028417044238933764, -0.011557558062829099, 0.03230423591483883],
            [0.03049131549756534, -0.8788256761172365, -0.47616773376228494, 0.21521308166039216],
            [0.0,0.0, 0.0, 1.0]
])

# 转换为欧拉角
roll, pitch, yaw = matrix_to_euler(matrix)

# 打印结果
print("输入矩阵:")
print(matrix)
print("\n转换得到的欧拉角 (Z-Y-X顺序):")
print(f"Roll (绕X轴): {roll:.6f} 度")
print(f"Pitch (绕Y轴): {pitch:.6f} 度")
print(f"Yaw (绕Z轴): {yaw:.6f} 度")

# # 也可以获取弧度值
# roll_rad, pitch_rad, yaw_rad = matrix_to_euler(matrix, is_degree=False)
# print("\n弧度值:")
# print(f"Roll: {roll_rad:.6f} 弧度")
# print(f"Pitch: {pitch_rad:.6f} 弧度")
# print(f"Yaw: {yaw_rad:.6f} 弧度")
