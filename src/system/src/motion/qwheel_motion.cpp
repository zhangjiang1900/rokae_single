#include "qwheel_motion.h"
#include "vr_processing/vr_handler.h"

QWheelMotion::QWheelMotion()
{
    resetCache(true, true);
}

QWheelMotion::~QWheelMotion()
{
}

void QWheelMotion::useFilter(int id)
{
}

void QWheelMotion::init(const double pos[6])
{
}

void QWheelMotion::set(double pos[6])
{
}

bool QWheelMotion::get(double pos[6])
{
}

Eigen::Matrix4d QWheelMotion::rotateMatrixToAlignZAxis(const Eigen::Matrix4d &inputMatrix)
{
    Eigen::Vector3d position = inputMatrix.block<3, 1>(0, 3);
    Eigen::Vector3d current_z = inputMatrix.block<3, 1>(0, 2).normalized();
    Eigen::Vector3d world_z(0, 0, 1);
    Eigen::Vector3d rotation_axis = current_z.cross(world_z).normalized();
    // 计算旋转角度：current_z和world_z之间的夹角
    double angle = std::acos(current_z.dot(world_z));
    Eigen::Matrix4d aligned_tf = inputMatrix;
    // 如果需要旋转，则应用旋转
    if (std::abs(angle) >= 1e-6)
    {
        // 创建绕X轴的旋转矩阵（如果旋转轴几乎与X轴平行）
        Eigen::Matrix3d rotation;
        if (std::abs(rotation_axis.dot(Eigen::Vector3d::UnitX())) > 0.99)
        {
            // 直接绕X轴旋转
            Eigen::AngleAxisd rotation_x(angle, Eigen::Vector3d::UnitX());
            rotation = rotation_x.toRotationMatrix();
        }
        else
        {
            // 否则，使用旋转轴和角度创建旋转矩阵
            Eigen::AngleAxisd rotation_axis_angle(angle, rotation_axis);
            rotation = rotation_axis_angle.toRotationMatrix();
        }
        // 应用旋转到原始坐标系的旋转部分
        Eigen::Matrix3d new_rotation = rotation * inputMatrix.block<3, 3>(0, 0);
        // 更新变换矩阵的旋转部分，保持位置不变
        aligned_tf.block<3, 3>(0, 0) = new_rotation;
        std::cout << "Applied rotation to align Z axis with world Z." << std::endl;
    }
    else
    {
        std::cout << "Already aligned, no rotation needed." << std::endl;
    }
    // 输出结果
    std::cout << "aligned_tf:" << std::endl;
    std::cout << aligned_tf << std::endl;
    std::array<double, 6> aligned_e;
    getMatrix2Euler(aligned_tf, aligned_e.data(), RotationOrder::XYZ);
    std::cout << "aligned_e: ";
    for (int i = 0; i < 6; i++)
    {
        std::cout << aligned_e[i] << ", ";
    }
    std::cout << std::endl;
    return aligned_tf;
}

void QWheelMotion::updateCache(std::deque<std::vector<double>> &cache, const double new_joints[7])
{
    std::vector<double> new_solution(new_joints, new_joints + 7);

    // 添加到缓存
    cache.push_back(new_solution);

    // 如果缓存超过大小，移除最旧的数据
    if (cache.size() > CACHE_SIZE)
    {
        cache.pop_front();
    }
}

void QWheelMotion::resetCache(bool left_arm, bool right_arm)
{
    if (left_arm)
    {
        left_arm_cache.clear();
    }
    if (right_arm)
    {
        right_arm_cache.clear();
    }
}

bool QWheelMotion::isSolutionValid(const std::deque<std::vector<double>> &cache, const double new_joints[7])
{
    if (cache.size() < 8)
    {
        // 缓存数据不足，无法计算方差，默认接受
        return true;
    }

    // 计算每个关节的方差
    for (int joint_idx = 0; joint_idx < 7; ++joint_idx)
    {
        std::vector<double> joint_values;

        // 收集缓存中该关节的所有值
        for (const auto &solution : cache)
        {
            joint_values.push_back(solution[joint_idx]);
        }

        // 添加新解
        joint_values.push_back(new_joints[joint_idx]);

        // 计算均值
        double sum = std::accumulate(joint_values.begin(), joint_values.end(), 0.0);
        double mean = sum / joint_values.size();

        // 计算方差
        double variance = 0.0;
        for (double value : joint_values)
        {
            variance += (value - mean) * (value - mean);
        }
        variance /= joint_values.size();

        // 如果任何关节的方差超过阈值，认为解无效
        if (variance > variance_threshold)
        {
            std::cout << "Joint " << joint_idx << " variance too high: " << variance << std::endl;
            return false;
        }
    }

    return true;
}

bool QWheelMotion::predictFromCache(const std::deque<std::vector<double>> &cache, double predicted[7])
{
    if (cache.size() < 2)
    {
        // 数据不足，无法进行趋势预测
        if (!cache.empty())
        {
            // 如果至少有一个点，使用最后一个点
            const std::vector<double> &last_point = cache.back();
            for (int i = 0; i < 7; ++i)
            {
                predicted[i] = last_point[i];
            }
            return true;
        }
        return false;
    }

    // 使用线性回归预测趋势
    int data_count = cache.size();

    for (int joint_idx = 0; joint_idx < 7; ++joint_idx)
    {
        // 准备数据：时间序列和关节位置
        std::vector<double> time_points;
        std::vector<double> joint_positions;

        for (int i = 0; i < data_count; ++i)
        {
            time_points.push_back(i); // 时间点：0, 1, 2, ..., n-1
            joint_positions.push_back(cache[i][joint_idx]);
        }

        // 计算线性回归参数：y = a*x + b
        double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_xx = 0.0;

        for (int i = 0; i < data_count; ++i)
        {
            sum_x += time_points[i];
            sum_y += joint_positions[i];
            sum_xy += time_points[i] * joint_positions[i];
            sum_xx += time_points[i] * time_points[i];
        }

        double mean_x = sum_x / data_count;
        double mean_y = sum_y / data_count;

        // 计算斜率a和截距b
        double denominator = sum_xx - sum_x * mean_x;
        if (std::abs(denominator) < 1e-10)
        {
            // 防止除零，使用最后一个点
            predicted[joint_idx] = joint_positions.back();
            continue;
        }

        double a = (sum_xy - sum_x * mean_y) / denominator;
        double b = mean_y - a * mean_x;

        // 预测下一个时间点 (data_count) 的位置
        double predicted_value = a * data_count + b;

        // 限制预测的变化幅度，避免突变
        double last_value = joint_positions.back();
        double max_change = 0.1; // 最大变化幅度，可根据需要调整

        if (std::abs(predicted_value - last_value) > max_change)
        {
            // 如果预测变化太大，限制在最大变化范围内
            if (predicted_value > last_value)
            {
                predicted_value = last_value + max_change;
            }
            else
            {
                predicted_value = last_value - max_change;
            }
        }
        predicted[joint_idx] = predicted_value;
    }

    return true;
}

void QWheelMotion::scale(double *pose, double factor)
{
    // 位置映射保持1倍（前3个元素：x, y, z）不需要修改

    // 姿态映射改为factor倍（后4个元素：四元数 w, x, y, z）
    double _quat[4] = {
        pose[3], // w
        pose[4], // x
        pose[5], // y
        pose[6]  // z
    };

    // 对四元数进行缩放
    scaleQuaternion(_quat, factor);

    // 将处理后的四元数放回原pose数组
    for (int i = 0; i < 4; i++)
    {
        pose[3 + i] = _quat[i];
    }
}

bool QWheelMotion::isJointDiff(double q_base[7], double q_input[7])
{
    double EPSILON = 0.1;
    for (int i = 0; i < 7; ++i)
    {
        double diff = std::abs(q_base[i] - q_input[i]);
        if (diff >= EPSILON)
        {
            return false;
        }
    }
    return true;
}

#if 0
// Unused unfinished Cartesian helper. Keep it out of the build until its API
// and units are defined in qwheel_motion.h.
bool QWheelMotion::isJointDiff_cart(double q_base[6], double q_input[6])
{
    double EPSILON = 0.1;
    for (int i = 0; i < 6; ++i)
    {
        double diff = std::abs(q_base[i] - q_input[i]);
        if (diff >= EPSILON)
        {
            return false;
        }
    }
    return true;
}
#endif


Matrix4d QWheelMotion::getDeltaVR(ArmDelta &remote_cmd, bool arm_side)
{
    Matrix4d tf_delta_vr;
    // std::cout << "delta_vr:\n" << delta_vr << std::endl;

    const Eigen::Matrix3d R_align_nominal = (Eigen::Matrix3d() << 0, 0, -1,
                                0, 1, 0,
                                1, 0, 0)
                                  .finished();
    const Eigen::Matrix3d R_align = arm_side ? R_align_nominal
                                             : (left_home_rotation_correction_ * R_align_nominal);

    Eigen::Matrix3d t_align;

    // Eigen::Matrix3d t_align = (Eigen::Matrix3d() << 1, 0, 0,
    //                             0, 0, 1,
    //                             0, -1, 0)
    //                                 .finished();
    if (arm_side){ //right
        t_align = (Eigen::Matrix3d() << 1, 0, 0,
                                0, 0, 1,
                                0, -1, 0)
                                  .finished();
    }else{//left(左)
        t_align = (Eigen::Matrix3d() << 1, 0, 0,
                                0, 1, 0,
                                0, 0, 1)
                                    .finished();
    }

    Eigen::Matrix3d R_vr = remote_cmd.rot_delta; //在 VR 坐标系下表达的旋转”
    Eigen::Vector3d t_vr = remote_cmd.pos_delta;

    Eigen::Matrix3d R_arm = R_align * R_vr * R_align.transpose(); //那么同一个物理旋转，换到 arm 坐标系下表达
    // Eigen::Vector3d t_arm = R_align * t_vr;
    Eigen::Vector3d t_arm = t_align * t_vr;

    tf_delta_vr = Eigen::Matrix4d::Identity();
    tf_delta_vr.block<3, 3>(0, 0) = R_arm;
    tf_delta_vr.block<3, 1>(0, 3) = t_arm;

    return tf_delta_vr;
}

Eigen::Matrix4d QWheelMotion::getFwdKineT_rokae(const double q[7], bool arm_side)
{
    const Eigen::Map<const Vector7d> q_vec(q);
    return vfa7_fk_tool(q_vec, arm_side);
}

void QWheelMotion::updateLeftHomeRotationCorrection(const double q_actual[7], const double q_nominal[7])
{
    const Matrix4d tf_home_actual = this->getFwdKineT_rokae(q_actual, false);
    const Matrix4d tf_home_nominal = this->getFwdKineT_rokae(q_nominal, false);
    left_home_rotation_correction_ =
        tf_home_actual.block<3, 3>(0, 0) *
        tf_home_nominal.block<3, 3>(0, 0).transpose();
}

bool QWheelMotion::quatIK_rokae(ArmDelta &remote_cmd, double q_now[7], double q_end[7], double q_cache[7], bool arm_side)
{
    Matrix4d tf_q_cache = this->getFwdKineT_rokae(q_cache, arm_side);
    Matrix4d tf_delta_vr = getDeltaVR(remote_cmd, arm_side);

    Eigen::Matrix3d R_cache = tf_q_cache.block<3, 3>(0, 0);
    Eigen::Vector3d t_cache = tf_q_cache.block<3, 1>(0, 3);
    Eigen::Matrix3d R_delta_vr = tf_delta_vr.block<3, 3>(0, 0);
    Eigen::Vector3d t_delta_vr = tf_delta_vr.block<3, 1>(0, 3);

    Matrix4d tf_new = Matrix4d::Identity();
    tf_new.block<3, 3>(0, 0) = R_cache * R_delta_vr;
    tf_new.block<3, 1>(0, 3) = t_cache + t_delta_vr;

    const Vector7d q_seed = double_to_vector(q_now);
    const VFA7IKSolution ik_result = vfa7_ik_tool(tf_new, q_seed, arm_side);
    if (!ik_result.ik_success) {
        // [DIAG] IK 失败：打印 seed 关节(=当前实际关节)与目标，限频避免刷屏。
        // 注意：失败时本函数 return false 且不写 q_end，上层【保持 joints_left_exp_】，
        //       并不会把命令设成 q_seed。q_seed 仅作为 IK 的初值。
        static int s_fail_cnt = 0;
        if (s_fail_cnt++ % 50 == 0) {
            const VFA7Geom geom = get_vfa7_geom();
            std::cout << "[DIAG][quatIK_rokae] IK FAIL arm=" << arm_side
                      << " reason=\"" << ik_result.err_msg << "\""
                      << "\n  q_seed(deg)=[";
            for (int i = 0; i < 7; ++i) {
                const double deg = q_seed(i) * 180.0 / M_PI;
                const double lo = geom.joint_min(i) * 180.0 / M_PI;
                const double hi = geom.joint_max(i) * 180.0 / M_PI;
                const double margin = std::min(deg - lo, hi - deg);  // 距最近限位的余量(deg)
                std::cout << "J" << i + 1 << "=" << deg
                          << "(余量" << margin << ")" << (i < 6 ? ", " : "");
            }
            std::cout << "]\n  target_pos(mm)=[" << tf_new(0, 3) << ", "
                      << tf_new(1, 3) << ", " << tf_new(2, 3) << "]" << std::endl;
        }
        return false;
    }

    Vector7d q_target = ik_result.q_end;
    vfa7_vector_unwrapping(q_target, q_seed);
    vfa7_clamp_joint_limits(q_target, get_vfa7_geom());

    if (vfa7_joint_movement_distance(q_target, q_seed) >= M_PI) {
        // [DIAG] 解出来了但相对 seed 跳变过大被拒(同样 return false -> 上层保持)。
        static int s_jump_cnt = 0;
        if (s_jump_cnt++ % 50 == 0) {
            std::cout << "[DIAG][quatIK_rokae] JUMP REJECT arm=" << arm_side
                      << " dist(rad)=" << vfa7_joint_movement_distance(q_target, q_seed)
                      << "\n  q_seed(deg)=[";
            for (int i = 0; i < 7; ++i) std::cout << q_seed(i) * 180.0 / M_PI << (i < 6 ? ", " : "");
            std::cout << "]\n  q_target(deg)=[";
            for (int i = 0; i < 7; ++i) std::cout << q_target(i) * 180.0 / M_PI << (i < 6 ? ", " : "");
            std::cout << "]" << std::endl;
        }
        return false;
    }

    vector_to_double(q_target, q_end);
    return true;
}

#if 0
// Unused unfinished Cartesian helper. RemotePlanRokaeCasTestClass composes
// Cartesian targets directly from getDeltaVR() and does not call this method.
bool QWheelMotion::quatIK_Cas_rokae(ArmDelta &remote_cmd, double cart_now[6], double cart_end[6], double cart_cache[7], bool arm_side)
{
    Matrix4d tf_q_cache = cart_now;
    Matrix4d tf_delta_vr = getDeltaVR(remote_cmd, arm_side);

    Eigen::Matrix3d R_cache = tf_q_cache.block<3, 3>(0, 0);
    Eigen::Vector3d t_cache = tf_q_cache.block<3, 1>(0, 3);
    Eigen::Matrix3d R_delta_vr = tf_delta_vr.block<3, 3>(0, 0);
    Eigen::Vector3d t_delta_vr = tf_delta_vr.block<3, 1>(0, 3);

    Matrix4d tf_new = Matrix4d::Identity();
    tf_new.block<3, 3>(0, 0) = R_cache * R_delta_vr;
    tf_new.block<3, 1>(0, 3) = t_cache + t_delta_vr;

    cart_end = matrixToCart(tf_new); //x,y,z,rx,ry,rz
    return true;
}
#endif

// 位置、当前角度、计算角度、左右臂
bool QWheelMotion::quatIK(ArmDelta &remote_cmd, double q_now[7], double q_end[7], double q_cache[7], bool arm_side)
{
    // scale(pos_end);

    Matrix4d tf_q_cache = ::getFwdKineT_rokae(q_cache, arm_side);
    // std::cout << "q_cache:\n" << tf_q_cache << std::endl;

    Matrix4d tf_delta_vr = getDeltaVR(remote_cmd, arm_side);

    // --- 混合控制逻辑：平移(世界系) + 旋转(末端系) ---

    // 3. 提取分量
    Eigen::Matrix3d R_cache = tf_q_cache.block<3, 3>(0, 0);
    Eigen::Vector3d t_cache = tf_q_cache.block<3, 1>(0, 3);
    
    // 从 T_delta_VR 提取增量旋转 R_delta_VR 和增量平移 t_delta_VR
    Eigen::Matrix3d R_delta_vr = tf_delta_vr.block<3, 3>(0, 0);
    Eigen::Vector3d t_delta_vr = tf_delta_vr.block<3, 1>(0, 3);

    // 4. 计算新的目标姿态 (T_new)

    // 新的旋转 (保持末端坐标系增量)：
    Eigen::Matrix3d R_new = R_cache * R_delta_vr;

    // 新的平移 (改为世界坐标系增量)：
    // t_new = t_cache + t_delta_vr
    Eigen::Vector3d t_new = t_cache + t_delta_vr;

    // 构建tf_new
    Eigen::Matrix4d tf_new = Eigen::Matrix4d::Identity();
    tf_new.block<3, 3>(0, 0) = R_new;
    tf_new.block<3, 1>(0, 3) = t_new;


    // Eigen::Matrix4d tf_new = tf_q_cache * tf_delta_vr;
    // std::cout << "T_new:\n" << tf_new << std::endl;

    if(arm_side)
    {
        // bool analytical_IK_success = getInvKineQ_k1(tf_new, q_now, q_end, arm_side);
        Vector7d q_now_right = double_to_vector(q_now);
        IKSolution sol_right = ik7dof_slover(tf_new, q_now_right, arm_side);
        vector_to_double(sol_right.q_end, q_end);
    }else
    {
        Vector7d q_now_left = double_to_vector(q_now);
        IKSolution sol_left = ik7dof_slover(tf_new, q_now_left, arm_side);
        vector_to_double(sol_left.q_end, q_end);
    }

   

    // 获取对应的缓存
    // std::deque<std::vector<double>> &cache = arm_side ? right_arm_cache : left_arm_cache;

    // if (analytical_IK_success)
    //     {
    //         // 求解成功，检查解的合理性
    //         if (isSolutionValid(cache, q_end))
    //         {
    //             // 解合理，更新缓存
    //             updateCache(cache, q_end);
    //             return true;
    //         }
    //         else
    //         {
    //             // 解不合理，使用缓存预测
    //             if (predictFromCache(cache, q_end))
    //             {
    //                 return true;
    //             }
    //             else
    //             {
    //                 // 无法预测，保持当前位置
    //                 memcpy(q_end, q_now, 7 * sizeof(double));
    //                 return false;
    //             }
    //         }
    //     }
    //     else
    //     {
    //         // 求解失败，使用缓存预测
    //         if (predictFromCache(cache, q_end))
    //         {
    //             return true;
    //         }
    //         else
    //         {
    //             // 无法预测，保持当前位置
    //             memcpy(q_end, q_now, 7 * sizeof(double));
    //             return false;
    //         }
    //     }
}
