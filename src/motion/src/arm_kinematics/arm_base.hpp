/*
Copyright 2026 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan/majiachen*** ============
=====================================================*/
#pragma once

#include <Eigen/Dense>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "loong_utility/eigen.h"
#include "wheel_config/config.hpp"

// 机械臂运动学基类。
// 约定 vec7f 位姿格式为 [x, y, z, qw, qx, qy, qz]。
class ArmBase
{
public:
  // 逆解结果。
  struct IKSolution
  {
    // 选中的最终关节解。
    vec7f q_end = vec7f::Zero();
    // 求出的全部候选解。
    std::vector<vec7f> q_all;
    // 逆解是否成功。
    bool ik_success = false;
    // 失败时的错误信息。
    std::string err_msg;
  };
  struct JointsLimits
  {
    vec7f l[2];
    vec7f r[2];
  };

  virtual ~ArmBase() = default;
  // 根据机械臂名称创建对应的运动学实例。
  // @param arm_name 机械臂名称，例如 jaka_vfa。
  // @return 创建成功返回对应实例，失败返回 nullptr。
  static std::unique_ptr<ArmBase> creat(const std::string & arm_name);

  // 初始化运动学模型。
  virtual bool init() = 0;

  // 设置关节限制,弧度制。
  // @return 关节限制。
  virtual void setJointsLimits() = 0;

  // 关节角限制，确保输出关节角在安全范围内。
  // @param j 输入关节角。
  // @param index 机械臂索引，通常 0 表示左臂，1 表示右臂。
  virtual void jointsClip(vec7f & j, bool index);

  // 正解：根据关节角计算肩部到法兰的齐次变换。
  // @param q 7 维关节角。
  // @param index 机械臂索引，通常 0 表示左臂，1 表示右臂。
  // @return 肩部到法兰的 4x4 齐次变换矩阵。
  virtual mat4f fk(const vec7f & q, bool index) = 0;

  // 逆解：根据肩部到法兰的目标位姿计算关节角。
  // @param T 目标肩部到法兰的 4x4 齐次变换矩阵。
  // @param phi 当前或期望臂角。
  // @param q 逆解参考关节角。
  // @param index 机械臂索引，通常 0 表示左臂，1 表示右臂。
  // @return 逆解结果，包含最终解、候选解和状态信息。
  virtual IKSolution ik(const mat4f & T, float phi, const vec7f & q, bool index) = 0;

  // 计算当前关节构型对应的臂角。
  // @param q 7 维关节角。
  // @return 当前构型对应的臂角。
  virtual float getArmAngle(const vec7f & q, bool index) = 0;

  // 组合参考系到工具系的齐次变换。
  // @param tfRef2Shoulder 参考系到肩部的齐次变换。
  // @param tfShoulder2Flange 肩部到法兰的齐次变换。
  // @param tfFlange2Tool 法兰到工具的齐次变换。
  // @return 参考系到工具系的齐次变换。
  mat4f getRefToTool(
    const mat4f & tfRef2Shoulder, const mat4f & tfShoulder2Flange, const mat4f & tfFlange2Tool);

  // 组合参考系到工具系位姿，输入输出均为 7 维位姿。
  // @param poseRef2Shoulder 参考系到肩部位姿。
  // @param poseShoulder2Flange 肩部到法兰位姿。
  // @param poseFlange2Tool 法兰到工具位姿。
  // @return 参考系到工具位姿。
  vec7f getRefToTool(
    const vec7f & poseRef2Shoulder, const vec7f & poseShoulder2Flange,
    const vec7f & poseFlange2Tool);

  // 组合参考系到工具系位姿，肩到法兰部分使用矩阵输入。
  // @param poseRef2Shoulder 参考系到肩部位姿。
  // @param tfShoulder2Flange 肩部到法兰齐次变换。
  // @param poseFlange2Tool 法兰到工具位姿。
  // @return 参考系到工具位姿。
  vec7f getRefToTool(
    const vec7f & poseRef2Shoulder, const mat4f & tfShoulder2Flange, const vec7f & poseFlange2Tool);

  // 根据参考系到工具系、参考系到肩部、法兰到工具，反解肩到法兰变换。
  // @param tfRefToTool 参考系到工具的齐次变换。
  // @param tfRef2Shoulder 参考系到肩部的齐次变换。
  // @param tfFlange2Tool 法兰到工具的齐次变换。
  // @return 肩部到法兰的齐次变换。
  mat4f getShoulderToFlange(
    const mat4f & tfRefToTool, const mat4f & tfRef2Shoulder, const mat4f & tfFlange2Tool);

  // 7 维位姿版本的肩到法兰反解。
  // @param poseRef2Tool 参考系到工具位姿。
  // @param poseRef2Shoulder 参考系到肩部位姿。
  // @param poseFlange2Tool 法兰到工具位姿。
  // @return 肩部到法兰的齐次变换。
  mat4f getShoulderToFlange(
    const vec7f & poseRef2Tool, const vec7f & poseRef2Shoulder, const vec7f & poseFlange2Tool);

  // 混合输入版本的肩到法兰反解。
  // @param poseRef2Tool 参考系到工具位姿。
  // @param tfRef2Shoulder 参考系到肩部的齐次变换。
  // @param tfFlange2Tool 法兰到工具的齐次变换。
  // @return 肩部到法兰的齐次变换。
  mat4f getShoulderToFlange(
    const vec7f & poseRef2Tool, const mat4f & tfRef2Shoulder, const mat4f & tfFlange2Tool);

  // 便捷逆解接口：输入参考系和工具系位姿，返回末端关节解。
  // @param poseRef2Tool 参考系到工具位姿。
  // @param poseRef2Shoulder 参考系到肩部位姿。
  // @param poseFlange2Tool 法兰到工具位姿。
  // @param j 参考关节角。
  // @param index 机械臂索引，通常 0 表示左臂，1 表示右臂。
  // @return 逆解得到的末端关节角。
  IKSolution ik(
    const vec7f & poseRef2Tool, const vec7f & poseRef2Shoulder, const vec7f & poseFlange2Tool,
    const vec7f & j, bool index);

  // 便捷正解接口：输入参考系和工具系位姿，返回参考系下的工具位姿。
  // @param poseRef2Shoulder 参考系到肩部位姿。
  // @param poseFlange2Tool 法兰到工具位姿。
  // @param j 关节角。
  // @param index 机械臂索引，通常 0 表示左臂，1 表示右臂。
  // @return 参考系下的工具位姿。
  vec7f fk(
    const vec7f & poseRef2Shoulder, const vec7f & poseFlange2Tool, const vec7f & j, bool index);

protected:
  // 子类共用的限位（子类在 setJointsLimits 里赋值）
  JointsLimits limits;
};
