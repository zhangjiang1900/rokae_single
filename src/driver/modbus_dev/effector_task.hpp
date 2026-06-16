/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人（上海）有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan*** ============
=====================================================*/

#pragma once
#include <memory>
#include <string>

#include "modbus_dev/effector.h"
#include "share_memory/data_center.h"
#include "task_base/task_base.h"

constexpr float ctrl_to_tgt = 90.0f;   // 夹爪共享内存目标值转换成实际位置值系数

namespace Task
{
class effectorTaskClass : public periodicTaskClass
{
private:
  effectorTaskClass(const effectorTaskClass &) = delete;
  effectorTaskClass & operator=(const effectorTaskClass &) = delete;

  class impClass;
  impClass & imp;

  Data::dataCenterClass & dc;

  // 软件定时器
  uint16_t timer_100ms_ = 0;
  uint16_t timer_500ms_ = 0;

  // 目标值，命令值，当前值
  double left_target_pos_ = 0;
  double right_target_pos_ = 0;
  double left_cmd_pos_ = 0;
  double right_cmd_pos_ = 0;
  double left_current_pos_ = 0;
  double right_current_pos_ = 0;

  // 是否需要发送命令
  bool left_cmd_changed_ = false;
  bool right_cmd_changed_ = false;

public:
  effectorTaskClass();
  ~effectorTaskClass();

  void init(const std::string & name, float dr, int argc, char * argv[]) final;
  bool step() final;
  bool is_running();
  bool is_init_end = false;
};
}  // namespace Task
