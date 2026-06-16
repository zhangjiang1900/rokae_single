/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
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
#include <string.h>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "arm_base.hpp"
#include "arm_vel_planner.hpp"
#include "csp_easy_planner.hpp"
#include "logger/logging.hpp"
#include "loong_utility/eigen.h"
#include "share_memory/data_center.h"
#include "task_base/task_base.h"
#include "wheel_config/config.hpp"

using wheel_utils::wheel_config::ConfigPathError;
using wheel_utils::wheel_config::WheelConfig;

namespace Task
{
class maniTaskClass : public periodicTaskClass
{
private:
  maniTaskClass(const maniTaskClass &) = delete;
  maniTaskClass & operator=(const maniTaskClass &) = delete;
  class impClass;
  std::unique_ptr<impClass> imp;

public:
  maniTaskClass();
  ~maniTaskClass();
  void init(const string & name, float dt, int argc, char * argv[]) final;
  bool step() final;
  bool loadToolConfig();
};
}  // namespace Task
