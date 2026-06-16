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

#include "IMU/imu.h"
#include "share_memory/data_center.h"
#include "task_base/task_base.h"

namespace Task
{
class IMUTaskClass : public periodicTaskClass
{
private:
  IMUTaskClass(const IMUTaskClass &) = delete;
  IMUTaskClass & operator=(const IMUTaskClass &) = delete;

  class impClass;
  impClass & imp;

  Data::dataCenterClass & dc;
  imu_data_t * p_parsed_data = nullptr;

public:
  IMUTaskClass();
  ~IMUTaskClass();

  void init(const std::string & name, float dr, int argc, char * argv[]) final;
  bool step() final;
  bool is_running();
};
}  // namespace Task
